#!/usr/bin/env python3
"""
Drone Control GUI with ROS 2, MAVROS, and PySide6.
Features: Waypoint selection, Auto Mission, RTL, Live Camera, Manual Gimbal Control.
"""

import sys
import time
import threading
import cv2
import numpy as np
from pathlib import Path

# ROS 2 Imports
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from mavros_msgs.msg import State, MountControl, Waypoint
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, WaypointPush
from cv_bridge import CvBridge, CvBridgeError

# PySide6 (Qt) Imports
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                               QHBoxLayout, QPushButton, QLabel, QTextEdit, 
                               QLineEdit, QFileDialog, QGroupBox, QDoubleSpinBox, QFormLayout)
from PySide6.QtCore import QThread, Signal, Slot, Qt
from PySide6.QtGui import QImage, QPixmap


# ------------------------------------------------------------------
# 1. ROS 2 Node (Arka Planda Çalışacak)
# ------------------------------------------------------------------
class DroneNode(Node):
    def __init__(self):
        super().__init__('drone_gui_node')
        
        self.current_state = State()
        self.current_alt = 0.0
        self.bridge = CvBridge()
        
        # Callback fonksiyonlarını tutacak değişkenler
        self.image_callback_func = None
        self.log_callback_func = None
        self.state_callback_func = None

        # --- QoS Ayarı (MAVROS uyumluluğu için KRİTİK) ---
        # MAVROS genellikle Best Effort yayın yapar.
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Subscribers
        self.create_subscription(State, '/mavros/state', self.state_cb, qos_profile)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.alt_cb, qos_profile)
        self.create_subscription(Image, '/camera/image', self.image_cb, qos_profile)

        # Publishers
        self.mount_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)

        # Service Clients
        self.arming_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.waypoint_push_cli = self.create_client(WaypointPush, '/mavros/mission/push')

    def state_cb(self, msg):
        self.current_state = msg
        if self.state_callback_func:
            self.state_callback_func(msg)

    def alt_cb(self, msg):
        self.current_alt = msg.data

    def image_cb(self, msg):
        if self.image_callback_func:
            try:
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                self.image_callback_func(cv_image)
            except CvBridgeError as e:
                self.get_logger().error(f'CV Bridge Error: {e}')

    def send_gimbal_cmd(self, roll, pitch, yaw):
        """Gimbal komutunu yayınlar (Derece cinsinden)"""
        msg = MountControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.mode = 2  # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg.pitch = float(pitch)
        msg.roll = float(roll)
        msg.yaw = float(yaw)
        self.mount_pub.publish(msg)

# ------------------------------------------------------------------
# 2. Worker Thread (Uzun Süren Görevler)
# ------------------------------------------------------------------
class MissionWorker(QThread):
    log_signal = Signal(str)
    finished_signal = Signal() # İşlem bitince (başarılı veya başarısız) sinyal ver

    def __init__(self, node: DroneNode, wp_file: str):
        super().__init__()
        self.node = node
        self.wp_file = wp_file
        self.stop_flag = False

    def run(self):
        try:
            self.log_signal.emit("--- Görev Başlatılıyor ---")
            
            # 1. Bağlantı Kontrolü
            if not self.node.current_state.connected:
                self.log_signal.emit("HATA: FCU Bağlı değil!")
                return

            # 2. GUIDED Moduna Geç
            if not self.call_service_sync(self.node.mode_cli, SetMode.Request(custom_mode='GUIDED')):
                self.log_signal.emit("HATA: GUIDED moduna geçilemedi.")
                return

            # 3. Arm Et
            if not self.call_service_sync(self.node.arming_cli, CommandBool.Request(value=True)):
                self.log_signal.emit("HATA: Arm edilemedi.")
                return
            self.log_signal.emit("Drone ARM edildi.")
            time.sleep(1)

            # 4. Takeoff
            takeoff_req = CommandTOL.Request()
            takeoff_req.altitude = 10.0
            if not self.call_service_sync(self.node.takeoff_cli, takeoff_req):
                self.log_signal.emit("HATA: Takeoff komutu başarısız.")
                return
            self.log_signal.emit("Takeoff komutu gönderildi (10m).")

            # 5. İrtifa Beklemesi
            self.log_signal.emit("Hedef irtifaya yükseliyor...")
            start_time = time.time()
            while not self.stop_flag:
                if self.node.current_alt >= 3.0: 
                    self.log_signal.emit(f"İrtifa OK: {self.node.current_alt:.2f}m")
                    break
                if time.time() - start_time > 40.0:
                    self.log_signal.emit("Zaman aşımı! Görev iptal ediliyor.")
                    return
                time.sleep(0.5)

            # 6. Otomatik Gimbal Ayarı (Varsayılan aşağı)
            self.node.send_gimbal_cmd(0.0, -90.0, 0.0)
            self.log_signal.emit("Gimbal otomatik aşağı çevrildi.")
            
            # 7. Waypoint Yükle
            if not self.load_and_upload_mission():
                return

            # 8. AUTO Moduna Geç
            if not self.call_service_sync(self.node.mode_cli, SetMode.Request(custom_mode='AUTO')):
                self.log_signal.emit("HATA: AUTO moduna geçilemedi.")
                return
            
            self.log_signal.emit("AUTO Modu aktif. Görev başladı! ✅")
        
        except Exception as e:
            self.log_signal.emit(f"Beklenmeyen Hata: {str(e)}")
        
        finally:
            # Ne olursa olsun bitti sinyali gönder ki buton tekrar açılsın
            self.finished_signal.emit()

    def call_service_sync(self, client, req):
        if not client.service_is_ready():
            return False
        future = client.call_async(req)
        while not future.done():
            time.sleep(0.1)
        res = future.result()
        if hasattr(res, 'success'): return res.success
        if hasattr(res, 'mode_sent'): return res.mode_sent
        return True

    def load_and_upload_mission(self):
        try:
            waypoints = []
            with open(self.wp_file, 'r') as f:
                lines = f.readlines()

            for line in lines:
                if line.startswith('QGC') or line.strip() == '': continue
                cols = line.strip().split('\t')
                if len(cols) < 12: continue
                
                wp = Waypoint()
                wp.is_current = bool(int(cols[1]))
                wp.frame = int(cols[2])
                wp.command = int(cols[3])
                wp.param1 = float(cols[4])
                wp.param2 = float(cols[5])
                wp.param3 = float(cols[6])
                wp.param4 = float(cols[7])
                wp.x_lat = float(cols[8])
                wp.y_long = float(cols[9])
                wp.z_alt = float(cols[10])
                wp.autocontinue = bool(int(cols[11]))
                waypoints.append(wp)

            req = WaypointPush.Request()
            req.start_index = 0
            req.waypoints = waypoints
            
            if self.call_service_sync(self.node.waypoint_push_cli, req):
                self.log_signal.emit(f"Görev yüklendi ({len(waypoints)} WP).")
                return True
            else:
                self.log_signal.emit("Görev yükleme başarısız!")
                return False

        except Exception as e:
            self.log_signal.emit(f"Dosya hatası: {str(e)}")
            return False

# ------------------------------------------------------------------
# 3. Ana GUI Penceresi
# ------------------------------------------------------------------
class MainWindow(QMainWindow):
    update_image_signal = Signal(np.ndarray)
    update_log_signal = Signal(str)
    update_status_signal = Signal(State)

    def __init__(self, ros_node: DroneNode):
        super().__init__()
        self.node = ros_node
        self.setWindowTitle("Yakup Gülcan - Drone GCS")
        self.resize(1100, 750)
        
        self.node.image_callback_func = self.emit_image
        self.node.log_callback_func = self.emit_log
        self.node.state_callback_func = self.emit_status

        self.update_image_signal.connect(self.update_camera_display)
        self.update_log_signal.connect(self.append_log)
        self.update_status_signal.connect(self.update_status_labels)

        self.init_ui()
        self.mission_worker = None

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        # --- SOL PANEL ---
        left_layout = QVBoxLayout()
        
        # Kamera
        self.video_label = QLabel("Kamera Sinyali Bekleniyor\n(Topic: /camera/image)")
        self.video_label.setMinimumSize(640, 480)
        self.video_label.setStyleSheet("background-color: #222; color: white; border: 2px solid #555;")
        self.video_label.setAlignment(Qt.AlignCenter)
        left_layout.addWidget(self.video_label)

        # Durum
        status_group = QGroupBox("Canlı Veriler")
        status_layout = QHBoxLayout()
        self.lbl_mode = QLabel("Mod: ---")
        self.lbl_armed = QLabel("Arm: ---")
        self.lbl_alt = QLabel("İrtifa: 0.0m")
        # Biraz stil verelim
        font = self.lbl_mode.font()
        font.setBold(True)
        for lbl in [self.lbl_mode, self.lbl_armed, self.lbl_alt]:
            lbl.setFont(font)
            status_layout.addWidget(lbl)
        status_group.setLayout(status_layout)
        left_layout.addWidget(status_group)
        
        main_layout.addLayout(left_layout, stretch=2)

        # --- SAĞ PANEL ---
        right_layout = QVBoxLayout()

        # 1. Görev Dosyası
        file_group = QGroupBox("1. Görev Planlama")
        file_layout = QVBoxLayout()
        self.txt_filepath = QLineEdit()
        self.txt_filepath.setPlaceholderText("Waypoint dosyası (.waypoints)")
        btn_browse = QPushButton("Dosya Seç")
        btn_browse.clicked.connect(self.select_file)
        file_layout.addWidget(self.txt_filepath)
        file_layout.addWidget(btn_browse)
        file_group.setLayout(file_layout)
        right_layout.addWidget(file_group)

        # 2. Otonom Kontrol
        auto_group = QGroupBox("2. Otonom Kontrol")
        auto_layout = QVBoxLayout()
        self.btn_start = QPushButton("GÖREVİ BAŞLAT")
        self.btn_start.setStyleSheet("background-color: #28a745; color: white; font-weight: bold; height: 40px;")
        self.btn_start.clicked.connect(self.start_mission_sequence)
        
        btn_stop = QPushButton("GÖREVİ DURDUR (Hold)")
        btn_stop.setStyleSheet("background-color: #ffc107; color: black;")
        btn_stop.clicked.connect(lambda: self.set_mode('GUIDED')) # Guided moduna alarak durdurur
        
        auto_layout.addWidget(self.btn_start)
        auto_layout.addWidget(btn_stop)
        auto_group.setLayout(auto_layout)
        right_layout.addWidget(auto_group)

        # 3. Manuel Gimbal Kontrolü (YENİ ÖZELLİK)
        gimbal_group = QGroupBox("3. Manuel Gimbal Kontrolü")
        gimbal_layout = QFormLayout()
        
        self.spin_roll = QDoubleSpinBox()
        self.spin_roll.setRange(-180, 180)
        self.spin_pitch = QDoubleSpinBox()
        self.spin_pitch.setRange(-180, 180)
        self.spin_pitch.setValue(-90.0) # Varsayılan aşağı
        self.spin_yaw = QDoubleSpinBox()
        self.spin_yaw.setRange(-180, 180)

        btn_set_gimbal = QPushButton("Gimbal'ı Gönder")
        btn_set_gimbal.clicked.connect(self.manual_gimbal_control)

        gimbal_layout.addRow("Roll:", self.spin_roll)
        gimbal_layout.addRow("Pitch:", self.spin_pitch)
        gimbal_layout.addRow("Yaw:", self.spin_yaw)
        gimbal_layout.addRow(btn_set_gimbal)
        gimbal_group.setLayout(gimbal_layout)
        right_layout.addWidget(gimbal_group)

        # 4. Acil Durum
        safe_group = QGroupBox("Güvenlik & İniş")
        safe_layout = QHBoxLayout()
        self.btn_rtl = QPushButton("RTL (Eve Dön)")
        self.btn_rtl.setStyleSheet("background-color: #17a2b8; color: white;")
        self.btn_rtl.clicked.connect(lambda: self.set_mode('RTL'))

        self.btn_land = QPushButton("LAND (İniş)")
        self.btn_land.setStyleSheet("background-color: #dc3545; color: white;")
        self.btn_land.clicked.connect(lambda: self.set_mode('LAND'))

        safe_layout.addWidget(self.btn_rtl)
        safe_layout.addWidget(self.btn_land)
        safe_group.setLayout(safe_layout)
        right_layout.addWidget(safe_group)

        # Log
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        right_layout.addWidget(self.txt_log)

        main_layout.addLayout(right_layout, stretch=1)

    # --- Fonksiyonlar ---
    def select_file(self):
        fname, _ = QFileDialog.getOpenFileName(self, 'Dosya Seç', str(Path.home()), "Waypoints (*.waypoints *.txt)")
        if fname:
            self.txt_filepath.setText(fname)
            self.append_log(f"Seçildi: {Path(fname).name}")

    def start_mission_sequence(self):
        wp_path = self.txt_filepath.text()
        if not wp_path:
            self.append_log("HATA: Dosya seçilmedi!")
            return
        
        self.btn_start.setEnabled(False) # Butonu kilitle
        self.btn_start.setText("Görev Yükleniyor...")
        
        self.mission_worker = MissionWorker(self.node, wp_path)
        self.mission_worker.log_signal.connect(self.update_log_signal)
        # Görev bitince (başarılı/başarısız farketmez) butonu aç
        self.mission_worker.finished_signal.connect(self.on_mission_finished)
        self.mission_worker.start()

    def on_mission_finished(self):
        """Görev thread'i bittiğinde çalışır"""
        self.btn_start.setEnabled(True)
        self.btn_start.setText("GÖREVİ BAŞLAT")
        self.append_log("--- İşlem Dizisi Sonlandı ---")

    def manual_gimbal_control(self):
        r = self.spin_roll.value()
        p = self.spin_pitch.value()
        y = self.spin_yaw.value()
        self.node.send_gimbal_cmd(r, p, y)
        self.append_log(f"Gimbal Komutu: R:{r} P:{p} Y:{y}")

    def set_mode(self, mode):
        self.append_log(f"Mod isteği: {mode}")
        req = SetMode.Request(custom_mode=mode)
        self.node.mode_cli.call_async(req)

    # --- UI Updates ---
    def emit_image(self, cv_img): self.update_image_signal.emit(cv_img)
    def emit_log(self, msg): self.update_log_signal.emit(msg)
    def emit_status(self, msg): self.update_status_signal.emit(msg)

    @Slot(np.ndarray)
    def update_camera_display(self, cv_img):
        rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qt_img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        self.video_label.setPixmap(QPixmap.fromImage(qt_img).scaled(self.video_label.size(), Qt.KeepAspectRatio))

    @Slot(str)
    def append_log(self, msg):
        self.txt_log.append(msg)
        self.txt_log.verticalScrollBar().setValue(self.txt_log.verticalScrollBar().maximum())

    @Slot(State)
    def update_status_labels(self, state):
        self.lbl_mode.setText(f"Mod: {state.mode}")
        self.lbl_armed.setText(f"Arm: {'EVET' if state.armed else 'HAYIR'}")
        self.lbl_alt.setText(f"İrtifa: {self.node.current_alt:.2f}m")

# ------------------------------------------------------------------
# Main
# ------------------------------------------------------------------
def main():
    rclpy.init()
    drone_node = DroneNode()
    
    executor = MultiThreadedExecutor()
    executor.add_node(drone_node)
    
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    window = MainWindow(drone_node)
    window.show()

    try:
        sys.exit(app.exec())
    finally:
        drone_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()