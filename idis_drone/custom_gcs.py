#!/usr/bin/env python3
"""
Gelişmiş Drone Kontrol GUI (ROS 2, MAVROS, PySide6)
DÜZELTME V3: Eksik 'emit_' fonksiyonları eklendi. Attribute Error giderildi.
"""

import sys
import os
import time
import threading
import math
import cv2
import numpy as np
from pathlib import Path

# --- KRİTİK AYARLAR ---
# Matplotlib import edilmeden önce PySide6 kullanılacağını belirtiyoruz.
os.environ["QT_API"] = "pyside6"

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from mavros_msgs.msg import State, MountControl, Waypoint, ParamValue, OverrideRCIn
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, WaypointPush, ParamGet, ParamSet
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float64
from cv_bridge import CvBridge, CvBridgeError

# PySide6 Imports
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                               QHBoxLayout, QPushButton, QLabel, QTextEdit, 
                               QLineEdit, QFileDialog, QGroupBox, QDoubleSpinBox, 
                               QFormLayout, QTabWidget, QGridLayout, QMessageBox, QComboBox)
from PySide6.QtCore import QThread, Signal, Slot, Qt, QTimer
from PySide6.QtGui import QImage, QPixmap

# Matplotlib Imports (QtAgg Backend)
import matplotlib
matplotlib.use('QtAgg') 
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

# ------------------------------------------------------------------
# 1. ROS 2 Node
# ------------------------------------------------------------------
class DroneNode(Node):
    def __init__(self):
        super().__init__('drone_gui_node')
        
        self.current_state = State()
        self.current_alt = 0.0
        self.local_pos = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.bridge = CvBridge()
        
        # Callback referansları (GUI tarafından atanacak)
        self.image_cb_func = None
        self.log_cb_func = None
        self.state_cb_func = None

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(State, '/mavros/state', self.state_cb, qos_profile)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.alt_cb, qos_profile)
        self.create_subscription(Image, '/camera/image', self.image_cb, qos_profile)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.local_pos_cb, qos_profile)

        self.mount_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)
        self.vel_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.rc_pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)

        self.arming_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.waypoint_push_cli = self.create_client(WaypointPush, '/mavros/mission/push')
        
        self.param_get_cli = self.create_client(ParamGet, '/mavros/param/get')
        self.param_set_cli = self.create_client(ParamSet, '/mavros/param/set')

    def state_cb(self, msg):
        self.current_state = msg
        if self.state_cb_func: self.state_cb_func(msg)

    def alt_cb(self, msg):
        self.current_alt = msg.data

    def local_pos_cb(self, msg):
        self.local_pos['x'] = msg.pose.position.x
        self.local_pos['y'] = msg.pose.position.y
        self.local_pos['z'] = msg.pose.position.z
        
        # Calculate yaw from quaternion
        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.local_pos['yaw'] = math.atan2(siny_cosp, cosy_cosp)

    def image_cb(self, msg):
        if self.image_cb_func:
            try:
                cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                self.image_cb_func(cv_img)
            except CvBridgeError: pass

    def send_gimbal_cmd(self, roll, pitch, yaw):
        msg = MountControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.mode = 2 
        msg.pitch = float(pitch)
        msg.roll = float(roll)
        msg.yaw = float(yaw)
        self.mount_pub.publish(msg)

    def send_vel_cmd(self, vx, vy, vz, yaw_rate=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        msg.twist.angular.z = float(yaw_rate)
        self.vel_pub.publish(msg)

    def send_rc_override(self, throttle_pwm):
        msg = OverrideRCIn()
        msg.channels = [65535] * 18
        msg.channels[0] = 1500 # Roll
        msg.channels[1] = 1500 # Pitch
        msg.channels[2] = int(throttle_pwm) # Throttle
        msg.channels[3] = 1500 # Yaw
        self.rc_pub.publish(msg)

# ------------------------------------------------------------------
# 2. Worker Threads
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
# 2.5. Takeoff Worker (RC Override P-Controller)
# ------------------------------------------------------------------
class TakeoffWorker(QThread):
    log_signal = Signal(str)
    finished_signal = Signal()
    
    def __init__(self, node: DroneNode, alt: float):
        super().__init__()
        self.node = node
        
        self.TARGET_ALTITUDE = alt
        self.KP_ALTITUDE = 12.0
        self.HOVER_PWM = 1500
        self.MAX_PWM = 1750
        self.MIN_PWM = 1250
        self.ACCEPTANCE_ERROR = 1.0

        self.takeoff_achieved = False
        self.is_target_reached = False
        self.running = True

    def calculate_throttle(self):
        error = self.TARGET_ALTITUDE - self.node.current_alt

        if abs(error) < self.ACCEPTANCE_ERROR:
            self.is_target_reached = True
            return self.HOVER_PWM

        control_output = error * self.KP_ALTITUDE
        target_pwm = self.HOVER_PWM + control_output
        return int(max(self.MIN_PWM, min(self.MAX_PWM, target_pwm)))

    def run(self):
        self.log_signal.emit(f"--- RC Override Takeoff Başlatılıyor (Hedef: {self.TARGET_ALTITUDE}m) ---")
        
        while self.running:
            if self.takeoff_achieved:
                self.log_signal.emit("İrtifaya ulaşıldı, mod GUIDED'a çekiliyor ve RC sıfırlanıyor...")
                self.node.mode_cli.call_async(SetMode.Request(custom_mode="GUIDED"))
                self.node.send_rc_override(0)
                break

            if not self.node.current_state.connected:
                time.sleep(0.05)
                continue

            # 1. ARM ve STABILIZE kontrolü
            if self.node.current_state.mode != "STABILIZE" and not self.is_target_reached:
                self.node.mode_cli.call_async(SetMode.Request(custom_mode="STABILIZE"))
                self.node.send_rc_override(1500)
                time.sleep(0.5)
                continue
            
            if not self.node.current_state.armed:
                self.node.arming_cli.call_async(CommandBool.Request(value=True))
                self.node.send_rc_override(1000)
                time.sleep(0.5)
                continue

            # 2. P Kontrolcü ile Yükselme
            throttle_pwm = self.calculate_throttle()
            self.node.send_rc_override(throttle_pwm)

            # Bilgi yazdırma oranı düşürüldü ki arayüzü boğmasın
            if hasattr(self, 'print_counter'):
                self.print_counter += 1
            else:
                self.print_counter = 0

            if self.print_counter % 20 == 0:
                self.log_signal.emit(f"Alt: {self.node.current_alt:.1f}m | PWM: {throttle_pwm}")
            
            if self.is_target_reached:
                self.takeoff_achieved = True

            time.sleep(0.05) # 20 Hz (0.05s) bekleme

        self.finished_signal.emit()

    def stop(self):
        self.running = False
        self.node.send_rc_override(0)
        self.finished_signal.emit()

# ------------------------------------------------------------------
# 3. Param Worker
# ------------------------------------------------------------------
class ParamWorker(QThread):
    result_signal = Signal(str, float, int)

    def __init__(self, node: DroneNode, param_id, operation, value=None, val_type=None):
        super().__init__()
        self.node = node
        self.param_id = param_id
        self.operation = operation
        self.value = value
        self.val_type = val_type

    def run(self):
        if self.operation == 'GET':
            if not self.node.param_get_cli.service_is_ready():
                self.result_signal.emit("Servis Hazır Değil", 0.0, 0)
                return
            req = ParamGet.Request(param_id=self.param_id)
            future = self.node.param_get_cli.call_async(req)
            while not future.done(): time.sleep(0.01)
            res = future.result()
            if res.success:
                self.result_signal.emit("OK", res.value.real, res.value.integer)
            else:
                self.result_signal.emit("Bulunamadı", 0.0, 0)

        elif self.operation == 'SET':
            req = ParamSet.Request()
            req.param_id = self.param_id
            val_msg = ParamValue()
            
            if self.val_type == 'int':
                val_msg.integer = int(self.value)
                val_msg.real = 0.0
            else:
                val_msg.real = float(self.value)
                val_msg.integer = 0
            
            req.value = val_msg
            future = self.node.param_set_cli.call_async(req)
            while not future.done(): time.sleep(0.01)
            res = future.result()
            if res.success:
                self.result_signal.emit(f"SET OK: {self.param_id}", res.value.real, res.value.integer)
            else:
                self.result_signal.emit("SET FAIL", 0.0, 0)

# ------------------------------------------------------------------
# 4. Ana GUI
# ------------------------------------------------------------------
class MainWindow(QMainWindow):
    # Sinyaller
    update_image_signal = Signal(np.ndarray)
    update_log_signal = Signal(str)
    update_status_signal = Signal(State)

    def __init__(self, ros_node: DroneNode):
        super().__init__()
        self.node = ros_node
        self.setWindowTitle("İDİS UAV GCS")
        self.resize(1200, 800)

        # HATA DÜZELTME: Bu fonksiyonlar artık aşağıda tanımlı
        self.node.image_cb_func = self.emit_image
        self.node.log_cb_func = self.emit_log
        self.node.state_cb_func = self.emit_status

        self.update_image_signal.connect(self.update_cam)
        self.update_log_signal.connect(self.append_log)
        self.update_status_signal.connect(self.update_status)

        self.waypoints_visual_data = [] 
        self.drone_path_x = []
        self.drone_path_y = []

        self.init_ui()

        self.map_timer = QTimer()
        self.map_timer.timeout.connect(self.update_map_plot)
        self.map_timer.start(200)
        
        # Velocity Control Timer
        self.vel_timer = QTimer()
        self.vel_timer.timeout.connect(self.publish_manual_vel)
        self.vel_timer.start(100) # 10Hz
        self.manual_vx = 0.0
        self.manual_vy = 0.0
        self.manual_vz = 0.0
        self.manual_yaw = 0.0

    # --- EKSİK OLAN KÖPRÜ FONKSİYONLAR EKLENDİ ---
    def emit_image(self, cv_img):
        self.update_image_signal.emit(cv_img)

    def emit_log(self, msg):
        self.update_log_signal.emit(msg)

    def emit_status(self, msg):
        self.update_status_signal.emit(msg)
    # ---------------------------------------------

    def init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)

        # SOL PANEL
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        
        self.lbl_video = QLabel("Kamera Yok")
        self.lbl_video.setMinimumSize(480, 360)
        self.lbl_video.setStyleSheet("background-color: #000; color: #fff; border: 1px solid #555;")
        self.lbl_video.setAlignment(Qt.AlignCenter)
        left_layout.addWidget(self.lbl_video)

        status_box = QGroupBox("Drone Durumu")
        s_layout = QGridLayout()
        self.lbl_mode = QLabel("MOD: ---")
        self.lbl_arm = QLabel("ARM: ---")
        self.lbl_alt = QLabel("ALT: 0.0m")
        self.lbl_gps = QLabel("POS: 0,0")
        
        font = self.lbl_mode.font(); font.setBold(True); font.setPointSize(10)
        for l in [self.lbl_mode, self.lbl_arm, self.lbl_alt, self.lbl_gps]: l.setFont(font)
        
        s_layout.addWidget(self.lbl_mode, 0, 0)
        s_layout.addWidget(self.lbl_arm, 0, 1)
        s_layout.addWidget(self.lbl_alt, 1, 0)
        s_layout.addWidget(self.lbl_gps, 1, 1)
        status_box.setLayout(s_layout)
        left_layout.addWidget(status_box)

        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumHeight(150)
        left_layout.addWidget(self.txt_log)
        
        main_layout.addWidget(left_panel, stretch=4)

        # SAĞ PANEL (Tabs)
        self.tabs = QTabWidget()
        
        self.tab_main = QWidget()
        self.init_tab_main()
        self.tabs.addTab(self.tab_main, "Ana Kontrol")

        self.tab_modes = QWidget()
        self.init_tab_modes()
        self.tabs.addTab(self.tab_modes, "Uçuş Modları")

        self.tab_map = QWidget()
        self.init_tab_map()
        self.tabs.addTab(self.tab_map, "Harita")

        self.tab_manual = QWidget()
        self.init_tab_manual()
        self.tabs.addTab(self.tab_manual, "Manuel Kontrol")

        self.tab_params = QWidget()
        self.init_tab_params()
        self.tabs.addTab(self.tab_params, "Parametreler")

        main_layout.addWidget(self.tabs, stretch=5)

    def init_tab_main(self):
        layout = QVBoxLayout(self.tab_main)

        gb_mission = QGroupBox("Otonom Görev")
        l_miss = QVBoxLayout()
        h_file = QHBoxLayout()
        self.txt_file = QLineEdit()
        self.txt_file.setPlaceholderText("Waypoint dosyası...")
        btn_sel = QPushButton("...")
        btn_sel.setMaximumWidth(40)
        btn_sel.clicked.connect(self.select_file)
        h_file.addWidget(self.txt_file)
        h_file.addWidget(btn_sel)
        
        self.btn_start = QPushButton("GÖREVİ YÜKLE VE BAŞLAT")
        self.btn_start.setStyleSheet("background-color: green; color: white; font-weight: bold; padding: 10px;")
        self.btn_start.clicked.connect(self.start_mission)

        l_miss.addLayout(h_file)
        l_miss.addWidget(self.btn_start)
        gb_mission.setLayout(l_miss)
        layout.addWidget(gb_mission)

        gb_gimbal = QGroupBox("Gimbal Kontrolü")
        form = QFormLayout()
        self.sp_roll = QDoubleSpinBox(); self.sp_roll.setRange(-90, 90)
        self.sp_pitch = QDoubleSpinBox(); self.sp_pitch.setRange(-90, 0); self.sp_pitch.setValue(-90)
        self.sp_yaw = QDoubleSpinBox(); self.sp_yaw.setRange(-180, 180)
        btn_gimbal = QPushButton("Açıyı Gönder")
        btn_gimbal.clicked.connect(lambda: self.node.send_gimbal_cmd(self.sp_roll.value(), self.sp_pitch.value(), self.sp_yaw.value()))
        
        form.addRow("Roll:", self.sp_roll)
        form.addRow("Pitch:", self.sp_pitch)
        form.addRow("Yaw:", self.sp_yaw)
        form.addRow(btn_gimbal)
        gb_gimbal.setLayout(form)
        layout.addWidget(gb_gimbal)

        gb_safe = QGroupBox("Acil Durum")
        l_safe = QHBoxLayout()
        btn_rtl = QPushButton("RTL"); btn_rtl.setStyleSheet("background-color: orange;")
        btn_land = QPushButton("LAND"); btn_land.setStyleSheet("background-color: red; color: white;")
        btn_rtl.clicked.connect(lambda: self.set_mode("RTL"))
        btn_land.clicked.connect(lambda: self.set_mode("LAND"))
        l_safe.addWidget(btn_rtl)
        l_safe.addWidget(btn_land)
        
        self.sp_takeoff_alt = QDoubleSpinBox()
        self.sp_takeoff_alt.setRange(2.0, 100.0)
        self.sp_takeoff_alt.setValue(10.0)
        self.sp_takeoff_alt.setSuffix(" m")
        
        btn_takeoff = QPushButton("STABILIZE TAKEOFF (RC OVERRİDE)")
        btn_takeoff.setStyleSheet("background-color: #3498db; color: white; font-weight: bold;")
        btn_takeoff.clicked.connect(self.guided_takeoff)
        
        btn_stop_takeoff = QPushButton("TAKEOFF İPTAL")
        btn_stop_takeoff.setStyleSheet("background-color: #f39c12; color: white; font-weight: bold;")
        btn_stop_takeoff.clicked.connect(self.stop_takeoff)
        
        l_safe.addWidget(self.sp_takeoff_alt)
        l_safe.addWidget(btn_takeoff)
        l_safe.addWidget(btn_stop_takeoff)
        
        gb_safe.setLayout(l_safe)
        layout.addWidget(gb_safe)
        layout.addStretch()

    def init_tab_modes(self):
        layout = QGridLayout(self.tab_modes)
        modes = [
            ("STABILIZE", 0, 0), ("LOITER", 0, 1), ("POSHOLD", 0, 2),
            ("GUIDED", 1, 0), ("AUTO", 1, 1), ("RTL", 1, 2),
            ("LAND", 2, 0), ("BRAKE", 2, 1), ("THROW", 2, 2)
        ]
        
        for name, r, c in modes:
            btn = QPushButton(name)
            btn.setMinimumHeight(50)
            btn.setStyleSheet("font-weight: bold;")
            btn.clicked.connect(lambda checked=False, n=name: self.set_mode(n))
            layout.addWidget(btn, r, c)

    def init_tab_map(self):
        layout = QVBoxLayout(self.tab_map)
        
        self.fig = Figure(figsize=(5, 5), dpi=100)
        self.canvas = FigureCanvas(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title("Lokal Konum (X/Y)")
        self.ax.set_xlabel("East (m)")
        self.ax.set_ylabel("North (m)")
        self.ax.grid(True)
        
        self.plot_drone, = self.ax.plot([], [], 'ro', label='Drone')
        self.plot_path, = self.ax.plot([], [], 'r-', alpha=0.3)
        self.plot_wps, = self.ax.plot([], [], 'b*', markersize=10, label='WP')
        self.ax.legend()
        
        layout.addWidget(self.canvas)
        
        btn_clear = QPushButton("Yolu Temizle")
        btn_clear.clicked.connect(self.clear_map_path)
        layout.addWidget(btn_clear)

    def init_tab_manual(self):
        layout = QVBoxLayout(self.tab_manual)
        
        info_lbl = QLabel("Klavyeden Kontrol Etmek İçin Bu Sekmeye Tıklayın.\n"
                          "W: İleri, S: Geri, A: Sola, D: Sağa\n"
                          "YUKARI OK: Yüksel, AŞAĞI OK: Alçal\n"
                          "SOL OK: Sola Dön, SAĞ OK: Sağa Dön\n"
                          "Boşluk (Space): Durdur/Fren")
        info_lbl.setStyleSheet("font-size: 14px; font-weight: bold; color: #d35400;")
        info_lbl.setAlignment(Qt.AlignCenter)
        layout.addWidget(info_lbl)
        
        grid = QGridLayout()
        self.btn_up = QPushButton("YÜKSEL (↑)")
        self.btn_down = QPushButton("ALÇAL (↓)")
        self.btn_fwd = QPushButton("İLERİ (W)")
        self.btn_back = QPushButton("GERİ (S)")
        self.btn_left = QPushButton("SOLA GİT (A)")
        self.btn_right = QPushButton("SAĞA GİT (D)")
        self.btn_yaw_left = QPushButton("SOLA DÖN (←)")
        self.btn_yaw_right = QPushButton("SAĞA DÖN (→)")
        self.btn_stop = QPushButton("DURDUR (SPACE)")
        self.btn_stop.setStyleSheet("background-color: red; color: white; font-weight: bold; height: 50px;")
        
        # Connect buttons to manual velocity setters
        speed = 2.0
        self.btn_fwd.pressed.connect(lambda: self.set_manual_vel(speed, 0, 0, 0))
        self.btn_back.pressed.connect(lambda: self.set_manual_vel(-speed, 0, 0, 0))
        self.btn_left.pressed.connect(lambda: self.set_manual_vel(0, speed, 0, 0)) # ENU frame y is left
        self.btn_right.pressed.connect(lambda: self.set_manual_vel(0, -speed, 0, 0))
        self.btn_up.pressed.connect(lambda: self.set_manual_vel(0, 0, speed, 0))
        self.btn_down.pressed.connect(lambda: self.set_manual_vel(0, 0, -speed, 0))
        self.btn_yaw_left.pressed.connect(lambda: self.set_manual_vel(0, 0, 0, 0.5))
        self.btn_yaw_right.pressed.connect(lambda: self.set_manual_vel(0, 0, 0, -0.5))
        self.btn_stop.pressed.connect(lambda: self.set_manual_vel(0, 0, 0, 0))
        
        # Stop on release
        for btn in [self.btn_fwd, self.btn_back, self.btn_left, self.btn_right, self.btn_up, self.btn_down, self.btn_yaw_left, self.btn_yaw_right]:
            btn.released.connect(lambda: self.set_manual_vel(0, 0, 0, 0))
            btn.setMinimumHeight(40)

        grid.addWidget(self.btn_fwd, 0, 1)
        grid.addWidget(self.btn_left, 1, 0)
        grid.addWidget(self.btn_stop, 1, 1)
        grid.addWidget(self.btn_right, 1, 2)
        grid.addWidget(self.btn_back, 2, 1)
        
        grid.addWidget(self.btn_up, 0, 3)
        grid.addWidget(self.btn_down, 2, 3)
        grid.addWidget(self.btn_yaw_left, 1, 3)
        grid.addWidget(self.btn_yaw_right, 1, 4)
        
        layout.addLayout(grid)
        layout.addStretch()
        
        # Enable key events for this tab
        self.tab_manual.setFocusPolicy(Qt.StrongFocus)
        self.tab_manual.keyPressEvent = self.manual_key_press
        self.tab_manual.keyReleaseEvent = self.manual_key_release

    def init_tab_params(self):
        layout = QVBoxLayout(self.tab_params)
        
        form = QFormLayout()
        self.txt_param_id = QLineEdit()
        self.txt_param_id.setPlaceholderText("Örn: GPS_TYPE, RTL_ALT")
        
        self.lbl_param_val = QLabel("Değer: ---")
        self.lbl_param_val.setStyleSheet("font-size: 14px; font-weight: bold; color: blue;")
        
        btn_get = QPushButton("Parametreyi Oku (GET)")
        btn_get.clicked.connect(self.get_param)
        
        self.txt_new_val = QLineEdit()
        self.txt_new_val.setPlaceholderText("Yeni değer...")
        
        self.combo_type = QComboBox()
        self.combo_type.addItems(["Integer (Tam Sayı)", "Float (Ondalık)"])
        
        btn_set = QPushButton("Parametreyi Yaz (SET)")
        btn_set.setStyleSheet("background-color: #d9534f; color: white;")
        btn_set.clicked.connect(self.set_param)

        form.addRow("Parametre ID:", self.txt_param_id)
        form.addRow(btn_get)
        form.addRow("Mevcut Değer:", self.lbl_param_val)
        form.addRow("---", QLabel(""))
        form.addRow("Yeni Değer:", self.txt_new_val)
        form.addRow("Veri Tipi:", self.combo_type)
        form.addRow(btn_set)
        
        gb = QGroupBox("MAVROS Parametre Arayüzü")
        gb.setLayout(form)
        layout.addWidget(gb)
        layout.addStretch()

    def select_file(self):
        f, _ = QFileDialog.getOpenFileName(self, "Dosya", str(Path.home()), "Waypoints (*.waypoints *.txt)")
        if f:
            self.txt_file.setText(f)
            self.parse_waypoints_for_map(f)

    def set_mode(self, mode):
        self.append_log(f"Mod İsteği: {mode}")
        req = SetMode.Request(custom_mode=mode)
        self.node.mode_cli.call_async(req)

    def start_mission(self):
        if not self.txt_file.text(): return
        self.btn_start.setEnabled(False)
        self.worker = MissionWorker(self.node, self.txt_file.text())
        self.worker.log_signal.connect(self.update_log_signal)
        self.worker.finished_signal.connect(lambda: self.btn_start.setEnabled(True))
        self.worker.start()

    def get_param(self):
        pid = self.txt_param_id.text().strip()
        if not pid: return
        self.append_log(f"Param Oku: {pid}")
        self.p_worker = ParamWorker(self.node, pid, 'GET')
        self.p_worker.result_signal.connect(self.on_param_result)
        self.p_worker.start()

    def set_param(self):
        pid = self.txt_param_id.text().strip()
        val_str = self.txt_new_val.text().strip()
        if not pid or not val_str: return
        
        p_type = 'int' if self.combo_type.currentIndex() == 0 else 'float'
        self.append_log(f"Param Yaz: {pid} -> {val_str} ({p_type})")
        
        self.p_worker = ParamWorker(self.node, pid, 'SET', val_str, p_type)
        self.p_worker.result_signal.connect(self.on_param_result)
        self.p_worker.start()

    def on_param_result(self, msg, val_real, val_int):
        if "SET OK" in msg:
            self.append_log(msg)
            if val_int != 0: self.lbl_param_val.setText(f"Değer: {val_int} (Int)")
            else: self.lbl_param_val.setText(f"Değer: {val_real:.4f} (Float)")
        elif "OK" in msg:
            if val_int != 0:
                self.lbl_param_val.setText(f"Değer: {val_int} (Int)")
                self.combo_type.setCurrentIndex(0)
                self.txt_new_val.setText(str(val_int))
            else:
                self.lbl_param_val.setText(f"Değer: {val_real:.6f} (Float)")
                self.combo_type.setCurrentIndex(1)
                self.txt_new_val.setText(str(val_real))
        else:
            self.lbl_param_val.setText(f"HATA: {msg}")

    def parse_waypoints_for_map(self, filepath):
        self.waypoints_visual_data = []
        try:
            with open(filepath, 'r') as f:
                lines = f.readlines()
            
            ref_lat, ref_lon = None, None
            
            for line in lines:
                if line.startswith('QGC') or not line.strip(): continue
                cols = line.strip().split('\t')
                if len(cols) < 10: continue
                lat = float(cols[8])
                lon = float(cols[9])
                
                if lat == 0 and lon == 0: continue

                if ref_lat is None:
                    ref_lat, ref_lon = lat, lon
                    self.waypoints_visual_data.append((0, 0))
                else:
                    dy = (lat - ref_lat) * 111139 
                    dx = (lon - ref_lon) * 111139 * math.cos(math.radians(ref_lat))
                    self.waypoints_visual_data.append((dx, dy))
            
            self.update_map_plot()
            self.append_log(f"Harita: {len(self.waypoints_visual_data)} WP yüklendi.")

        except Exception as e:
            self.append_log(f"Harita parse hatası: {e}")

    def update_map_plot(self):
        x = self.node.local_pos['x']
        y = self.node.local_pos['y']
        
        self.drone_path_x.append(x)
        self.drone_path_y.append(y)
        if len(self.drone_path_x) > 500:
            self.drone_path_x.pop(0)
            self.drone_path_y.pop(0)

        self.plot_drone.set_data([x], [y])
        self.plot_path.set_data(self.drone_path_x, self.drone_path_y)
        
        if self.waypoints_visual_data:
            wpx = [p[0] for p in self.waypoints_visual_data]
            wpy = [p[1] for p in self.waypoints_visual_data]
            self.plot_wps.set_data(wpx, wpy)
        
        self.ax.relim()
        self.ax.autoscale_view()
        self.canvas.draw()

    def clear_map_path(self):
        self.drone_path_x = []
        self.drone_path_y = []

    def set_manual_vel(self, vx, vy, vz, yaw):
        self.manual_vx = vx
        self.manual_vy = vy
        self.manual_vz = vz
        self.manual_yaw = yaw

    def publish_manual_vel(self):
        if self.node.current_state.mode == "GUIDED":
            # Body Frame Transformation
            yaw = self.node.local_pos.get('yaw', 0.0)
            
            # self.manual_vx is Forward, self.manual_vy is Left
            world_vx = self.manual_vx * math.cos(yaw) - self.manual_vy * math.sin(yaw)
            world_vy = self.manual_vx * math.sin(yaw) + self.manual_vy * math.cos(yaw)
            
            self.node.send_vel_cmd(world_vx, world_vy, self.manual_vz, self.manual_yaw)

    def manual_key_press(self, event):
        if event.isAutoRepeat(): return
        key = event.key()
        speed = 2.0
        if key == Qt.Key_W: self.manual_vx = speed
        elif key == Qt.Key_S: self.manual_vx = -speed
        elif key == Qt.Key_A: self.manual_vy = speed
        elif key == Qt.Key_D: self.manual_vy = -speed
        elif key == Qt.Key_Up: self.manual_vz = speed
        elif key == Qt.Key_Down: self.manual_vz = -speed
        elif key == Qt.Key_Left: self.manual_yaw = 0.5
        elif key == Qt.Key_Right: self.manual_yaw = -0.5
        elif key == Qt.Key_Space: 
            self.manual_vx = 0.0
            self.manual_vy = 0.0
            self.manual_vz = 0.0
            self.manual_yaw = 0.0

    def manual_key_release(self, event):
        if event.isAutoRepeat(): return
        key = event.key()
        if key in (Qt.Key_W, Qt.Key_S): self.manual_vx = 0.0
        elif key in (Qt.Key_A, Qt.Key_D): self.manual_vy = 0.0
        elif key in (Qt.Key_Up, Qt.Key_Down): self.manual_vz = 0.0
        elif key in (Qt.Key_Left, Qt.Key_Right): self.manual_yaw = 0.0

    def guided_takeoff(self):
        if hasattr(self, 'takeoff_worker') and self.takeoff_worker.isRunning():
            self.append_log("Takeoff zaten çalışıyor!")
            return
            
        alt = self.sp_takeoff_alt.value()
        self.takeoff_worker = TakeoffWorker(self.node, alt)
        self.takeoff_worker.log_signal.connect(self.append_log)
        self.takeoff_worker.start()

    def stop_takeoff(self):
        if hasattr(self, 'takeoff_worker') and self.takeoff_worker.isRunning():
            self.takeoff_worker.stop()
            self.append_log("Takeoff IPTAL EDILDI!")

    @Slot(np.ndarray)
    def update_cam(self, cv_img):
        rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qt_img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        self.lbl_video.setPixmap(QPixmap.fromImage(qt_img).scaled(self.lbl_video.size(), Qt.KeepAspectRatio))

    @Slot(str)
    def append_log(self, msg):
        self.txt_log.append(msg)
        sb = self.txt_log.verticalScrollBar()
        sb.setValue(sb.maximum())

    @Slot(State)
    def update_status(self, s):
        self.lbl_mode.setText(f"MOD: {s.mode}")
        self.lbl_arm.setText(f"ARM: {'EVET' if s.armed else 'HAYIR'}")
        self.lbl_alt.setText(f"ALT: {self.node.current_alt:.1f}m")
        self.lbl_gps.setText(f"X:{self.node.local_pos['x']:.1f} Y:{self.node.local_pos['y']:.1f}")

def main():
    rclpy.init()
    node = DroneNode()
    
    exec = MultiThreadedExecutor()
    exec.add_node(node)
    
    thread = threading.Thread(target=exec.spin, daemon=True)
    thread.start()

    app = QApplication(sys.argv)
    win = MainWindow(node)
    win.show()

    try:
        sys.exit(app.exec())
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()