#!/usr/bin/env python3
import argparse
import rclpy
from rclpy.node import Node
import numpy as np
import os
from datetime import datetime
from std_msgs.msg import Float32MultiArray
from mavros_msgs.msg import PositionTarget
from geometry_msgs.msg import TwistStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from idis_drone.rail_data_logger import CsvWriter

class RailFollower(Node):
    def __init__(self, log_suffix: str = ""):
        super().__init__('rail_follower_lqg') 

        # --- 1. MATRİS TANIMLAMALARI ---
        self.dt = 0.1  
        
        self.A = np.array([[1, 0.1, 0.2, 0.01],
                          [0, 1, 0, 0],
                          [0, 0, 1, 0.1],
                          [0, 0, 0, 1]])

        self.B = np.array([[0.005, 0.000333],
                          [0.1, 0],
                          [0, 0.005],
                          [0, 0.1]])

        self.C = np.array([[1, 0, 0, 0],
                          [0, 0, 1, 0]])
        # # lqr GÜZEL K matrisi
        # self.K = np.array([[0.3038, 1.1819, 0.8856, 0.3083],
        #                   [0.3223, 0.2811, 1.7643, 2.5318]]) 

        self.K = np.array([[0.0818, 0.4426, 0.3443, 0.2518],
                          [0.1228, 0.2409, 0.8160, 1.3772]]) 

        # self.L = np.array([[0.9521, 0.0412],
        #                   [4.2105, 0.1834],
        #                   [0.0152, 0.9485],
        #                   [0.1834, 3.8921]])
        
        self.L = np.array([[1.5400, 0.2000],
                          [7.1200, 1.4500],
                          [0.0500, 1.5100],
                          [0.4500, 6.8800]])

        # --- 2. DURUM, KONTROL VE LİMİT DEĞİŞKENLERİ ---
        self.x_hat = np.zeros((4, 1))
        self.u = np.zeros((2, 1))
        self.y = np.zeros((2, 1))
        self.act_vx = 0.0        # body vx  — velocity_body'den
        self.act_vy = 0.0        # body vy
        self.act_yaw_rate = 0.0  # angular.z

        # Kontrolcü Limitleri (Fiziksel Satürasyon)
        self.max_vy = 10.2  # Maksimum yanal hız (m/s)
        self.max_wz = 10.1  # Maksimum dönüş hızı (rad/s)
        
        # # Ölü Bölge (Deadband)
        # self.deadband_y = 0.30    # 5 cm
        # self.deadband_yaw = 0.03  # ~1.7 derece

        # --- 3. ROS 2 ABONELİK VE YAYIN ---
        self.error_sub = self.create_subscription(
            Float32MultiArray,
            '/ray_center_yaw',
            self.error_callback,
            10
        )

        mavros_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.vel_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_body',
            self.velocity_callback,
            mavros_qos,
        )
        
        # raw/local topiğine PositionTarget(PositionIgnore VelBody) basıyoruz
        self.cmd_pub = self.create_publisher(
            PositionTarget, 
            '/mavros/setpoint_raw/local', 
            10
        )
        
        self.timer = self.create_timer(self.dt, self.control_loop)

        # --- 4. VERİ KAYIT ---
        log_dir = os.path.expanduser("~/rail_logs")
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = f"_{log_suffix}" if log_suffix else ""
        log_path = os.path.join(log_dir, f"rail_log_{ts}{suffix}.csv")
        self.csv = CsvWriter(log_path)

        self.get_logger().info("LQR Temelli Ray Takip Kontrolcüsü Başlatıldı.")

    def error_callback(self, msg):
        if len(msg.data) >= 2:
            # NOT: BODY_NED frame'de +Y sağa, -Y sola doğrudur. 
            # Kamera pikselleri de sağa doğru artar (+). 
            # Bu yüzden direkt eşleşir, (-) ile çarpmaya gerek yok. 
            # Eğer ters tepki verirse bu işaretleri eksi (-) yapın.
            raw_ey = msg.data[0]
            raw_epsi = msg.data[1]

            # if abs(raw_ey) < self.deadband_y:
            #     raw_ey = 0.0
            # if abs(raw_epsi) < self.deadband_yaw:
            #     raw_epsi = 0.0
            alpha = 0.3
            self.y[0, 0] = (1 - alpha) * self.y[0, 0] + alpha * raw_ey
            self.y[1, 0] = (1 - alpha) * self.y[1, 0] + alpha * raw_epsi

    def velocity_callback(self, msg: TwistStamped):
        self.act_vx       = msg.twist.linear.x
        self.act_vy       = msg.twist.linear.y
        self.act_yaw_rate = msg.twist.angular.z

    def control_loop(self):
        # --- ADIM 1: GÖZLEMCİ GÜNCELLEME ---
        measurement_error = self.y - (self.C @ self.x_hat)

        # Sürekli zaman gözlemci diferansiyel denklemi: dx_hat/dt = A*x_hat + B*u + L*(y - C*x_hat)
        self.x_hat = (self.A @ self.x_hat) + (self.B @ self.u) + (self.L @ measurement_error)

        # --- ADIM 2: KONTROL YASASI (LQR) VE SATÜRASYON ---
        u_raw = - (self.K @ self.x_hat)

        self.u[0, 0] = np.clip(u_raw[0, 0], -self.max_vy, self.max_vy)
        self.u[1, 0] = np.clip(u_raw[1, 0], -self.max_wz, self.max_wz)

        # # --- ADIM 2: KONTROL YASASI (LQR) ---
        # self.u = - (self.K @ self.x_hat)



        # --- ADIM 3: MAVROS ÇIKISI OLUŞTURMA (BODY_NED) ---
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg() 
        msg.header.frame_id = "base_link"

        # Frame tipini BODY_NED (X: İleri, Y: Sağ, Z: Aşağı) olarak belirliyoruz
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED

        # Velocity ve Yaw Rate aktif; Pozisyon, İvme ve Yaw Açısı Yoksayılıyor
        msg.type_mask = (
            PositionTarget.IGNORE_PX |
            PositionTarget.IGNORE_PY |
            PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW
        )
        
        # Hız komutları
        msg.velocity.x = 2.0  # İleri doğru sürekli hız
        msg.velocity.y = float(self.u[0, 0])  # Yanal hız (Sağa doğru +Y)
        msg.velocity.z = 0.0  # İrtifa sabit
        
        # Yaw Rate komutu
        msg.yaw_rate = float(self.u[1, 0]) # Z etrafında dönüş hızı

        self.cmd_pub.publish(msg)

        # --- ADIM 4: VERİ KAYIT ---
        self.csv.write(
            raw_ey=self.y[0, 0],
            raw_epsi=self.y[1, 0],
            cmd_vy=self.u[0, 0],
            cmd_wz=self.u[1, 0],
            act_vx=self.act_vx,
            act_vy=self.act_vy,
            act_yaw_rate=self.act_yaw_rate,
        )

    def destroy_node(self):
        self.csv.close()
        super().destroy_node()

def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--log-file", default="", metavar="SUFFIX",
                        help="Log dosyası için isteğe bağlı ek (örn: altitude=5m_kp=09)")
    known, remaining = parser.parse_known_args()

    rclpy.init(args=remaining)
    node = RailFollower(log_suffix=known.log_file)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()