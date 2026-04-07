#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float32MultiArray

# VelocityBody gönderimi için mavros_msgs içinden PositionTarget mesajını kullanacağız
from mavros_msgs.msg import PositionTarget

class RailFollower(Node):
    def __init__(self):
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

        self.K = np.array([[4.1523, 2.7641, 3.4812, 0.5428],
                          [1.0721, 0.5428, 9.8714, 4.2155]])

        self.L = np.array([[0.9521, 0.0412],
                          [4.2105, 0.1834],
                          [0.0152, 0.9485],
                          [0.1834, 3.8921]])

        # --- 2. DURUM, KONTROL VE LİMİT DEĞİŞKENLERİ ---
        self.x_hat = np.zeros((4, 1)) 
        self.u = np.zeros((2, 1))     
        self.y = np.zeros((2, 1))     

        # Kontrolcü Limitleri (Fiziksel Satürasyon)
        self.max_vy = 0.5  # Maksimum yanal hız (m/s)
        self.max_wz = 0.3  # Maksimum dönüş hızı (rad/s)
        
        # Ölü Bölge (Deadband)
        self.deadband_y = 0.05    # 5 cm
        self.deadband_yaw = 0.03  # ~1.7 derece

        # --- 3. ROS 2 ABONELİK VE YAYIN ---
        self.error_sub = self.create_subscription(
            Float32MultiArray, 
            '/ray_center_yaw', 
            self.error_callback, 
            10
        )
        
        # raw/local topiğine PositionTarget(PositionIgnore VelBody) basıyoruz
        self.cmd_pub = self.create_publisher(
            PositionTarget, 
            '/mavros/setpoint_raw/local', 
            10
        )
        
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info("LQR Temelli Ray Takip Kontrolcüsü Başlatıldı.")

    def error_callback(self, msg):
        if len(msg.data) >= 2:
            # NOT: BODY_NED frame'de +Y sağa, -Y sola doğrudur. 
            # Kamera pikselleri de sağa doğru artar (+). 
            # Bu yüzden direkt eşleşir, (-) ile çarpmaya gerek yok. 
            # Eğer ters tepki verirse bu işaretleri eksi (-) yapın.
            raw_ey = msg.data[0]
            raw_epsi = msg.data[1]

            if abs(raw_ey) < self.deadband_y:
                raw_ey = 0.0
            if abs(raw_epsi) < self.deadband_yaw:
                raw_epsi = 0.0

            self.y[0, 0] = raw_ey
            self.y[1, 0] = raw_epsi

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

def main(args=None):
    rclpy.init(args=args)
    node = RailFollower()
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