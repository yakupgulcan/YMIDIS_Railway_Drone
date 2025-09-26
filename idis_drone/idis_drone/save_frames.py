#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, NavSatFix
from cv_bridge import CvBridge
import cv2
import os
import time
import json
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

"""
Description : 
---
Bu kod drone kamerasından aldığı görüntü verisini
frame olarak kaydeder. Kaydedilen frame bilgisi ile
beraber frames_details.json dosyasında da frame ile
ilişkili, konum, zaman ve dosya ismi verilerini tutar.
---

"""

class ImageSaver(Node):
    def __init__(self):
        super().__init__("image_saver")

        # Kaydedilecek klasör
        self.timestamp = time.strftime("%Y-%m-%d_%H-%M-%S")
        self.output_dir = os.path.expanduser(f"~/frames_{self.timestamp}")
        os.makedirs(self.output_dir, exist_ok=True)

        # JSON dosyası
        self.json_path = os.path.join(self.output_dir, "frames_details.json")
        self.frames_data = []

        # CvBridge
        self.bridge = CvBridge()

        # Frame sayacı
        self.frame_count = 0

        # Konum bilgisi için değişken
        self.current_gps = {"lat": None, "lon": None, "alt": None}

        # Abonelikler
        self.create_subscription(Image, "/camera/image", self.image_callback, 10)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self.gps_callback, qos_profile=qos)

        # Her saniyede 3 frame için timer (0.333 saniye aralıkla)
        self.timer = self.create_timer(1.0/3.0, self.save_frame)

        # Son alınan görüntü
        self.latest_image = None

        self.get_logger().info(f"Görüntü kaydedici başlatıldı. Klasör: {self.output_dir}")

    def gps_callback(self, msg: NavSatFix):
        self.current_gps["lat"] = msg.latitude
        self.current_gps["lon"] = msg.longitude
        self.current_gps["alt"] = msg.altitude

    def image_callback(self, msg: Image):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Görüntü dönüştürme hatası: {str(e)}")

    def save_frame(self):
        if self.latest_image is None:
            return

        filename = f"frame_{self.timestamp}_{self.frame_count:04d}.jpg"
        filepath = os.path.join(self.output_dir, filename)

        # Frame kaydet
        cv2.imwrite(filepath, self.latest_image)

        # Metadata ekle
        frame_info = {
            "filename": filename,
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "gps": self.current_gps.copy()
        }
        self.frames_data.append(frame_info)

        # JSON güncelle
        with open(self.json_path, "w") as f:
            json.dump(self.frames_data, f, indent=4)

        self.frame_count += 1
        if self.frame_count % 10 == 0:
            self.get_logger().info(f"{self.frame_count} frame kaydedildi. Son kaydedilen: {filename}")

    def destroy_node(self):
        # Çıkarken JSON kaydını garanti et
        with open(self.json_path, "w") as f:
            json.dump(self.frames_data, f, indent=4)
        self.get_logger().info(f"Toplam {self.frame_count} frame kaydedildi. JSON dosyası: {self.json_path}")
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ImageSaver() # TODO : Change class name
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Çıkış yapılıyor...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()



