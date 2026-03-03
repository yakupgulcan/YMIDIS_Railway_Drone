#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import torch
import cv2
import numpy as np
from transformers import SegformerForSemanticSegmentation, SegformerImageProcessor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Float64

MODEL_PATH = "/home/yakupn22/Downloads/checkpoint-3184"
DEVICE = "cuda" if torch.cuda.is_available() else "cpu"
INPUT_SIZE = (512, 512)


class SegFormerNode(Node):

    def __init__(self):
        super().__init__("segformer_node")

        self.bridge = CvBridge()

        # Görüntü input
        self.subscription = self.create_subscription(
            Image,
            "/camera/image",
            self.image_callback,
            10
        )

        # Overlay yayın
        self.overlay_pub = self.create_publisher(
            Image,
            "/segmentation_overlay",
            10
        )

        # Center ve yaw bilgilerini yayın
        self.info_pub = self.create_publisher(
            Float32MultiArray,
            "/ray_center_yaw",
            10
        )

        self.current_altitude = 0.0

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.alt_cb, qos_profile)

        self.get_logger().info("Model yükleniyor...")

        self.model = SegformerForSemanticSegmentation.from_pretrained(MODEL_PATH).to(DEVICE)
        self.processor = SegformerImageProcessor.from_pretrained(MODEL_PATH)
        self.model.eval()

        self.get_logger().info("Model hazır ✅")

    def alt_cb(self, msg):
        self.current_altitude = msg.data
    
    def calculate_lateral_error_meter(self, lateral_error):
        fov_h = 2.0 # Radyan (Gazebo config'den)
        image_width_px = 640
        
        # Kameranın gördüğü toplam yatay alanın metre cinsinden genişliği
        real_world_width_m = 2 * self.current_altitude * np.tan(fov_h / 2)
        
        # 1 pikselin metre cinsinden değeri
        meters_per_pixel = real_world_width_m / image_width_px
        
        # Yanal sapmayı metreye çevirme
        lateral_error_m = lateral_error * meters_per_pixel

        return lateral_error_m
    def image_callback(self, msg):

        # ROS → OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, _ = rgb.shape

        # Resize
        resized = cv2.resize(rgb, INPUT_SIZE)

        inputs = self.processor(images=resized, return_tensors="pt").to(DEVICE)

        with torch.no_grad():
            outputs = self.model(**inputs)

        logits = outputs.logits

        upsampled_logits = torch.nn.functional.interpolate(
            logits,
            size=INPUT_SIZE,
            mode="bilinear",
            align_corners=False
        )

        pred = upsampled_logits.argmax(dim=1)[0].cpu().numpy()

        # Orijinal boyuta geri büyüt
        pred_large = cv2.resize(pred.astype("uint8"), (w, h), interpolation=cv2.INTER_NEAREST)

        # --- Ray Center, Yaw Error ve Line Fit ---
        ys, xs = np.where(pred_large == 1)
        
        # Ekranın merkez koordinatları (Dronun bulunduğu referans noktası)
        center_x_img = w / 2
        center_y_img = h / 2

        if len(xs) > 50: # Yeterli segmentasyon pikseli varsa
            # 1. OpenCV ile Doğru Uydurma (Dikey doğrular için çok daha kararlıdır)
            points = np.column_stack((xs, ys)).astype(np.float32)
            [vx, vy, x, y] = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)
            
            vx = float(vx[0])
            vy = float(vy[0])
            x = float(x[0])
            y = float(y[0])

            # Vektörün yönünü kameranın ileri yönüne (yukarı, yani -Y) çevirelim
            if vy > 0:
                vx = -vx
                vy = -vy

            # 2. Yaw Açısı Hatası (Radyan cinsinden)
            # Dronun burnu tam karşıya (yukarı) bakıyor kabul edersek:
            yaw_error = float(np.arctan2(vx, -vy)) 

            # 3. Yanal Sapma (Lateral Error)
            # Ekranın tam ortasından (center_y_img) yatay olarak geçen hizadaki ray merkezini bulalım
            if abs(vy) > 1e-4:
                track_x_at_center = x + (center_y_img - y) * (vx / vy)
            else:
                track_x_at_center = x
            
            # Sağda ise pozitif, solda ise negatif sapma (Piksel cinsinden)
            lateral_error = float(track_x_at_center - center_x_img)

            # --- Sınırlandırma (Görüntüde ray kaybolurken sonsuza gitmesini önlemek için) ---
            # Maksimum sapmayı görüntü genişliğinin 2 katı ile sınırla ki program çökmesin (Overflow).
            max_px_error = float(w * 2.0)
            lateral_error = float(np.clip(lateral_error, -max_px_error, max_px_error))
            track_x_at_center = center_x_img + lateral_error

            lateral_error_m = self.calculate_lateral_error_meter(lateral_error)

            # --- Görselleştirme (Overlay) ---
            # Segmentasyon maskesini boyama
            mask_colored = np.zeros_like(rgb)
            mask_colored[pred_large == 1] = [0, 255, 0]
            overlay = cv2.addWeighted(rgb, 0.7, mask_colored, 0.3, 0)

            # Rayın tahmini yönelimi (Kırmızı çizgi)
            t0, t1 = -h, h
            pt1 = (int(x + t0*vx), int(y + t0*vy))
            pt2 = (int(x + t1*vx), int(y + t1*vy))
            cv2.line(overlay, pt1, pt2, (0, 0, 255), 2)

            # Kameranın (Dronun) Merkez Ekseni (Sarı çizgi)
            cv2.line(overlay, (int(center_x_img), 0), (int(center_x_img), h), (0, 255, 255), 1)

            # Yanal Sapmayı Çizdirme (Mor çizgi ile dron merkezi ve ray merkezi arası)
            cv2.line(overlay, (int(center_x_img), int(center_y_img)), (int(track_x_at_center), int(center_y_img)), (255, 0, 255), 3)
            cv2.circle(overlay, (int(track_x_at_center), int(center_y_img)), 5, (255, 0, 0), -1)

            # Ekrana Değerleri Yazdırma
            cv2.putText(overlay, f"Lat Err: {lateral_error_m:.2f} m", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            cv2.putText(overlay, f"Yaw Err: {np.degrees(yaw_error):.1f} deg", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        else:
            # Segmentasyon bulunamazsa Failsafe
            lateral_error = 0.0
            yaw_error = 0.0
            lateral_error_m = 0.0
            overlay = rgb.copy()
            cv2.putText(overlay, "RAY BULUNAMADI", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 3)

        overlay_bgr = cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR)

        # 🔥 Görselleştirme
        cv2.imshow("SegFormer Prediction + Centerline", overlay_bgr)
        cv2.waitKey(1)

        # Publish overlay
        msg_out = self.bridge.cv2_to_imgmsg(overlay_bgr, encoding="bgr8")
        self.overlay_pub.publish(msg_out)

        # Publish info (Artık [Yanal_Sapma_Piksel, Yaw_Hatasi_Radyan] gönderiyor)
        info_msg = Float32MultiArray()
        info_msg.data = [lateral_error_m, yaw_error]
        self.info_pub.publish(info_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SegFormerNode()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
