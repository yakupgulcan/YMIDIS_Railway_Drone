#!/usr/bin/env python3

import threading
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
INPUT_SIZE = (384, 384)

if DEVICE == "cuda":
    torch.backends.cudnn.benchmark = True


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
        if DEVICE == "cuda":
            self.model = self.model.half()
        # Processor sadece config okumak için yükle; normalizasyon manuel yapılıyor
        processor_cfg = SegformerImageProcessor.from_pretrained(MODEL_PATH)
        _dtype = torch.float16 if DEVICE == "cuda" else torch.float32
        # ImageNet normalizasyon parametreleri (1,3,1,1) şeklinde GPU'da tut
        _mean = getattr(processor_cfg, "image_mean", [0.485, 0.456, 0.406])
        _std  = getattr(processor_cfg, "image_std",  [0.229, 0.224, 0.225])
        self._norm_mean = torch.tensor(_mean, dtype=_dtype).view(1, 3, 1, 1).to(DEVICE)
        self._norm_std  = torch.tensor(_std,  dtype=_dtype).view(1, 3, 1, 1).to(DEVICE)
        self.model.eval()

        # Overlay çizimi için önceden ayrılmış buffer
        self._mask_colored = np.zeros((INPUT_SIZE[1], INPUT_SIZE[0], 3), dtype=np.uint8)

        # Görselleştirme throttle — her N frame'de bir imshow/overlay yayın
        self._vis_every = 3
        self._frame_count = 0

        # Inference thread setup
        self._latest_frame = None
        self._frame_lock = threading.Lock()
        self._frame_event = threading.Event()
        self._inference_thread = threading.Thread(target=self._inference_loop, daemon=True)
        self._inference_thread.start()

        self.get_logger().info(f"Model hazır ✅ | device={DEVICE} | input={INPUT_SIZE}")

    def alt_cb(self, msg):
        self.current_altitude = msg.data

    def calculate_lateral_error_meter(self, lateral_error):
        fov_h = 2.0  # Radyan (Gazebo config'den)
        image_width_px = INPUT_SIZE[0]  # Model giriş genişliği ile orantılı

        # Kameranın gördüğü toplam yatay alanın metre cinsinden genişliği
        real_world_width_m = 2 * self.current_altitude * np.tan(fov_h / 2)

        # 1 pikselin metre cinsinden değeri
        meters_per_pixel = real_world_width_m / image_width_px

        # Yanal sapmayı metreye çevirme
        lateral_error_m = lateral_error * meters_per_pixel

        return lateral_error_m

    def image_callback(self, msg):
        # Sadece frame'i al ve inference thread'ine ver, bloklama yok
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        with self._frame_lock:
            self._latest_frame = frame
        self._frame_event.set()

    def _inference_loop(self):
        while rclpy.ok():
            self._frame_event.wait()
            self._frame_event.clear()

            with self._frame_lock:
                frame = self._latest_frame

            if frame is None:
                continue

            self._process_frame(frame)

    def _process_frame(self, frame):
        self._frame_count += 1

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        # Resize to model input — tüm geometry hesaplamaları INPUT_SIZE alanında
        resized = cv2.resize(rgb, INPUT_SIZE)

        # Manuel normalizasyon: processor çağrısını (PIL + normalize) atla
        _dtype = torch.float16 if DEVICE == "cuda" else torch.float32
        t = torch.from_numpy(resized).permute(2, 0, 1).unsqueeze(0).to(dtype=_dtype, device=DEVICE) / 255.0
        t = (t - self._norm_mean) / self._norm_std
        inputs = {"pixel_values": t}

        with torch.no_grad():
            outputs = self.model(**inputs)

        logits = outputs.logits

        upsampled_logits = torch.nn.functional.interpolate(
            logits.float(),
            size=INPUT_SIZE,
            mode="bilinear",
            align_corners=False
        )

        pred = upsampled_logits.argmax(dim=1)[0].cpu().numpy().astype("uint8")

        # --- Ray Center, Yaw Error ve Line Fit (INPUT_SIZE uzayında) ---
        ys, xs = np.where(pred == 1)

        # Ekranın merkez koordinatları (INPUT_SIZE uzayında)
        center_x_img = INPUT_SIZE[0] / 2
        center_y_img = INPUT_SIZE[1] / 2

        do_vis = (self._frame_count % self._vis_every == 0)

        if len(xs) > 50:  # Yeterli segmentasyon pikseli varsa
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
            yaw_error = float(np.arctan2(vx, -vy))

            # 3. Yanal Sapma (Lateral Error)
            if abs(vy) > 1e-4:
                track_x_at_center = x + (center_y_img - y) * (vx / vy)
            else:
                track_x_at_center = x

            # Sağda ise pozitif, solda ise negatif sapma (Piksel cinsinden)
            lateral_error = float(track_x_at_center - center_x_img)

            # --- Sınırlandırma ---
            max_px_error = float(INPUT_SIZE[0] * 2.0)
            lateral_error = float(np.clip(lateral_error, -max_px_error, max_px_error))
            track_x_at_center = center_x_img + lateral_error

            lateral_error_m = self.calculate_lateral_error_meter(lateral_error)

            # --- Kontrol çıktısını hemen yayınla (overlay bekleme yok) ---
            info_msg = Float32MultiArray()
            info_msg.data = [lateral_error_m, yaw_error]
            self.info_pub.publish(info_msg)

            # --- Görselleştirme (her vis_every frame'de bir) ---
            if do_vis:
                self._mask_colored[:] = 0
                self._mask_colored[pred == 1] = [0, 255, 0]
                overlay = cv2.addWeighted(resized, 0.7, self._mask_colored, 0.3, 0)

                h = INPUT_SIZE[1]

                # Rayın tahmini yönelimi (Kırmızı çizgi)
                t0, t1 = -h, h
                pt1 = (int(x + t0*vx), int(y + t0*vy))
                pt2 = (int(x + t1*vx), int(y + t1*vy))
                cv2.line(overlay, pt1, pt2, (0, 0, 255), 2)

                # Kameranın (Dronun) Merkez Ekseni (Sarı çizgi)
                cv2.line(overlay, (int(center_x_img), 0), (int(center_x_img), h), (0, 255, 255), 1)

                # Yanal Sapmayı Çizdirme (Mor çizgi)
                cv2.line(overlay, (int(center_x_img), int(center_y_img)), (int(track_x_at_center), int(center_y_img)), (255, 0, 255), 3)
                cv2.circle(overlay, (int(track_x_at_center), int(center_y_img)), 5, (255, 0, 0), -1)

                cv2.putText(overlay, f"Lat Err: {lateral_error_m:.2f} m", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                cv2.putText(overlay, f"Yaw Err: {np.degrees(yaw_error):.1f} deg", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

                overlay_bgr = cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR)
                cv2.imshow("SegFormer Prediction + Centerline", overlay_bgr)
                cv2.waitKey(1)
                msg_out = self.bridge.cv2_to_imgmsg(overlay_bgr, encoding="bgr8")
                self.overlay_pub.publish(msg_out)

        else:
            # Segmentasyon bulunamazsa Failsafe
            lateral_error = 0.0
            yaw_error = 0.0
            lateral_error_m = 0.0

            # Kontrol çıktısını yine hemen yayınla
            info_msg = Float32MultiArray()
            info_msg.data = [lateral_error_m, yaw_error]
            self.info_pub.publish(info_msg)

            if do_vis:
                overlay = resized.copy()
                cv2.putText(overlay, "RAY BULUNAMADI", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 3)
                overlay_bgr = cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR)
                cv2.imshow("SegFormer Prediction + Centerline", overlay_bgr)
                cv2.waitKey(1)
                msg_out = self.bridge.cv2_to_imgmsg(overlay_bgr, encoding="bgr8")
                self.overlay_pub.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)
    node = SegFormerNode()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
