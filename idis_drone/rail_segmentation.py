import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import numpy as np
from ultralytics import YOLO


class RailSegmentationNode(Node):

    def __init__(self):
        super().__init__('rail_segmentation_node')

        self.bridge = CvBridge()

        # YOLOv8 segmentation model
        self.model = YOLO("best.pt")   # kendi modelini koy

        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            10)

        self.publisher = self.create_publisher(
            Point,
            '/rail_center',
            10)

        self.get_logger().info("YOLOv8 Rail Segmentation Node Started")

    def extract_mask(self, frame):
        """
        YOLOv8-seg inference
        """
        results = self.model(frame, verbose=False)

        if len(results[0].masks) == 0:
            return None

        # Eğer birden fazla mask varsa en büyük alanı seç
        masks = results[0].masks.data.cpu().numpy()

        max_area = 0
        best_mask = None

        for mask in masks:
            area = np.sum(mask)
            if area > max_area:
                max_area = area
                best_mask = mask

        if best_mask is None:
            return None

        # Resize to original frame
        mask = cv2.resize(best_mask.astype(np.uint8),
                          (frame.shape[1], frame.shape[0]))

        return mask

    def compute_center(self, mask):
        h, w = mask.shape

        ys, xs = np.where(mask > 0)

        if len(xs) == 0:
            return None

        x_mean = np.mean(xs)
        y_mean = np.mean(ys)

        x_norm = x_mean / w
        y_norm = y_mean / h

        return x_norm, y_norm

    def draw_plus(self, image, x, y, color=(0, 0, 255), size=15, thickness=2):
        cv2.line(image, (x - size, y), (x + size, y), color, thickness)
        cv2.line(image, (x, y - size), (x, y + size), color, thickness)

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        mask = self.extract_mask(frame)

        if mask is None:
            self.get_logger().warn("Rail not detected")
            return

        center = self.compute_center(mask)

        if center is None:
            self.get_logger().warn("Mask empty")
            return

        x_norm, y_norm = center

        # Publish
        point_msg = Point()
        point_msg.x = float(x_norm)
        point_msg.y = float(y_norm)
        point_msg.z = 0.0
        self.publisher.publish(point_msg)

        # Visualization
        h, w = mask.shape
        cx = int(x_norm * w)
        cy = int(y_norm * h)

        overlay = frame.copy()

        # Mask overlay (yeşil)
        overlay[mask > 0] = [0, 255, 0]

        # Ray merkezi → KIRMIZI +
        self.draw_plus(overlay, cx, cy, color=(0, 0, 255))

        # Kamera merkezi → MAVİ +
        self.draw_plus(overlay, w // 2, h // 2, color=(255, 0, 0))

        cv2.imshow("YOLOv8 Rail Segmentation", overlay)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = RailSegmentationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()