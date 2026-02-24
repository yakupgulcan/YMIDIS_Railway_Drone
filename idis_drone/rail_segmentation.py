#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge

import cv2
import numpy as np
import tensorflow as tf


class RailSegmentationNode(Node):

    def __init__(self):
        super().__init__('rail_tf_segmentation_node')

        self.bridge = CvBridge()

        # 🔥 H5 model yükleme
        self.model = tf.keras.models.load_model(
            "/home/yakup/ai_models/best_rail_autoencoder_tf_1308.h5",
            compile=False
        )

        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            10)

        self.publisher = self.create_publisher(
            Point,
            '/rail_center',
            10)

        self.get_logger().info("TF Rail Segmentation Node Started")

    def preprocess(self, frame):
        """
        Modelin eğitim input boyutuna göre resize etmen gerek.
        Örn: 256x256
        """
        input_size = (256, 256)  # ⚠️ Bunu eğitim boyutuna göre değiştir
        resized = cv2.resize(frame, input_size)
        normalized = resized / 255.0
        return normalized, resized.shape

    def postprocess_mask(self, pred, original_shape):
        """
        Model çıktısını binary maskeye çevir.
        """
        mask = pred.squeeze()

        # Eğer sigmoid çıktıysa
        mask = (mask > 0.5).astype(np.uint8)

        # Orijinal boyuta geri büyüt
        mask = cv2.resize(
            mask,
            (original_shape[1], original_shape[0]),
            interpolation=cv2.INTER_NEAREST
        )

        return mask

    def compute_center(self, mask):
        h, w = mask.shape
        ys, xs = np.where(mask > 0)

        if len(xs) == 0:
            return None

        x_mean = np.mean(xs)
        y_mean = np.mean(ys)

        return x_mean / w, y_mean / h

    def draw_plus(self, image, x, y, color=(0, 0, 255), size=15):
        cv2.line(image, (x - size, y), (x + size, y), color, 2)
        cv2.line(image, (x, y - size), (x, y + size), color, 2)

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        input_img, resized_shape = self.preprocess(rgb)

        input_tensor = np.expand_dims(input_img, axis=0)

        # 🔥 Inference
        pred = self.model.predict(input_tensor, verbose=0)

        mask = self.postprocess_mask(pred, frame.shape)

        center = self.compute_center(mask)

        if center is None:
            self.get_logger().warn("Rail not detected")
            return

        x_norm, y_norm = center

        # Publish
        point = Point()
        point.x = float(x_norm)
        point.y = float(y_norm)
        point.z = 0.0
        self.publisher.publish(point)

        # Visualization
        h, w = mask.shape
        cx = int(x_norm * w)
        cy = int(y_norm * h)

        overlay = frame.copy()
        overlay[mask > 0] = [0, 255, 0]

        # Ray merkezi (kırmızı +)
        self.draw_plus(overlay, cx, cy, (0, 0, 255))

        # Kamera merkezi (mavi +)
        self.draw_plus(overlay, w // 2, h // 2, (255, 0, 0))

        cv2.imshow("TF Rail Segmentation", overlay)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = RailSegmentationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
