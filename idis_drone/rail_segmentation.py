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
import time


class RailSegmentationNode(Node):

    def __init__(self):
        super().__init__('rail_tf_segmentation_node')

        self.get_logger().info("Node initializing...")

        self.bridge = CvBridge()

        # MODEL LOAD
        try:
            self.get_logger().info("Loading model...")
            self.model = tf.keras.models.load_model(
                "/home/yakup/ai_models/best_rail_autoencoder_tf_1308.h5",
                compile=False
            )
            self.get_logger().info("Model loaded successfully!")
            self.get_logger().info(f"Model input shape: {self.model.input_shape}")
            self.get_logger().info(f"Model output shape: {self.model.output_shape}")

        except Exception as e:
            self.get_logger().error(f"Model load FAILED: {str(e)}")
            raise e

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
        input_size = (256, 256)
        resized = cv2.resize(frame, input_size)
        normalized = resized / 255.0
        return normalized

    def postprocess_mask(self, pred, original_shape):

        mask = pred.squeeze()

        self.get_logger().info(f"Raw prediction min: {mask.min()}, max: {mask.max()}")

        mask = (mask > 0.5).astype(np.uint8)

        mask = cv2.resize(
            mask,
            (original_shape[1], original_shape[0]),
            interpolation=cv2.INTER_NEAREST
        )

        return mask

    def compute_center(self, mask):
        h, w = mask.shape
        ys, xs = np.where(mask > 0)

        self.get_logger().info(f"Mask positive pixel count: {len(xs)}")

        if len(xs) == 0:
            return None

        x_mean = np.mean(xs)
        y_mean = np.mean(ys)

        return x_mean / w, y_mean / h

    def draw_plus(self, image, x, y, color=(0, 0, 255), size=15):
        cv2.line(image, (x - size, y), (x + size, y), color, 2)
        cv2.line(image, (x, y - size), (x, y + size), color, 2)

    def image_callback(self, msg):

        self.get_logger().info("Image received")

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CV bridge error: {str(e)}")
            return

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        input_img = self.preprocess(rgb)
        input_tensor = np.expand_dims(input_img, axis=0)

        # INFERENCE TIME MEASURE
        start = time.time()
        pred = self.model.predict(input_tensor, verbose=0)
        end = time.time()

        self.get_logger().info(f"Inference time: {(end - start)*1000:.2f} ms")

        mask = self.postprocess_mask(pred, frame.shape)

        center = self.compute_center(mask)

        if center is None:
            self.get_logger().warn("Rail not detected")
            return

        x_norm, y_norm = center

        point = Point()
        point.x = float(x_norm)
        point.y = float(y_norm)
        point.z = 0.0
        self.publisher.publish(point)

        h, w = mask.shape
        cx = int(x_norm * w)
        cy = int(y_norm * h)

        overlay = frame.copy()
        overlay[mask > 0] = [0, 255, 0]

        self.draw_plus(overlay, cx, cy, (0, 0, 255))
        self.draw_plus(overlay, w // 2, h // 2, (255, 0, 0))

        try:
            cv2.imshow("TF Rail Segmentation", overlay)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"OpenCV display error: {str(e)}")


def main(args=None):
    rclpy.init(args=args)
    node = RailSegmentationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()