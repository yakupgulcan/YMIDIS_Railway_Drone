#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os


class ImageToVideoNode(Node):

    def __init__(self):
        super().__init__('image_to_video_node')

        self.bridge = CvBridge()

        # Subscriber
        self.subscription = self.create_subscription(
            Image,
            '/camera/image',   
            self.image_callback,
            10
        )

        # Video writer başlangıçta None
        self.video_writer = None
        self.output_path = "output_video.mp4"

        self.get_logger().info("Video recording node started...")

    def image_callback(self, msg):

        # ROS Image → OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # İlk frame gelince VideoWriter başlat
        if self.video_writer is None:
            height, width, _ = frame.shape

            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.video_writer = cv2.VideoWriter(
                self.output_path,
                fourcc,
                30.0,               # FPS (gerekirse değiştir)
                (width, height)
            )

            self.get_logger().info(f"Recording started: {self.output_path}")

        # Frame yaz
        self.video_writer.write(frame)

    def destroy_node(self):
        if self.video_writer is not None:
            self.video_writer.release()
            self.get_logger().info("Video saved successfully.")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImageToVideoNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()