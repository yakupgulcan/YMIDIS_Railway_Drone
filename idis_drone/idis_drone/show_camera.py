#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from mavros_msgs.msg import MountControl
from cv_bridge import CvBridge
import cv2


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        # Abone olunan topic
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image',
            self.image_cb,
            10  # QoS derinliği
        )
        self.gimbal_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)

        self.bridge = CvBridge()
        #self.set_gimbal_pitch(-90)

    def image_cb(self, msg):
        # ROS Image mesajını OpenCV formatına çevir
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Görüntüyü ekranda göster
        cv2.imshow("Camera Image", cv_image)
        cv2.waitKey(1)

    def set_gimbal_pitch(self, angle_deg):
        msg = MountControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = 2   # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg.pitch = float(angle_deg * 100)  # derece → centidegree
        msg.roll = 0.0
        msg.yaw = 0.0
        msg.altitude = 0.0
        msg.latitude = 0.0
        msg.longitude = 0.0
        self.gimbal_pub.publish(msg)
        self.get_logger().info(f"Gimbal pitch set to {angle_deg} deg")



def main(args=None):
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
