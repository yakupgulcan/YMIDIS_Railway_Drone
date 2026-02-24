#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge

import cv2
import numpy as np
from dataclasses import dataclass


@dataclass
class RailState:
    left_line: np.ndarray | None = None
    right_line: np.ndarray | None = None
    alpha: float = 0.85


class RailEdgeNode(Node):

    def __init__(self):
        super().__init__('rail_edge_node')

        self.bridge = CvBridge()
        self.state = RailState(alpha=0.85)

        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            10)

        self.center_pub = self.create_publisher(Point, '/rail_center', 10)
        self.debug_pub = self.create_publisher(Image, '/rail_debug', 10)

        self.get_logger().info("Rail Edge Detection Node Started")

    # -------------------------------------------------

    def normalize_line(self, line):
        x1,y1,x2,y2 = map(float, line)
        if y1 <= y2:
            return np.array([x1,y1,x2,y2], dtype=np.float32)
        return np.array([x2,y2,x1,y1], dtype=np.float32)

    def fit_x_at_y(self, line, y):
        x1,y1,x2,y2 = line
        if y2 == y1:
            return float(x1)
        return float(np.interp(y, [y1, y2], [x1, x2]))

    def ema_line(self, prev, new):
        if prev is None:
            return new
        return self.state.alpha * prev + (1 - self.state.alpha) * new

    # -------------------------------------------------

    def detect_two_rails(self, frame):

        h, w = frame.shape[:2]

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)

        edges = cv2.Canny(blur, 60, 180)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        edges = cv2.dilate(edges, kernel, iterations=1)

        lines = cv2.HoughLinesP(
            edges,
            1,
            np.pi/180,
            threshold=120,
            minLineLength=int(0.35 * h),
            maxLineGap=60
        )

        if lines is None:
            return None, None

        candidates = []
        for l in lines[:, 0, :]:
            x1,y1,x2,y2 = l
            dx = x2 - x1
            dy = y2 - y1
            if dy == 0:
                continue

            slope_abs = abs(dx / dy)
            length = np.hypot(dx, dy)

            if slope_abs < 0.35 and length > 0.25 * h:
                candidates.append(self.normalize_line(l))

        if len(candidates) < 2:
            return None, None

        y_mid = h * 0.5
        items = []

        for l in candidates:
            x_mid = self.fit_x_at_y(l, y_mid)
            length = np.hypot(l[2]-l[0], l[3]-l[1])
            items.append((x_mid, length, l))

        items.sort(key=lambda t: t[0])
        x_center = w * 0.5

        left_pool = [it for it in items if it[0] < x_center]
        right_pool = [it for it in items if it[0] >= x_center]

        if not left_pool or not right_pool:
            left_candidate = items[0]
            right_candidate = items[-1]
        else:
            left_candidate = max(left_pool, key=lambda it: it[1])
            right_candidate = max(right_pool, key=lambda it: it[1])

        left_line = left_candidate[2]
        right_line = right_candidate[2]

        if self.fit_x_at_y(left_line, y_mid) > self.fit_x_at_y(right_line, y_mid):
            left_line, right_line = right_line, left_line

        left_line = self.ema_line(self.state.left_line, left_line)
        right_line = self.ema_line(self.state.right_line, right_line)

        return left_line, right_line

    # -------------------------------------------------

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = frame.shape[:2]

        left_line, right_line = self.detect_two_rails(frame)

        if left_line is None:
            return

        self.state.left_line = left_line
        self.state.right_line = right_line

        # center hesapla
        y_mid = h * 0.6
        xl = self.fit_x_at_y(left_line, y_mid)
        xr = self.fit_x_at_y(right_line, y_mid)
        xc = (xl + xr) / 2.0

        point = Point()
        point.x = float(xc / w)
        point.y = float(y_mid / h)
        point.z = 0.0

        self.center_pub.publish(point)

        # debug çizim
        dbg = frame.copy()

        l = left_line.astype(int)
        r = right_line.astype(int)

        cv2.line(dbg, (l[0], l[1]), (l[2], l[3]), (0,255,0), 3)
        cv2.line(dbg, (r[0], r[1]), (r[2], r[3]), (0,255,0), 3)
        cv2.circle(dbg, (int(xc), int(y_mid)), 6, (0,0,255), -1)

        debug_msg = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
        self.debug_pub.publish(debug_msg)
        cv2.imshow("Rail Edge Detection", dbg)
        cv2.waitKey(1)

    # -------------------------------------------------


def main(args=None):
    rclpy.init(args=args)
    node = RailEdgeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()