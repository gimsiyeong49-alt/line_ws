#!/usr/bin/env python3

import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist


class SignVizNode(Node):
    def __init__(self):
        super().__init__('sign_viz_node')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('traffic_topic', '/traffic_light')
        self.declare_parameter('slow_topic', '/slow_sign')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('viz_topic', '/sign_viz/image')

        self.image_topic = self.get_parameter('image_topic').value
        self.traffic_topic = self.get_parameter('traffic_topic').value
        self.slow_topic = self.get_parameter('slow_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.viz_topic = self.get_parameter('viz_topic').value

        self.bridge = CvBridge()

        self.traffic = False
        self.slow = False
        self.v = 0.0
        self.w = 0.0

        self.last_traffic_time = 0.0
        self.last_slow_time = 0.0
        self.last_cmd_time = 0.0

        self.create_subscription(Image, self.image_topic, self.image_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, self.traffic_topic, self.traffic_cb, 10)
        self.create_subscription(Bool, self.slow_topic, self.slow_cb, 10)
        self.create_subscription(Twist, self.cmd_topic, self.cmd_cb, 10)

        self.pub = self.create_publisher(Image, self.viz_topic, 10)

        self.get_logger().info('compact tb3_sign_viz started')

    def traffic_cb(self, msg):
        self.traffic = bool(msg.data)
        self.last_traffic_time = time.time()

    def slow_cb(self, msg):
        self.slow = bool(msg.data)
        self.last_slow_time = time.time()

    def cmd_cb(self, msg):
        self.v = float(msg.linear.x)
        self.w = float(msg.angular.z)
        self.last_cmd_time = time.time()

    def draw_text(self, img, text, x, y, color):
        cv2.putText(
            img,
            text,
            (x, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            color,
            1,
            cv2.LINE_AA
        )

    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge error: {e}')
            return

        now = time.time()

        traffic_on = self.traffic and ((now - self.last_traffic_time) < 1.0)
        slow_on = self.slow and ((now - self.last_slow_time) < 1.0)
        cmd_recent = (now - self.last_cmd_time) < 1.0

        stop_active = False
        slow_motion = False

        if cmd_recent:
            stop_active = abs(self.v) < 0.015
            slow_motion = 0.015 <= abs(self.v) <= 0.130

        mode_slow = slow_on or slow_motion

        h, w = frame.shape[:2]

        # 작은 반투명 HUD 영역
        overlay = frame.copy()
        cv2.rectangle(overlay, (4, 4), (178, 78), (20, 20, 20), -1)
        frame = cv2.addWeighted(overlay, 0.55, frame, 0.45, 0)

        # 상태 색상
        red = (0, 0, 255)
        orange = (0, 165, 255)
        green = (0, 220, 0)
        white = (255, 255, 255)
        gray = (180, 180, 180)

        traffic_color = red if traffic_on else gray
        stop_color = red if stop_active else green
        slow_color = orange if slow_on else gray
        mode_color = orange if mode_slow else green

        self.draw_text(frame, f'TL: {"RED" if traffic_on else "OFF"}', 10, 20, traffic_color)
        self.draw_text(frame, f'STOP: {"ON" if stop_active else "RUN"}', 90, 20, stop_color)

        self.draw_text(frame, f'SIGN: {"SLOW" if slow_on else "OFF"}', 10, 40, slow_color)
        self.draw_text(frame, f'MODE: {"SLOW" if mode_slow else "NORM"}', 90, 40, mode_color)

        self.draw_text(frame, f'v={self.v:.2f} w={self.w:.2f}', 10, 62, white if cmd_recent else gray)

        # 작은 상태 점
        cv2.circle(frame, (165, 16), 5, traffic_color, -1)
        cv2.circle(frame, (165, 36), 5, slow_color, -1)
        cv2.circle(frame, (165, 56), 5, mode_color, -1)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SignVizNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
