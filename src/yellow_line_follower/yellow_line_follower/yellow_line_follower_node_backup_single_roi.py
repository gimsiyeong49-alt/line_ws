#!/usr/bin/env python3

import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge


class YellowLineFollower(Node):
    def __init__(self):
        super().__init__('yellow_line_follower_node')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        self.declare_parameter('h_min', 15)
        self.declare_parameter('s_min', 60)
        self.declare_parameter('v_min', 60)
        self.declare_parameter('h_max', 45)
        self.declare_parameter('s_max', 255)
        self.declare_parameter('v_max', 255)

        self.declare_parameter('roi_y_start_ratio', 0.55)
        self.declare_parameter('roi_y_end_ratio', 0.95)

        self.declare_parameter('base_speed', 0.035)
        self.declare_parameter('min_speed', 0.020)
        self.declare_parameter('kp', 0.0025)
        self.declare_parameter('kd', 0.0005)
        self.declare_parameter('max_angular', 0.65)

        self.declare_parameter('min_area', 100)
        self.declare_parameter('lost_timeout', 0.7)
        self.declare_parameter('search_speed', 0.010)
        self.declare_parameter('search_angular', 0.30)

        self.declare_parameter('publish_debug', True)

        image_topic = self.get_parameter('image_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        self.bridge = CvBridge()
        self.last_error = 0.0
        self.last_time = time.time()
        self.last_seen_time = time.time()

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.debug_pub = self.create_publisher(Image, '/line_follower/debug_image', 10)
        self.mask_pub = self.create_publisher(Image, '/line_follower/yellow_mask', 10)

        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10
        )

        self.get_logger().info('yellow_line_follower_node started')
        self.get_logger().info(f'image_topic: {image_topic}')
        self.get_logger().info(f'cmd_vel_topic: {cmd_vel_topic}')

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            self.publish_stop()
            return

        h, w = frame.shape[:2]

        y1 = int(h * float(self.get_parameter('roi_y_start_ratio').value))
        y2 = int(h * float(self.get_parameter('roi_y_end_ratio').value))
        roi = frame[y1:y2, :]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        lower = np.array([
            int(self.get_parameter('h_min').value),
            int(self.get_parameter('s_min').value),
            int(self.get_parameter('v_min').value)
        ], dtype=np.uint8)

        upper = np.array([
            int(self.get_parameter('h_max').value),
            int(self.get_parameter('s_max').value),
            int(self.get_parameter('v_max').value)
        ], dtype=np.uint8)

        mask = cv2.inRange(hsv, lower, upper)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        found = False
        cx = None
        cy = None
        area = 0.0

        min_area = float(self.get_parameter('min_area').value)

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)

            if area >= min_area:
                M = cv2.moments(largest)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    found = True

        now = time.time()
        dt = max(now - self.last_time, 1e-3)
        self.last_time = now

        twist = Twist()

        if found:
            self.last_seen_time = now

            image_center_x = w / 2.0
            error = float(cx - image_center_x)
            derivative = (error - self.last_error) / dt
            self.last_error = error

            kp = float(self.get_parameter('kp').value)
            kd = float(self.get_parameter('kd').value)
            max_angular = float(self.get_parameter('max_angular').value)

            angular = -(kp * error + kd * derivative)
            angular = self.clamp(angular, -max_angular, max_angular)

            base_speed = float(self.get_parameter('base_speed').value)
            min_speed = float(self.get_parameter('min_speed').value)

            error_norm = min(abs(error) / image_center_x, 1.0)
            linear = base_speed * (1.0 - 0.55 * error_norm)
            linear = max(linear, min_speed)

            twist.linear.x = linear
            twist.angular.z = angular
            self.cmd_pub.publish(twist)

            self.get_logger().info(
                f'FOUND area={area:.0f}, cx={cx}, error={error:.1f}, '
                f'v={linear:.3f}, w={angular:.3f}'
            )

        else:
            lost_time = now - self.last_seen_time
            lost_timeout = float(self.get_parameter('lost_timeout').value)

            if lost_time < lost_timeout:
                search_speed = float(self.get_parameter('search_speed').value)
                search_angular = float(self.get_parameter('search_angular').value)

                twist.linear.x = search_speed

                if self.last_error >= 0:
                    twist.angular.z = -search_angular
                else:
                    twist.angular.z = search_angular

                self.cmd_pub.publish(twist)
                self.get_logger().warn(f'TEMP LOST {lost_time:.2f}s')
            else:
                self.publish_stop()
                self.get_logger().error('LINE LOST: STOP')

        if bool(self.get_parameter('publish_debug').value):
            debug = frame.copy()
            cv2.rectangle(debug, (0, y1), (w - 1, y2), (255, 0, 0), 2)
            cv2.line(debug, (w // 2, y1), (w // 2, y2), (255, 255, 255), 1)

            if found:
                cv2.circle(debug, (cx, y1 + cy), 7, (0, 0, 255), -1)
                cv2.putText(
                    debug,
                    f'err={int(self.last_error)} area={int(area)}',
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )
            else:
                cv2.putText(
                    debug,
                    'LINE LOST',
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2
                )

            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, encoding='bgr8'))
                mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
                self.mask_pub.publish(self.bridge.cv2_to_imgmsg(mask_bgr, encoding='bgr8'))
            except Exception as e:
                self.get_logger().warn(f'debug publish error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = YellowLineFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
