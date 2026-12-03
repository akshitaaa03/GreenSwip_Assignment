#!/usr/bin/env python3

import cv2
import numpy as np
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VisionControlNode(Node):

    def __init__(self):
        super().__init__('vision_control_node')

        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)

        self.max_linear = self.get_parameter(
            'max_linear_vel').value

        self.max_angular = self.get_parameter(
            'max_angular_vel').value

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10)

        self.override_sub = self.create_subscription(
            Bool, '/manual_override',
            self.override_callback, 10)

        self.manual_override = False
        self.last_frame_time = time.monotonic()
        self.previous_angular = 0.0

        self.deadband = 0.05
        self.kp = 1.0
        self.alpha = 0.25
        self.watchdog_timeout = 0.5
        self.watchdog_triggered = False
        self.stream_ended = False

        video_path = self.get_parameter('video_path').value
        self.cap = cv2.VideoCapture(video_path)

        if not self.cap.isOpened():
            self.get_logger().error('Cannot open video')

        self.timer = self.create_timer(
            1.0 / 30.0, self.process_frame)

        self.watchdog_timer = self.create_timer(
            0.02, self.watchdog_callback)

        self.get_logger().info('Vision controller started')

    def stop_robot(self):
        self.cmd_pub.publish(Twist())
        self.previous_angular = 0.0

    def override_callback(self, msg):
        self.manual_override = msg.data

        if self.manual_override:
            self.stop_robot()
            self.get_logger().warn(
                'Manual override ACTIVE: Robot stopped')
        else:
            self.get_logger().info(
                'Manual override released')

    def watchdog_callback(self):

        elapsed = time.monotonic() - self.last_frame_time

        if elapsed >= self.watchdog_timeout:
            self.stop_robot()

            if not self.watchdog_triggered:
                self.get_logger().warn(
                    'Watchdog: No frames for 0.5 seconds')
                self.watchdog_triggered = True

    def process_frame(self):

        if self.stream_ended:
            cv2.waitKey(1)
            return

        ret, frame = self.cap.read()

        if not ret:
            self.stream_ended = True
            self.stop_robot()
            cv2.destroyAllWindows()
            self.get_logger().warn('Video stream ended: Robot stopped')
            return
        
        self.last_frame_time = time.monotonic()
        self.watchdog_triggered = False

        h, w = frame.shape[:2]

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(
            hsv,
            np.array([35, 60, 60]),
            np.array([85, 255, 255])
        )

        moments = cv2.moments(mask, binaryImage=True)

        cmd = Twist()

        cv2.line(
            frame, (w // 2, 0), (w // 2, h),
            (255, 0, 0), 2
        )

        if moments['m00'] > 500:

            cx = int(moments['m10'] / moments['m00'])
            cy = int(moments['m01'] / moments['m00'])

            error = (cx - w / 2) / (w / 2)

            # Center deadband and steering damping
            if abs(error) < self.deadband:
                angular = 0.0
            else:
                target = -self.kp * error

                angular = (
                    self.alpha * target
                    + (1 - self.alpha)
                    * self.previous_angular
                )

            angular = float(np.clip(
                angular,
                -self.max_angular,
                self.max_angular
            ))

            # Reduce speed during sharp turns
            turn_ratio = abs(angular) / self.max_angular

            linear = self.max_linear * (
                1.0 - 0.8 * turn_ratio
            )

            # Respect minimum turning radius of 1.2 m
            angular = float(np.clip(
                angular, -linear / 1.2, linear / 1.2
            ))

            self.previous_angular = angular

            cmd.linear.x = linear
            cmd.angular.z = angular

            cv2.circle(
                frame, (cx, cy), 8, (0, 0, 255), -1
            )

        else:
            self.previous_angular = 0.0

        # Manual override has highest priority
        if self.manual_override:
            cmd = Twist()
            self.previous_angular = 0.0

        self.cmd_pub.publish(cmd)

        cv2.putText(
            frame,
            f'Linear: {cmd.linear.x:.2f} m/s',
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.putText(
            frame,
            f'Angular: {cmd.angular.z:.2f} rad/s',
            (20, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        if self.manual_override:
            cv2.putText(
                frame, 'MANUAL OVERRIDE',
                (20, 90),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255), 2
            )

        mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        combined = np.hstack((frame, mask_bgr))
        combined = cv2.resize(combined, (1000, 400))
        cv2.imshow('GreenSwip Vision Control', combined)
        cv2.waitKey(1)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VisionControlNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.stop_robot()

        node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()