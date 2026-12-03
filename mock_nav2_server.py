#!/usr/bin/env python3

import math
import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import TransformStamped, Point
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


class MockNav2Server(Node):

    def __init__(self):
        super().__init__('mock_nav2_server')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.speed = 0.4

        self.group = ReentrantCallbackGroup()

        self.tf = TransformBroadcaster(self)

        self.marker_pub = self.create_publisher(
            Marker, '/robot_footprint', 10
        )

        self.goal_pub = self.create_publisher(
            Marker, '/mission_waypoints', 10
        )

        self.server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self.execute,
            cancel_callback=self.cancel,
            callback_group=self.group
        )

        self.timer = self.create_timer(
            0.05, self.publish_robot,
            callback_group=self.group
        )

        self.get_logger().info(
            'Mock Nav2 server ready'
        )

    def cancel(self, goal_handle):
        self.get_logger().warn(
            'Navigation cancellation accepted'
        )
        return CancelResponse.ACCEPT

    def publish_robot(self):

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_footprint'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y

        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)

        self.tf.sendTransform(t)

        marker = Marker()
        marker.header.frame_id = 'base_footprint'
        marker.header.stamp = t.header.stamp

        marker.ns = 'vehicle'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.8
        marker.scale.y = 0.6
        marker.scale.z = 0.2

        marker.color.r = 0.1
        marker.color.g = 0.9
        marker.color.b = 0.3
        marker.color.a = 1.0

        self.marker_pub.publish(marker)

    def publish_waypoints(self, poses):

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = (
            self.get_clock().now().to_msg()
        )

        marker.ns = 'waypoints'
        marker.id = 1
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2

        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.a = 1.0

        for pose in poses:
            point = Point()
            point.x = pose.pose.position.x
            point.y = pose.pose.position.y
            point.z = 0.1
            marker.points.append(point)

        self.goal_pub.publish(marker)

    def execute(self, goal_handle):

        poses = goal_handle.request.poses
        result = FollowWaypoints.Result()

        self.publish_waypoints(poses)

        for index, pose in enumerate(poses):

            gx = pose.pose.position.x
            gy = pose.pose.position.y

            self.get_logger().info(
                f'Moving towards waypoint {index + 1}'
            )

            while rclpy.ok():

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()

                    self.get_logger().warn(
                        'Mission aborted: Robot stopped'
                    )

                    return result

                dx = gx - self.x
                dy = gy - self.y
                distance = math.hypot(dx, dy)

                if distance < 0.03:
                    break

                self.yaw = math.atan2(dy, dx)

                step = min(
                    self.speed * 0.05, distance
                )

                self.x += step * math.cos(self.yaw)
                self.y += step * math.sin(self.yaw)

                feedback = FollowWaypoints.Feedback()
                feedback.current_waypoint = index

                goal_handle.publish_feedback(feedback)

                time.sleep(0.05)

            if not rclpy.ok():
                goal_handle.abort()
                return result

            self.get_logger().info(
                f'Waypoint {index + 1} reached'
            )

        goal_handle.succeed()

        self.get_logger().info(
            'All three waypoints reached'
        )

        return result


def main():
    rclpy.init()

    node = MockNav2Server()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()