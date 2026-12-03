#!/usr/bin/env python3

import rclpy
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import (
    BasicNavigator, TaskResult
)


def main():
    rclpy.init()

    navigator = BasicNavigator()
    paused = False

    def pause_callback(msg):
        nonlocal paused

        if msg.data:
            paused = True
            navigator.get_logger().warn(
                'Pause received: Aborting navigation mission'
            )

    subscription = navigator.create_subscription(
        Bool, '/pause_nav', pause_callback, 10
    )

    waypoints = []

    for x, y in [(2.0, 0.0), (4.0, 0.0), (6.0, 0.0)]:

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = (
            navigator.get_clock().now().to_msg()
        )

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0

        waypoints.append(pose)

    navigator.get_logger().info(
        'Starting three-waypoint mission'
    )

    try:
        navigator.followWaypoints(waypoints)

        while not navigator.isTaskComplete():

            if paused:
                navigator.cancelTask()
                navigator.get_logger().warn(
                    'Cancellation requested'
                )
                break

        while not navigator.isTaskComplete():
            pass

        result = navigator.getResult()

        if result == TaskResult.SUCCEEDED:
            navigator.get_logger().info(
                'Mission completed successfully'
            )

        elif result == TaskResult.CANCELED:
            navigator.get_logger().warn(
                'Mission cancelled successfully'
            )

        else:
            navigator.get_logger().error(
                'Navigation failed'
            )

    finally:
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()