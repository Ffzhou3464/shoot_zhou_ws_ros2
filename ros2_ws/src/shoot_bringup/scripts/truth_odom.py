#!/usr/bin/env python3
"""Publish local, body-frame odometry from Gazebo's world pose stream."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TruthOdometry(Node):
    def __init__(self):
        super().__init__("truth_odometry")
        self.origin = None
        self.previous = None
        self.publisher = self.create_publisher(Odometry, "/wheel_odom", 10)
        self.create_subscription(
            Odometry, "/sim/ground_truth_odom", self.ground_truth_callback, 10
        )

    def ground_truth_callback(self, source):
        pose = source.pose.pose
        timestamp_ns = source.header.stamp.sec * 1_000_000_000 + source.header.stamp.nanosec
        current = (
            pose.position.x,
            pose.position.y,
            yaw_from_quaternion(pose.orientation),
            timestamp_ns,
        )

        if self.origin is None:
            self.origin = current
            self.previous = current
            self.get_logger().info(
                "Local odom origin captured at Gazebo spawn pose ({:.3f}, {:.3f}, {:.1f}deg)".format(
                    current[0], current[1], math.degrees(current[2])
                )
            )
            self.publish_odometry(source, 0.0, 0.0, 0.0)
            return

        previous = self.previous
        dt = (timestamp_ns - previous[3]) / 1_000_000_000.0
        if dt <= 0.0:
            return

        origin_yaw = self.origin[2]
        origin_cos = math.cos(origin_yaw)
        origin_sin = math.sin(origin_yaw)
        map_dx = current[0] - self.origin[0]
        map_dy = current[1] - self.origin[1]
        odom_x = origin_cos * map_dx + origin_sin * map_dy
        odom_y = -origin_sin * map_dx + origin_cos * map_dy
        odom_yaw = wrap_angle(current[2] - origin_yaw)

        previous_dx = current[0] - previous[0]
        previous_dy = current[1] - previous[1]
        current_cos = math.cos(current[2])
        current_sin = math.sin(current[2])
        velocity_x = (current_cos * previous_dx + current_sin * previous_dy) / dt
        velocity_y = (current_cos * previous_dy - current_sin * previous_dx) / dt
        angular_z = wrap_angle(current[2] - previous[2]) / dt

        self.publish_odometry(source, odom_x, odom_y, odom_yaw, velocity_x, velocity_y, angular_z)
        self.previous = current

    def publish_odometry(self, source, x, y, yaw, velocity_x=0.0, velocity_y=0.0, angular_z=0.0):
        output = Odometry()
        output.header = source.header
        output.header.frame_id = "odom"
        output.child_frame_id = "base_footprint"
        output.pose.pose.position.x = x
        output.pose.pose.position.y = y
        output.pose.pose.orientation.z = math.sin(yaw * 0.5)
        output.pose.pose.orientation.w = math.cos(yaw * 0.5)
        output.twist.twist.linear.x = velocity_x
        output.twist.twist.linear.y = velocity_y
        output.twist.twist.angular.z = angular_z

        for index in (0, 7, 14, 21, 28, 35):
            output.pose.covariance[index] = 1_000_000.0
            output.twist.covariance[index] = 1_000_000.0
        for index in (0, 7, 35):
            output.pose.covariance[index] = 0.0001
        for index in (0, 7, 35):
            output.twist.covariance[index] = 0.01
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = TruthOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
