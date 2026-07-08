#!/usr/bin/env python3
"""
ik_execution_monitor.py
-----------------------
A ROS 2 node that monitors IK execution status and target poses sent to MoveIt.

This node:
- Subscribes to /arm_ik_bridge/target_pose (target poses sent to IK solver)
- Subscribes to /arm_ik_bridge/joint_solution (IK solving results)
- Prints detailed information about execution status and poses

Usage:
  ros2 run armurdf2_moveit_config ik_execution_monitor.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from math import degrees, atan2, asin
import math


class IKExecutionMonitor(Node):
    def __init__(self):
        super().__init__('ik_execution_monitor')

        # Subscribers
        self.target_pose_sub = self.create_subscription(
            PoseStamped,
            '/arm_ik_bridge/target_pose',
            self.target_pose_callback,
            10
        )

        self.joint_solution_sub = self.create_subscription(
            JointState,
            '/arm_ik_bridge/joint_solution',
            self.joint_solution_callback,
            10
        )

        self.buffered_position_sub = self.create_subscription(
            Float64MultiArray,
            '/controller_to_ik/buffered_position',
            self.buffered_position_callback,
            10
        )

        # Counters
        self.target_count = 0
        self.solution_count = 0
        self.last_buffered_position = None

        self.get_logger().info('IK Execution Monitor initialized')
        self.get_logger().info('Subscribing to /arm_ik_bridge/target_pose, /arm_ik_bridge/joint_solution, and /controller_to_ik/buffered_position')

    def target_pose_callback(self, msg: PoseStamped):
        """Handle incoming target pose"""
        self.target_count += 1

        pos = msg.pose.position
        ori = msg.pose.orientation

        # Convert quaternion to Euler angles
        roll, pitch, yaw = self.quaternion_to_euler(ori.x, ori.y, ori.z, ori.w)

        print(f"\n{'='*80}")
        print(f"TARGET POSE #{self.target_count} - Sent to IK Solver")
        print(f"{'='*80}")
        print(f"Frame ID: {msg.header.frame_id}")
        print(f"Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")

        if self.last_buffered_position:
            print(f"\nBuffered Position (meters):")
            print(f"  X: {self.last_buffered_position[0]:8.4f}")
            print(f"  Y: {self.last_buffered_position[1]:8.4f}")
            print(f"  Z: {self.last_buffered_position[2]:8.4f}")

        print(f"\nTarget Position (meters):")
        print(f"  X: {pos.x:8.4f}")
        print(f"  Y: {pos.y:8.4f}")
        print(f"  Z: {pos.z:8.4f}")
        print(f"  Distance from origin: {math.sqrt(pos.x**2 + pos.y**2 + pos.z**2):.4f}")
        print(f"\nTarget Orientation (Quaternion):")
        print(f"  X: {ori.x:8.4f}")
        print(f"  Y: {ori.y:8.4f}")
        print(f"  Z: {ori.z:8.4f}")
        print(f"  W: {ori.w:8.4f}")
        print(f"\nTarget Orientation (Euler Angles - degrees):")
        print(f"  Roll  (X-axis): {degrees(roll):8.2f}°")
        print(f"  Pitch (Y-axis): {degrees(pitch):8.2f}°")
        print(f"  Yaw   (Z-axis): {degrees(yaw):8.2f}°")
        print(f"{'='*80}\n")

    def joint_solution_callback(self, msg: JointState):
        """Handle incoming joint solution"""
        self.solution_count += 1

        print(f"\n{'='*80}")
        print(f"IK SOLUTION #{self.solution_count} - Execution Result")
        print(f"{'='*80}")
        print(f"Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")
        print(f"\nJoint Solutions:")
        print(f"{'Joint':^8} {'Position(rad)':^15} {'Position(°)':^12} {'Velocity(rad/s)':^15}")
        print(f"{'-'*50}")

        for i, joint_name in enumerate(msg.name):
            pos_rad = msg.position[i] if i < len(msg.position) else 0.0
            pos_deg = degrees(pos_rad)
            vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
            print(f"{joint_name:^8} {pos_rad:^15.4f} {pos_deg:^12.2f} {vel:^15.4f}")

        print(f"{'='*80}\n")

    def buffered_position_callback(self, msg: Float64MultiArray):
        """Handle incoming buffered position"""
        if len(msg.data) >= 3:
            self.last_buffered_position = msg.data[:3]

    @staticmethod
    def quaternion_to_euler(qx, qy, qz, qw):
        """Convert quaternion to Euler angles (roll, pitch, yaw)"""
        # Roll (X-axis)
        sinr_cosp = 2 * (qw * qx + qy * qz)
        cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
        roll = atan2(sinr_cosp, cosr_cosp)

        # Pitch (Y-axis)
        sinp = 2 * (qw * qy - qz * qx)
        if abs(sinp) >= 1:
            pitch = (math.pi / 2 if sinp >= 0 else -math.pi / 2)
        else:
            pitch = asin(sinp)

        # Yaw (Z-axis)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw


def main(args=None):
    rclpy.init(args=args)

    monitor = IKExecutionMonitor()

    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        monitor.get_logger().info('Shutting down...')
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
