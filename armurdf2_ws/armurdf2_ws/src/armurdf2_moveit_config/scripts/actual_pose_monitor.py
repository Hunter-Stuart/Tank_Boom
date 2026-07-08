#!/usr/bin/env python3
"""
actual_pose_monitor.py
----------------------
A ROS 2 node that subscribes to the actual end-effector pose topic and prints it.

This node:
- Subscribes to the actual end-effector pose topic
- Prints position and orientation information
- Displays pose updates in real-time

Usage:
  # Subscribe to default topic
  ros2 run armurdf2_moveit_config actual_pose_monitor.py

  # Subscribe to custom topic
  ros2 run armurdf2_moveit_config actual_pose_monitor.py \
    --topic /custom/actual_pose
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import argparse
from math import degrees, atan2, asin


class ActualPoseMonitor(Node):
    def __init__(self, topic_name='/arm_ik_bridge/actual_pose'):
        super().__init__('actual_pose_monitor')

        self.subscription = self.create_subscription(
            PoseStamped,
            topic_name,
            self.pose_callback,
            10
        )

        self.get_logger().info(f'Subscribing to topic: {topic_name}')
        self.pose_count = 0

    def pose_callback(self, msg: PoseStamped):
        """Callback function for pose messages."""
        self.pose_count += 1

        # Extract position
        pos = msg.pose.position
        x, y, z = pos.x, pos.y, pos.z

        # Extract orientation (quaternion)
        ori = msg.pose.orientation
        qx, qy, qz, qw = ori.x, ori.y, ori.z, ori.w

        # Convert quaternion to Euler angles (roll, pitch, yaw)
        roll, pitch, yaw = self.quaternion_to_euler(qx, qy, qz, qw)

        # Print pose information
        print(f"\n{'='*70}")
        print(f"Pose Update #{self.pose_count}")
        print(f"{'='*70}")
        print(f"Frame ID: {msg.header.frame_id}")
        print(f"Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")
        print(f"\nPosition (meters):")
        print(f"  X: {x:8.4f}")
        print(f"  Y: {y:8.4f}")
        print(f"  Z: {z:8.4f}")
        print(f"  Distance from origin: {(x**2 + y**2 + z**2)**0.5:.4f}")
        print(f"\nOrientation (Quaternion):")
        print(f"  X: {qx:8.4f}")
        print(f"  Y: {qy:8.4f}")
        print(f"  Z: {qz:8.4f}")
        print(f"  W: {qw:8.4f}")
        print(f"\nOrientation (Euler Angles - degrees):")
        print(f"  Roll  (X-axis): {degrees(roll):8.2f}°")
        print(f"  Pitch (Y-axis): {degrees(pitch):8.2f}°")
        print(f"  Yaw   (Z-axis): {degrees(yaw):8.2f}°")
        print(f"{'='*70}")

    @staticmethod
    def quaternion_to_euler(qx, qy, qz, qw):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw).

        Args:
            qx, qy, qz, qw: Quaternion components

        Returns:
            roll, pitch, yaw: Euler angles in radians
        """
        # Roll (rotation around X-axis)
        sinr_cosp = 2 * (qw * qx + qy * qz)
        cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
        roll = atan2(sinr_cosp, cosr_cosp)

        # Pitch (rotation around Y-axis)
        sinp = 2 * (qw * qy - qz * qx)
        if abs(sinp) >= 1:
            pitch = (1.5707963267948966 if sinp >= 0 else -1.5707963267948966)
        else:
            pitch = asin(sinp)

        # Yaw (rotation around Z-axis)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw


def main():
    rclpy.init()

    parser = argparse.ArgumentParser(
        description='Monitor actual end-effector pose',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Subscribe to default topic
  ros2 run armurdf2_moveit_config actual_pose_monitor.py

  # Subscribe to custom topic
  ros2 run armurdf2_moveit_config actual_pose_monitor.py \\
    --topic /custom/actual_pose
        """
    )

    parser.add_argument('--topic', type=str, default='/arm_ik_bridge/actual_pose',
                       help='Topic name to subscribe to')

    args = parser.parse_args()

    monitor = ActualPoseMonitor(topic_name=args.topic)

    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        monitor.get_logger().info('Shutting down...')
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
