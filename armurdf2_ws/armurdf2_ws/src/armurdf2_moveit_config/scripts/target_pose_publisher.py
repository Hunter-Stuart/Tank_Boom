#!/usr/bin/env python3
"""
target_pose_publisher.py
------------------------
A ROS 2 node that publishes target end-effector poses to arm_ik_bridge.

This node allows you to:
- Publish target poses via command-line arguments
- Publish predefined poses (home, ready, etc.)
- Interactively input poses in a loop
- Send poses from a file

Usage:
  # Publish a single pose
  ros2 run armurdf2_moveit_config target_pose_publisher.py \
    --x 0.3 --y 0.2 --z 0.4 --qx 0.0 --qy 0.0 --qz 0.0 --qw 1.0

  # Publish a predefined pose
  ros2 run armurdf2_moveit_config target_pose_publisher.py --pose home

  # Interactive mode
  ros2 run armurdf2_moveit_config target_pose_publisher.py --interactive
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import argparse
import sys
from math import pi


class TargetPosePublisher(Node):
    def __init__(self, topic_name='/arm_ik_bridge/target_pose'):
        super().__init__('target_pose_publisher')

        self.publisher = self.create_publisher(
            PoseStamped,
            topic_name,
            10
        )

        self.get_logger().info(f'Publishing to topic: {topic_name}')

        # Predefined poses
        self.predefined_poses = {
            'home': {
                'position': [0.0, 0.0, 0.0],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            },
            'ready': {
                'position': [0.3, 0.0, 0.4],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            },
            'left': {
                'position': [0.2, 0.3, 0.4],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            },
            'right': {
                'position': [0.2, -0.3, 0.4],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            },
            'up': {
                'position': [0.2, 0.0, 0.5],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            },
            'down': {
                'position': [0.2, 0.0, 0.2],
                'orientation': [0.0, 0.0, 0.0, 1.0]
            }
        }

    def publish_pose(self, x, y, z, qx, qy, qz, qw, frame_id='base_link'):
        """Publish a target pose."""
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = frame_id
        pose_msg.header.stamp = self.get_clock().now().to_msg()

        pose_msg.pose.position.x = float(x)
        pose_msg.pose.position.y = float(y)
        pose_msg.pose.position.z = float(z)

        pose_msg.pose.orientation.x = float(qx)
        pose_msg.pose.orientation.y = float(qy)
        pose_msg.pose.orientation.z = float(qz)
        pose_msg.pose.orientation.w = float(qw)

        self.publisher.publish(pose_msg)

        self.get_logger().info(
            f'Published pose:\n'
            f'  Position: ({x:.3f}, {y:.3f}, {z:.3f})\n'
            f'  Orientation: ({qx:.3f}, {qy:.3f}, {qz:.3f}, {qw:.3f})'
        )

    def publish_predefined_pose(self, pose_name):
        """Publish a predefined pose by name."""
        if pose_name not in self.predefined_poses:
            self.get_logger().error(
                f'Unknown pose: {pose_name}\n'
                f'Available poses: {list(self.predefined_poses.keys())}'
            )
            return False

        pose = self.predefined_poses[pose_name]
        pos = pose['position']
        ori = pose['orientation']

        self.get_logger().info(f'Publishing predefined pose: {pose_name}')
        self.publish_pose(pos[0], pos[1], pos[2], ori[0], ori[1], ori[2], ori[3])
        return True

    def interactive_mode(self):
        """Interactive mode for publishing poses."""
        self.get_logger().info('Entering interactive mode. Type "help" for commands.')

        while rclpy.ok():
            try:
                user_input = input('\n> ').strip()

                if not user_input:
                    continue

                if user_input.lower() == 'help':
                    self.print_help()
                    continue

                if user_input.lower() == 'list':
                    self.print_predefined_poses()
                    continue

                if user_input.lower() == 'quit' or user_input.lower() == 'exit':
                    self.get_logger().info('Exiting interactive mode.')
                    break

                # Try to parse as predefined pose
                if user_input.lower() in self.predefined_poses:
                    self.publish_predefined_pose(user_input.lower())
                    continue

                # Try to parse as coordinates: x y z [qx qy qz qw]
                parts = user_input.split()
                if len(parts) >= 3:
                    try:
                        x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                        qx = float(parts[3]) if len(parts) > 3 else 0.0
                        qy = float(parts[4]) if len(parts) > 4 else 0.0
                        qz = float(parts[5]) if len(parts) > 5 else 0.0
                        qw = float(parts[6]) if len(parts) > 6 else 1.0

                        self.publish_pose(x, y, z, qx, qy, qz, qw)
                    except ValueError:
                        self.get_logger().error('Invalid input format. Type "help" for usage.')
                else:
                    self.get_logger().error('Invalid input. Type "help" for usage.')

            except KeyboardInterrupt:
                self.get_logger().info('\nExiting interactive mode.')
                break
            except Exception as e:
                self.get_logger().error(f'Error: {e}')

    def print_help(self):
        """Print help message."""
        help_text = """
Commands:
  help              - Show this help message
  list              - List all predefined poses
  quit/exit         - Exit interactive mode
  <pose_name>       - Publish a predefined pose (e.g., "home", "ready")
  x y z [qx qy qz qw] - Publish a custom pose
                      (position in meters, orientation as quaternion)
                      Default orientation: (0, 0, 0, 1)

Examples:
  0.3 0.2 0.4       - Position (0.3, 0.2, 0.4), default orientation
  0.3 0.2 0.4 0 0 0.707 0.707 - Position with custom orientation
  home              - Publish predefined "home" pose
"""
        print(help_text)

    def print_predefined_poses(self):
        """Print all predefined poses."""
        print('\nPredefined poses:')
        for name, pose in self.predefined_poses.items():
            pos = pose['position']
            ori = pose['orientation']
            print(f'  {name:10} - Position: ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}), '
                  f'Orientation: ({ori[0]:.2f}, {ori[1]:.2f}, {ori[2]:.2f}, {ori[3]:.2f})')


def main():
    rclpy.init()

    parser = argparse.ArgumentParser(
        description='Publish target poses to arm_ik_bridge',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Publish a single pose
  ros2 run armurdf2_moveit_config target_pose_publisher.py \\
    --x 0.3 --y 0.2 --z 0.4

  # Publish a predefined pose
  ros2 run armurdf2_moveit_config target_pose_publisher.py --pose home

  # Interactive mode
  ros2 run armurdf2_moveit_config target_pose_publisher.py --interactive
        """
    )

    parser.add_argument('--x', type=float, help='X position (meters)')
    parser.add_argument('--y', type=float, help='Y position (meters)')
    parser.add_argument('--z', type=float, help='Z position (meters)')
    parser.add_argument('--qx', type=float, default=0.0, help='Quaternion X')
    parser.add_argument('--qy', type=float, default=0.0, help='Quaternion Y')
    parser.add_argument('--qz', type=float, default=0.0, help='Quaternion Z')
    parser.add_argument('--qw', type=float, default=1.0, help='Quaternion W')
    parser.add_argument('--pose', type=str, help='Predefined pose name (home, ready, left, right, up, down)')
    parser.add_argument('--interactive', '-i', action='store_true', help='Interactive mode')
    parser.add_argument('--topic', type=str, default='/arm_ik_bridge/target_pose',
                       help='Target topic name')
    parser.add_argument('--frame', type=str, default='base_link', help='Frame ID')

    args = parser.parse_args()

    publisher = TargetPosePublisher(topic_name=args.topic)

    try:
        if args.interactive:
            publisher.interactive_mode()
        elif args.pose:
            publisher.publish_predefined_pose(args.pose)
        elif args.x is not None and args.y is not None and args.z is not None:
            publisher.publish_pose(
                args.x, args.y, args.z,
                args.qx, args.qy, args.qz, args.qw,
                frame_id=args.frame
            )
        else:
            parser.print_help()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
