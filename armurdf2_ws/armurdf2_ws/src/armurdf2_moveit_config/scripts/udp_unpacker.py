#!/usr/bin/env python3
"""
udp_unpacker.py
---------------
UDP receiver node for remote controller pose data.

This node receives UDP packets containing pose data from two controllers (left and right)
and publishes them to separate ROS 2 topics for further processing.

Protocol format: <hand> <pos_x> <pos_y> <pos_z> <quat_x> <quat_y> <quat_z> <quat_w>
                 [trigger] [grip] [button_a] [button_b] [button_x] [button_y] [rate] [timestamp_ns]

Topics published:
  /controller/left_pose   (geometry_msgs/PoseStamped)
  /controller/right_pose  (geometry_msgs/PoseStamped)
  /controller/left_data   (sensor_msgs/JointState) - contains button and trigger data
  /controller/right_data  (sensor_msgs/JointState) - contains button and trigger data

Usage:
  ros2 run armurdf2_moveit_config udp_unpacker.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
import socket
import threading


class UDPUnpacker(Node):
    """UDP receiver node for controller pose data"""

    def __init__(self):
        super().__init__('udp_unpacker')

        # Declare parameters
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 5100)

        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value

        # Publishers for left controller
        self.left_pose_pub = self.create_publisher(
            PoseStamped, '/controller/left_pose', 10
        )
        self.left_data_pub = self.create_publisher(
            JointState, '/controller/left_data', 10
        )

        # Publishers for right controller
        self.right_pose_pub = self.create_publisher(
            PoseStamped, '/controller/right_pose', 10
        )
        self.right_data_pub = self.create_publisher(
            JointState, '/controller/right_data', 10
        )

        # UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Start UDP receiver in background thread
        self.receiver_thread = threading.Thread(target=self._udp_receiver_loop, daemon=True)
        self.receiver_thread.start()

        self.get_logger().info(f'UDP unpacker initialized')
        self.get_logger().info(f'Listening on {self.host}:{self.port}')
        self.get_logger().info('Publishing to /controller/left_pose, /controller/left_data')
        self.get_logger().info('Publishing to /controller/right_pose, /controller/right_data')

    def _udp_receiver_loop(self):
        """Background thread for UDP reception"""
        try:
            self.sock.bind((self.host, self.port))
            self.get_logger().info(f'Successfully bound to {self.host}:{self.port}')
        except OSError as e:
            self.get_logger().error(f'Failed to bind to {self.host}:{self.port}: {e}')
            return

        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                payload_str = data.decode('utf-8')
                parsed_data = self._parse_datagram(payload_str)

                if parsed_data:
                    hand = parsed_data['hand']
                    self._publish_data(hand, parsed_data)

            except Exception as e:
                self.get_logger().error(f'Error receiving UDP data: {e}')

    def _parse_datagram(self, payload):
        """
        Parse UDP datagram.
        Format: <hand> <pos_x> <pos_y> <pos_z> <quat_x> <quat_y> <quat_z> <quat_w>
                [trigger] [grip] [button_a] [button_b] [button_x] [button_y] [rate] [timestamp_ns]
        """
        try:
            parts = payload.strip().split()

            if not parts:
                return None

            sample = {}

            # Parse hand identifier
            hand_token = parts.pop(0).upper()
            if hand_token in ['L', 'LEFT']:
                sample['hand'] = 'LEFT'
            elif hand_token in ['R', 'RIGHT']:
                sample['hand'] = 'RIGHT'
            else:
                self.get_logger().warn(f'Unknown hand identifier: {hand_token}')
                return None

            # Parse position and orientation (required)
            if len(parts) < 7:
                self.get_logger().warn(f'Incomplete data packet, missing position/orientation: {parts}')
                return None

            sample['position'] = [float(p) for p in parts[0:3]]
            sample['orientation'] = [float(p) for p in parts[3:7]]
            parts = parts[7:]

            # Parse optional parameters
            sample['trigger'] = float(parts.pop(0)) if parts else 0.0
            sample['grip'] = float(parts.pop(0)) if parts else 0.0
            sample['button_a'] = bool(int(parts.pop(0))) if parts else False
            sample['button_b'] = bool(int(parts.pop(0))) if parts else False
            sample['button_x'] = bool(int(parts.pop(0))) if parts else False
            sample['button_y'] = bool(int(parts.pop(0))) if parts else False

            # Parse rate and timestamp
            if parts:
                temp_value = float(parts.pop(0))
                if temp_value in [0.1, 1.0]:
                    sample['rate'] = temp_value
                    sample['timestamp_ns'] = int(parts.pop(0)) if parts else 0
                else:
                    sample['rate'] = 0.1
                    sample['timestamp_ns'] = int(temp_value)
            else:
                sample['rate'] = 0.1
                sample['timestamp_ns'] = 0

            return sample

        except (ValueError, IndexError) as e:
            self.get_logger().error(f'Error parsing datagram: {e}, payload: {payload}')
            return None

    def _publish_data(self, hand, parsed_data):
        """Publish parsed data to appropriate topics"""
        # Publish pose
        pose_msg = PoseStamped()
        pose_msg.header = Header(
            frame_id='base_link',
            stamp=self.get_clock().now().to_msg()
        )
        pose_msg.pose.position = Point(
            x=parsed_data['position'][0],
            y=parsed_data['position'][1],
            z=parsed_data['position'][2]
        )
        pose_msg.pose.orientation = Quaternion(
            x=parsed_data['orientation'][0],
            y=parsed_data['orientation'][1],
            z=parsed_data['orientation'][2],
            w=parsed_data['orientation'][3]
        )

        # Publish button and trigger data
        data_msg = JointState()
        data_msg.header = Header(
            frame_id='base_link',
            stamp=self.get_clock().now().to_msg()
        )
        data_msg.name = ['trigger', 'grip', 'button_a', 'button_b', 'button_x', 'button_y']
        data_msg.position = [
            parsed_data['trigger'],
            parsed_data['grip'],
            float(parsed_data['button_a']),
            float(parsed_data['button_b']),
            float(parsed_data['button_x']),
            float(parsed_data['button_y'])
        ]

        if hand == 'LEFT':
            self.left_pose_pub.publish(pose_msg)
            self.left_data_pub.publish(data_msg)
            self.get_logger().info(
                f'LEFT: pos=({parsed_data["position"][0]:.3f}, {parsed_data["position"][1]:.3f}, {parsed_data["position"][2]:.3f}), '
                f'ori=({parsed_data["orientation"][0]:.3f}, {parsed_data["orientation"][1]:.3f}, {parsed_data["orientation"][2]:.3f}, {parsed_data["orientation"][3]:.3f}), '
                f'trigger={parsed_data["trigger"]:.2f}, grip={parsed_data["grip"]:.2f}, '
                f'buttons=[A:{parsed_data["button_a"]}, B:{parsed_data["button_b"]}, X:{parsed_data["button_x"]}, Y:{parsed_data["button_y"]}]'
            )
        elif hand == 'RIGHT':
            self.right_pose_pub.publish(pose_msg)
            self.right_data_pub.publish(data_msg)
            self.get_logger().info(
                f'RIGHT: pos=({parsed_data["position"][0]:.3f}, {parsed_data["position"][1]:.3f}, {parsed_data["position"][2]:.3f}), '
                f'ori=({parsed_data["orientation"][0]:.3f}, {parsed_data["orientation"][1]:.3f}, {parsed_data["orientation"][2]:.3f}, {parsed_data["orientation"][3]:.3f}), '
                f'trigger={parsed_data["trigger"]:.2f}, grip={parsed_data["grip"]:.2f}, '
                f'buttons=[A:{parsed_data["button_a"]}, B:{parsed_data["button_b"]}, X:{parsed_data["button_x"]}, Y:{parsed_data["button_y"]}]'
            )


def main(args=None):
    rclpy.init(args=args)

    unpacker = UDPUnpacker()

    try:
        rclpy.spin(unpacker)
    except KeyboardInterrupt:
        unpacker.get_logger().info('Shutting down...')
    finally:
        unpacker.sock.close()
        unpacker.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
