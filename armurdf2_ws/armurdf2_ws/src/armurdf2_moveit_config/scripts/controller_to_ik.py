#!/usr/bin/env python3
"""
controller_to_ik.py
-------------------
A ROS 2 node that processes controller pose input and publishes target poses for IK solving.

This node:
- Subscribes to /controller/right_pose       (remote controller pose)
- Subscribes to /arm_ik_bridge/actual_pose   (current arm end-effector pose, from ik_solver_only FK)
- Subscribes to /ik_solver/joint_solution    (IK solving result, from ik_solver_only)
- Processes and constrains the controller pose
- Publishes to /arm_ik_bridge/target_pose    (for ik_solver_only)
- Prevents sending new targets while IK is solving

Usage:
  ros2 run armurdf2_moveit_config controller_to_ik.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from math import atan2, asin, degrees, radians, cos, sin
import math


class ControllerToIK(Node):
    def __init__(self):
        super().__init__('controller_to_ik')

        # Subscribers
        self.controller_pose_sub = self.create_subscription(
            PoseStamped,
            '/controller/right_pose',
            self.controller_pose_callback,
            10
        )

        self.actual_pose_sub = self.create_subscription(
            PoseStamped,
            '/arm_ik_bridge/actual_pose',
            self.actual_pose_callback,
            10
        )

        self.joint_solution_sub = self.create_subscription(
            JointState,
            '/ik_solver/joint_solution',
            self.joint_solution_callback,
            10
        )

        # Timer to reset ik_executing flag if no solution received within timeout
        self.create_timer(
            0.5,  # 300ms timeout (matches IK solver timeout + buffer)
            self.ik_timeout_check
        )

        # Publisher
        self.target_pose_pub = self.create_publisher(
            PoseStamped,
            '/arm_ik_bridge/target_pose',
            10
        )

        self.buffered_position_pub = self.create_publisher(
            Float64MultiArray,
            '/controller_to_ik/buffered_position',
            10
        )

        # Buffered position (initial value)
        self.buffered_position = {
            'x': -0.0667,
            'y': 0.0120,
            'z': 0.3944
        }

        # Store latest poses
        self.current_controller_pose = None
        self.current_actual_pose = None
        self.last_controller_position = None
        self.last_sent_controller_position = None

        # IK execution state tracking
        self.ik_executing = False
        self.last_solution_timestamp = None
        self.ik_request_timestamp = None

        # Send frequency control
        self.last_send_time = None
        self.min_send_interval = 0.20  # 5Hz (0.20 seconds)

        # Constraints
        self.pitch_limit = radians(30)  # ±30 degrees
        self.yaw_limit = radians(45)    # ±45 degrees

        self.get_logger().info('ControllerToIK node initialized')
        self.get_logger().info(f'Initial buffered position: x={self.buffered_position["x"]}, y={self.buffered_position["y"]}, z={self.buffered_position["z"]}')
        self.get_logger().info('Subscribing to /controller/right_pose, /arm_ik_bridge/actual_pose, and /ik_solver/joint_solution')
        self.get_logger().info('Publishing to /arm_ik_bridge/target_pose')
        self.get_logger().info(f'Minimum send interval: {self.min_send_interval} seconds')

    def controller_pose_callback(self, msg: PoseStamped):
        """Handle incoming controller pose"""
        # Check if IK is still executing
        if self.ik_executing:
            self.get_logger().debug('IK still executing, ignoring controller input')
            return

        self.current_controller_pose = msg

        # Extract controller position
        controller_pos = msg.pose.position
        current_pos = [controller_pos.x, controller_pos.y, controller_pos.z]

        # Initialize last position on first call
        if self.last_controller_position is None:
            self.last_controller_position = current_pos
            self.last_sent_controller_position = current_pos
            return

        # Calculate magnitude of current controller position (from origin)
        magnitude = math.sqrt(current_pos[0]**2 + current_pos[1]**2 + current_pos[2]**2)

        self.get_logger().info(
            f'Controller input: magnitude={magnitude:.4f}m, '
            f'current_pos=({current_pos[0]:.4f}, {current_pos[1]:.4f}, {current_pos[2]:.4f})'
        )

        # Check if magnitude is large enough to trigger sending
        if magnitude >= 0.05:
            # 检查发送间隔限制
            now = self.get_clock().now()
            if self.last_send_time is not None:
                elapsed = (now - self.last_send_time).nanoseconds / 1e9
                if elapsed < self.min_send_interval:
                    self.get_logger().debug(
                        f'Send interval too short ({elapsed:.3f}s < {self.min_send_interval}s), skipping'
                    )
                    return

            # Map controller coordinates to arm coordinates
            # Controller pos[0] -> Arm Y+
            # Controller pos[1] -> Arm Z+
            # Controller pos[2] -> Arm X+
            # Scale controller input by 0.5
            target_pos = {
                'x': self.buffered_position['x'] + current_pos[2] * 0.5,  # Controller pos[2] -> Arm X
                'y': self.buffered_position['y'] + current_pos[0] * 0.5,  # Controller pos[0] -> Arm Y
                'z': self.buffered_position['z'] + current_pos[1] * 0.5   # Controller pos[1] -> Arm Z
            }

            # Get orientation from controller pose and apply constraints
            target_orientation = self.constrain_orientation_with_mapping(msg.pose.orientation)

            # Publish target pose
            target_pose = PoseStamped()
            target_pose.header.frame_id = 'base_link'
            target_pose.header.stamp = self.get_clock().now().to_msg()
            target_pose.pose.position.x = target_pos['x']
            target_pose.pose.position.y = target_pos['y']
            target_pose.pose.position.z = target_pos['z']
            target_pose.pose.orientation = target_orientation

            self.target_pose_pub.publish(target_pose)

            # Publish buffered position for monitoring
            buffered_msg = Float64MultiArray()
            buffered_msg.data = [
                self.buffered_position['x'],
                self.buffered_position['y'],
                self.buffered_position['z']
            ]
            self.buffered_position_pub.publish(buffered_msg)

            self.ik_executing = True
            self.ik_request_timestamp = self.get_clock().now()
            self.last_sent_controller_position = current_pos
            self.last_send_time = now

            print(f"\n{'='*80}")
            print(f"TARGET POSE SENT")
            print(f"{'='*80}")
            print(f"Controller Position (hand movement):")
            print(f"  pos[0] (->Arm Y): {current_pos[0]:8.4f} m")
            print(f"  pos[1] (->Arm Z): {current_pos[1]:8.4f} m")
            print(f"  pos[2] (->Arm X): {current_pos[2]:8.4f} m")
            print(f"  Magnitude: {magnitude:.4f} m")
            print(f"\nBuffered Position (reference point):")
            print(f"  X: {self.buffered_position['x']:8.4f} m")
            print(f"  Y: {self.buffered_position['y']:8.4f} m")
            print(f"  Z: {self.buffered_position['z']:8.4f} m")
            print(f"\nTarget Position (sent to IK solver):")
            print(f"  X: {target_pos['x']:8.4f} m")
            print(f"  Y: {target_pos['y']:8.4f} m")
            print(f"  Z: {target_pos['z']:8.4f} m")
            print(f"{'='*80}\n")

            self.get_logger().info(
                f'Published target pose: pos=({target_pos["x"]:.4f}, {target_pos["y"]:.4f}, {target_pos["z"]:.4f})'
            )
        else:
            # Small magnitude, update buffered position from actual pose
            if self.current_actual_pose:
                actual_pos = self.current_actual_pose.pose.position
                self.buffered_position['x'] = actual_pos.x
                self.buffered_position['y'] = actual_pos.y
                self.buffered_position['z'] = actual_pos.z
                self.get_logger().debug(f'Updated buffer from actual pose: x={self.buffered_position["x"]:.4f}, y={self.buffered_position["y"]:.4f}, z={self.buffered_position["z"]:.4f}')

        self.last_controller_position = current_pos

    def actual_pose_callback(self, msg: PoseStamped):
        """Handle incoming actual arm pose"""
        self.current_actual_pose = msg

    def joint_solution_callback(self, msg: JointState):
        """Handle IK solving result"""
        # Update timestamp to track when solution was received
        self.last_solution_timestamp = self.get_clock().now()
        self.ik_executing = False

        self.get_logger().debug('IK solution received, ready for next command')

    def ik_timeout_check(self):
        """Check if IK solving has timed out (no solution received within 1 second)"""
        if not self.ik_executing:
            return

        if self.ik_request_timestamp is None:
            return

        elapsed = (self.get_clock().now() - self.ik_request_timestamp).nanoseconds / 1e9
        if elapsed > 1.0:
            self.get_logger().warn(f'IK solving timeout after {elapsed:.2f}s, resetting state')
            self.ik_executing = False

    @staticmethod
    def calculate_displacement(pos1, pos2):
        """Calculate Euclidean distance between two positions"""
        dx = pos2[0] - pos1[0]
        dy = pos2[1] - pos1[1]
        dz = pos2[2] - pos1[2]
        return math.sqrt(dx*dx + dy*dy + dz*dz)

    def quaternion_to_euler(self, qx, qy, qz, qw):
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

    def euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion"""
        cy = cos(yaw * 0.5)
        sy = sin(yaw * 0.5)
        cp = cos(pitch * 0.5)
        sp = sin(pitch * 0.5)
        cr = cos(roll * 0.5)
        sr = sin(roll * 0.5)

        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy

        return qx, qy, qz, qw

    def constrain_orientation(self, orientation) -> Quaternion:
        """Apply orientation constraints: pitch ±30°, yaw ±45°, roll unconstrained"""
        qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w
        roll, pitch, yaw = self.quaternion_to_euler(qx, qy, qz, qw)

        # Constrain pitch to ±30 degrees
        if pitch > self.pitch_limit:
            pitch = self.pitch_limit
        elif pitch < -self.pitch_limit:
            pitch = -self.pitch_limit

        # Constrain yaw to ±45 degrees
        if yaw > self.yaw_limit:
            yaw = self.yaw_limit
        elif yaw < -self.yaw_limit:
            yaw = -self.yaw_limit

        # Roll is unconstrained, convert back to quaternion
        qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)

        return Quaternion(x=qx, y=qy, z=qz, w=qw)

    def constrain_orientation_with_mapping(self, orientation) -> Quaternion:
        """Apply orientation constraints with coordinate frame mapping.
        Maps controller frame (pos[0], pos[1], pos[2]) to arm frame (Y, Z, X).
        Constraints: pitch ±30°, yaw ±45°, roll unconstrained.
        """
        qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w
        roll, pitch, yaw = self.quaternion_to_euler(qx, qy, qz, qw)

        # Transform Euler angles from controller frame to arm frame
        # Controller frame: roll_c, pitch_c, yaw_c
        # Arm frame: roll_a, pitch_a, yaw_a
        # Mapping: pos[0]_c (Y axis) -> Y_a, pos[1]_c (Z axis) -> Z_a, pos[2]_c (X axis) -> X_a
        # This transforms the rotation axes:
        # roll_c (rotation around pos[2]_c = X_a) → roll_a
        # pitch_c (rotation around pos[0]_c = Y_a) → pitch_a
        # yaw_c (rotation around pos[1]_c = Z_a) → yaw_a
        roll_a = roll
        pitch_a = pitch
        yaw_a = yaw

        # Constrain pitch to ±30 degrees
        if pitch_a > self.pitch_limit:
            pitch_a = self.pitch_limit
        elif pitch_a < -self.pitch_limit:
            pitch_a = -self.pitch_limit

        # Constrain yaw to ±45 degrees
        if yaw_a > self.yaw_limit:
            yaw_a = self.yaw_limit
        elif yaw_a < -self.yaw_limit:
            yaw_a = -self.yaw_limit

        # Roll is unconstrained, convert back to quaternion
        qx, qy, qz, qw = self.euler_to_quaternion(roll_a, pitch_a, yaw_a)

        return Quaternion(x=qx, y=qy, z=qz, w=qw)


def main(args=None):
    rclpy.init(args=args)

    node = ControllerToIK()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
