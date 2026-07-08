#!/usr/bin/env python3
"""
vehicle_ctl.py
--------------
Vehicle controller for ARMURDF2 robotic arm.

Subscribes to:
  - /controller/left_data (sensor_msgs/JointState)
    Contains: trigger, grip, button_a, button_b, button_x, button_y

Message structure from udp_unpacker.py:
  msg.name:     ['trigger', 'grip', 'button_a', 'button_b', 'button_x', 'button_y']
  msg.position: [trigger_val, grip_val, button_a_val, button_b_val, button_x_val, button_y_val]

Topics:
  Subscribe: /controller/left_data (sensor_msgs/JointState)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial

class VehicleController(Node):

    def __init__(self):
        super().__init__('vehicle_controller')

        # ── Serial Port Configuration ───────────────────────────────
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout', 0.1)

        serial_port = self.get_parameter('serial_port').value
        baudrate = self.get_parameter('baudrate').value
        timeout = self.get_parameter('timeout').value

        # ── Initialize Serial Connection ────────────────────────────
        self.serial_conn = None
        try:
            self.serial_conn = serial.Serial(
                port=serial_port,
                baudrate=baudrate,
                timeout=timeout
            )
            self.get_logger().info(f'Serial connection opened: {serial_port}')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self.get_logger().warn('Continuing without serial connection')

        # ── Controller Data Subscription ────────────────────────────
        self.declare_parameter('controller_topic', '/controller/left_data')
        controller_topic = self.get_parameter('controller_topic').value

        self.create_subscription(
            JointState, controller_topic,
            self._on_controller_data, 10,
        )

        self.get_logger().info(f'Subscribe: {controller_topic}')
        self.get_logger().info('VehicleController ready')

    # ════════════════════════════════════════════════════════════════
    # Controller data handler
    # ════════════════════════════════════════════════════════════════

    def _on_controller_data(self, msg: JointState):
        """
        Process controller data from /controller/left_data topic.

        Message structure:
          msg.name:     ['trigger', 'grip', 'button_a', 'button_b', 'button_x', 'button_y']
          msg.position: [trigger_val, grip_val, button_a_val, button_b_val, button_x_val, button_y_val]
        """
        try:
            # ── Extract data from JointState ────────────────────────
            if not msg.position or len(msg.position) < 6:
                self.get_logger().warn('Incomplete controller data')
                return

            trigger = msg.position[0]   # Trigger value (0.0 to 1.0)
            grip = msg.position[1]      # Grip value (0.0 to 1.0)
            button_a = msg.position[2]  # Button A (0.0 or 1.0)
            button_b = msg.position[3]  # Button B (0.0 or 1.0)
            button_x = msg.position[4]  # Button X (0.0 or 1.0)
            button_y = msg.position[5]  # Button Y (0.0 or 1.0)

            # ── Log extracted data ──────────────────────────────────
            self.get_logger().debug(
                f'Controller: trigger={trigger:.2f}, grip={grip:.2f}, '
                f'buttons=[A:{int(button_a)}, B:{int(button_b)}, X:{int(button_x)}, Y:{int(button_y)}]'
            )

            # ── Control logic ───────────────────────────────────────
            self._control_vehicle(
                trigger=trigger,
                grip=grip,
                button_a=button_a,
                button_b=button_b,
                button_x=button_x,
                button_y=button_y,
            )

        except Exception as e:
            self.get_logger().error(f'Error processing controller data: {e}')

    def _send_command(self, command_bytes):
        """
        Send command via serial port.

        Parameters:
          command_bytes: bytes object to send
        """
        if self.serial_conn is None or not self.serial_conn.is_open:
            self.get_logger().warn('Serial port not open, command not sent')
            return False

        try:
            self.serial_conn.write(command_bytes)
            self.get_logger().debug(f'Sent command: {command_bytes.hex()}')
            return True
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}')
            return False

    def _control_vehicle(self, trigger, grip, button_a, button_b, button_x, button_y):
        """
        Control vehicle based on controller input.

        Parameters:
          trigger:  Trigger value (0.0 to 1.0)
          grip:     Grip value (0.0 to 1.0)
          button_a, button_b, button_x, button_y: Button states (0.0 or 1.0)
        """

        # ── Handle trigger (e.g., arm movement) ──────────────────────
        if trigger > 0.1:
            self.get_logger().info(f'Trigger pressed: {trigger:.2f}')
            # TODO: Implement trigger-based control

        # ── Handle grip (e.g., gripper control) ──────────────────────
        if grip > 0.1:
            self.get_logger().info(f'Grip pressed: {grip:.2f}')
            # TODO: Implement grip-based control

        # ── Handle buttons ──────────────────────────────────────────
        if button_a > 0.5:
            self.get_logger().info('Button A pressed')
            self._send_command(bytes([0xAA, 0x01, 0xBB]))  # Example command

        if button_b > 0.5:
            self.get_logger().info('Button B pressed')
            self._send_command(bytes([0xAA, 0x02, 0xBB]))  # Example command

        if button_x > 0.5:
            self.get_logger().info('Button X pressed: Open gripper')
            self._send_command(bytes([0xAA, 0x03, 0xBB]))  # Open gripper

        if button_y > 0.5:
            self.get_logger().info('Button Y pressed: Close gripper')
            self._send_command(bytes([0xAA, 0x04, 0xBB]))  # Close gripper

    def destroy_node(self):
        """Clean up resources."""
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            self.get_logger().info('Serial connection closed')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VehicleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
