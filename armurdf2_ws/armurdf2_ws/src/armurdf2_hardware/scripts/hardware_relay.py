#!/usr/bin/env python3
"""
hardware_relay.py
-----------------
Relay node: subscribes to IK-computed joint solution and directly
drives hardware without ros2_control trajectory interpolation.

Framework:
  - _connect_hardware()      : 建立硬件连接（由你实现）
  - _write_to_hardware()     : 发送关节角度命令到硬件（由你实现）
  - _read_from_hardware()    : 从硬件读取关节角度（由你实现）
  - _disconnect_hardware()   : 断开硬件连接（由你实现）

Topics:
  Subscribe: /ik_solver/joint_solution  (接收 IK 解)
  Publish:   /hardware/joint_states     (发布硬件实际状态)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time

from .Cancom.Can_motor import Can_Motor


JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']


class HardwareRelay(Node):

    def __init__(self):
        super().__init__('hardware_relay')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('command_topic',  '/ik_solver/joint_solution')
        self.declare_parameter('state_topic',    '/hardware/joint_states')
        self.declare_parameter('read_frequency', 50.0)

        command_topic       = self.get_parameter('command_topic').value
        state_topic         = self.get_parameter('state_topic').value
        self.read_frequency = self.get_parameter('read_frequency').value

        # ── Current joint state cache ────────────────────────────────
        self._current_positions  = [0.0] * 6
        self._current_velocities = [0.0] * 6

        # ── Hardware connection ──────────────────────────────────────
        self._connect_hardware()

        # ── Subscription (receives IK solution) ──────────────────────
        self.create_subscription(
            JointState, command_topic,
            self._on_joint_command, 10,
        )

        # ── Publisher (publishes hardware actual state) ───────────────
        self.state_pub = self.create_publisher(JointState, state_topic, 10)

        # ── Timer: periodically read hardware state ──────────────────
        self.create_timer(
            1.0 / self.read_frequency,
            self._timer_read_hardware,
        )

        self.get_logger().info(f'Subscribe: {command_topic}')
        self.get_logger().info(f'Publish:   {state_topic} at {self.read_frequency} Hz')
        self.get_logger().info('HardwareRelay ready')

    # ════════════════════════════════════════════════════════════════
    # ★ 由你实现的四个核心方法
    # ════════════════════════════════════════════════════════════════

    def _connect_hardware(self):
        """
        建立与硬件的连接。
        初始化 CAN 电机控制器，启用前 7 个关节电机。
        """
        try:
            self.hw = Can_Motor()
            self.get_logger().info('CAN device initialized')

            # 启用前 7 个关节电机（CAN_ID 1-7）
            for i in range(1, 8):
                time.sleep(0.1)
                self.hw.enable_motor(i)
                self.get_logger().info(f'Motor {i} enabled')
                time.sleep(0.2) 

            # 初始化所有电机到零位置
            # for i in range(1, 8):
            #     time.sleep(0.1)
            #     self.hw.set_pos_speed(i, 0.0, 1.0)

            self.hw.set_pos_speed(1,0.0,0.3)
            time.sleep(0.5)
            self.hw.set_pos_speed(2,0.0,0.3)
            time.sleep(0.5)
            self.hw.set_pos_speed(3,0.0,0.3)
            time.sleep(0.5)
            self.hw.set_pos_speed(6,0.0,0.3)
            time.sleep(0.5)
            self.hw.set_pos_speed(5,0.0,0.3)
            time.sleep(0.5)
            self.hw.set_pos_speed(4,0.0,0.3)
            time.sleep(0.5)

            # 启动 CAN 反馈监听
            self.hw.Can_Monitor()
            self.get_logger().info('CAN feedback monitor started')

        except Exception as e:
            self.get_logger().error(f'Failed to connect hardware: {e}')
            self.hw = None

    def _write_to_hardware(self, positions: list):
        """
        将关节角度命令发送到硬件。

        参数:
            positions (list[float]): 6个关节目标角度，单位为弧度，顺序为 [j1..j6]

        说明:
            - 每次收到新的 IK 解时调用
            - 若硬件连接未就绪，应直接返回
            - 异常需自行捕获
        """
        if self.hw is None:
            return

        try:
            # 发送前 6 个关节电机的位置命令（CAN_ID 1-6）
            for i in range(6):
                can_id = i + 1
                pos = positions[i]
                speed = self._current_velocities[i]  # 使用 IK 解算出的速度
                self.hw.set_pos_speed(can_id, pos, speed)
        except Exception as e:
            self.get_logger().error(f'Error writing to hardware: {e}')

    def _read_from_hardware(self):
        """
        从硬件读取当前关节角度。

        返回值:
            list[float]: 6个关节当前角度，单位为弧度，顺序为 [j1..j6]
            None:        读取失败或无数据时返回 None，跳过本次发布

        说明:
            - 由定时器以 read_frequency Hz 频率循环调用
            - 返回 None 不会中断节点，仅跳过本次 /hardware/joint_states 发布
        """
        if self.hw is None:
            return None

        try:
            positions = []
            for can_id in range(1, 7):  # 6个电机，CAN_ID 从 1 到 6
                state = self.hw.get_motor_state(can_id)
                if state is None:
                    return None  # 某个电机还没有反馈数据
                positions.append(state['q'])

            return positions
        except Exception as e:
            self.get_logger().error(f'Error reading hardware: {e}')
            return None

    def _disconnect_hardware(self):
        """
        断开与硬件的连接，释放资源。
        在节点关闭时由 destroy_node() 自动调用。
        """
        if self.hw is None:
            return

        try:

            # # 归零所有关节电机（CAN_ID 1-7）
            # for i in range(1, 8):
            #     self.hw.set_pos_speed(i, 0.0, 1.0)
            #     time.sleep(0.1)

            # time.sleep(3)
            # # 禁用所有关节电机（CAN_ID 1-7）
            # for i in range(1, 8):
            #     self.hw.disable_motor(i)
            #     time.sleep(0.1)

            # 停止 CAN 反馈监听
            self.hw.Can_Device.stop_receive()
            self.get_logger().info('Hardware disconnected')
        except Exception as e:
            self.get_logger().error(f'Error during disconnect: {e}')

    # ════════════════════════════════════════════════════════════════
    # 框架内部逻辑（无需修改）
    # ════════════════════════════════════════════════════════════════

    def _on_joint_command(self, msg: JointState):
        """收到 IK 解 → 调用 _write_to_hardware()"""
        pos_map   = dict(zip(msg.name, msg.position))
        vel_map   = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}

        positions = [pos_map.get(j, 0.0) for j in JOINT_NAMES]
        velocities = [vel_map.get(j, 0.0) for j in JOINT_NAMES]

        # 缓存速度供 _write_to_hardware 使用
        self._current_velocities = velocities

        self._write_to_hardware(positions)

    def _timer_read_hardware(self):
        """定时读取硬件状态并发布到 /hardware/joint_states"""
        positions = self._read_from_hardware()
        if positions is None:
            return

        self._current_positions = list(positions)

        msg = JointState()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.name            = JOINT_NAMES
        msg.position        = self._current_positions
        msg.velocity        = self._current_velocities
        self.state_pub.publish(msg)

    def destroy_node(self):
        """节点关闭时断开硬件连接"""
        try:
            self._disconnect_hardware()
            self.get_logger().info('Hardware disconnected')
        except Exception as e:
            self.get_logger().error(f'Error during disconnect: {e}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 