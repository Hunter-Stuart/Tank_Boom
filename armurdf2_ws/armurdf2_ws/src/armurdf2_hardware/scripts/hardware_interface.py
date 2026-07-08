#!/usr/bin/env python3
"""
hardware_interface.py
---------------------
ros2_control hardware interface for ARMURDF2 robotic arm.

Framework:
  - _connect_hardware()      : 建立硬件连接（由你实现）
  - _write_to_hardware()     : 发送关节角度命令到硬件（由你实现）
  - _read_from_hardware()    : 从硬件读取关节角度（由你实现）
  - _disconnect_hardware()   : 断开硬件连接（由你实现）

Topics:
  Action:  /arm_controller/follow_joint_trajectory  (接收轨迹命令)
  Publish: /joint_states  (发布硬件实际状态)
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
import time

from .Cancom.Can_motor import Can_Motor

JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']

1
class HardwareInterface(Node):

    def __init__(self):
        super().__init__('hardware_interface')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('read_frequency', 50.0)
        self.declare_parameter('state_topic', '/joint_states')

        self.read_frequency = self.get_parameter('read_frequency').value
        state_topic         = self.get_parameter('state_topic').value

        # ── Callback groups ──────────────────────────────────────────
        self._cb_action = MutuallyExclusiveCallbackGroup()
        self._cb_timer  = MutuallyExclusiveCallbackGroup()

        # ── Current joint state cache ────────────────────────────────
        self._current_positions  = [0.0] * 6
        self._current_velocities = [0.0] * 6

        # ── Hardware connection ──────────────────────────────────────
        self._connect_hardware()

        # ── Action server (receives trajectory from ros2_control) ────
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self._execute_trajectory,
            callback_group=self._cb_action,
        )

        # ── Publisher (publishes actual state to /joint_states) ──────
        self.state_pub = self.create_publisher(JointState, state_topic, 10)

        # ── Timer: periodically read hardware state ──────────────────
        self.create_timer(
            1.0 / self.read_frequency,
            self._timer_read_hardware,
            callback_group=self._cb_timer,
        )

        self.get_logger().info('Action: /arm_controller/follow_joint_trajectory')
        self.get_logger().info(f'Publish: {state_topic} at {self.read_frequency} Hz')
        self.get_logger().info('HardwareInterface ready')

    # ════════════════════════════════════════════════════════════════
    # ★ 由你实现的三个核心方法
    # ════════════════════════════════════════════════════════════════

    def _connect_hardware(self):
        """
        建立与硬件的连接。
        初始化 CAN 电机控制器，启用前 6 个关节电机。
        """
        try:
            self.hw = Can_Motor()
            self.get_logger().info('CAN device initialized')

            # 启用前 7 个关节电机（CAN_ID 1-6）
            for i in range(1, 8):
                time.sleep(0.1)
                self.hw.enable_motor(i)
                self.get_logger().info(f'Motor {i} enabled')
                time.sleep(0.2)

            # 初始化所有电机到零位置
            for i in range(1,8):
                time.sleep(0.1)
                self.hw.set_pos_speed(i, 0.0, 1.0)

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
            - 此方法在每个轨迹点执行时被调用
            - 若硬件连接未就绪，应直接返回
            - 异常需自行捕获，防止打断轨迹执行流程
        """
        if self.hw is None:
            return

        try:
            # 发送前 6 个关节电机的位置命令（CAN_ID 1-6）
            for i in range(1, 7):
                can_id = i
                pos = positions[i - 1]
                speed = self._current_velocities[i - 1]  # 使用轨迹中的速度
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
            - 此方法由定时器以 read_frequency Hz 频率循环调用
            - 返回 None 不会中断节点，仅跳过本次 /joint_states 发布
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
            # 禁用所有关节电机（CAN_ID 1-6）
            for i in range(1, 7):
                self.hw.disable_motor(i)
                time.sleep(0.1)

            # 停止 CAN 反馈监听
            self.hw.Can_Device.stop_receive()
            self.get_logger().info('Hardware disconnected')
        except Exception as e:
            self.get_logger().error(f'Error during disconnect: {e}')

    # ════════════════════════════════════════════════════════════════
    # 框架内部逻辑（无需修改）
    # ════════════════════════════════════════════════════════════════

    async def _execute_trajectory(self, goal_handle):
        """执行轨迹：逐点调用 _write_to_hardware()，并发布 feedback"""
        trajectory = goal_handle.request.trajectory
        self.get_logger().info(
            f'Received trajectory: {len(trajectory.points)} points, '
            f'joints={trajectory.joint_names}'
        )

        try:
            for i, point in enumerate(trajectory.points):
                # 按轨迹 joint_names 的顺序排列位置和速度
                name_to_pos = dict(zip(trajectory.joint_names, point.positions))
                name_to_vel = dict(zip(trajectory.joint_names, point.velocities)) if point.velocities else {}

                positions = [name_to_pos.get(j, 0.0) for j in JOINT_NAMES]
                velocities = [name_to_vel.get(j, 0.0) for j in JOINT_NAMES]

                # 缓存速度供 _write_to_hardware 使用
                self._current_velocities = velocities

                # 发送命令到硬件
                self._write_to_hardware(positions)

                # 计算当前点与下一点之间的等待时间
                if i < len(trajectory.points) - 1:
                    t_cur  = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
                    t_next = (trajectory.points[i + 1].time_from_start.sec +
                              trajectory.points[i + 1].time_from_start.nanosec / 1e9)
                    wait   = t_next - t_cur
                    if wait > 0:
                        time.sleep(wait)

                # 发布执行反馈
                feedback = FollowJointTrajectory.Feedback()
                feedback.header.stamp   = self.get_clock().now().to_msg()
                feedback.desired.positions = list(point.positions)
                feedback.actual.positions  = list(self._current_positions)
                goal_handle.publish_feedback(feedback)

            goal_handle.succeed()
            result = FollowJointTrajectory.Result()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            self.get_logger().info('✅ Trajectory execution completed')
            return result

        except Exception as e:
            self.get_logger().error(f'Trajectory execution failed: {e}')
            goal_handle.abort()
            result = FollowJointTrajectory.Result()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            return result

    def _timer_read_hardware(self):
        """定时读取硬件状态并发布到 /joint_states"""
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
    node = HardwareInterface()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
