#!/usr/bin/env python3
"""
ik_solver_only.py
-----------------
Pure IK solver without RViz simulation or motion planning.
Uses only IK-computed joint states (no joint_state_broadcaster dependency).

Features:
  - Receive target end-effector pose
  - Call MoveIt IK solver to compute joint angles and velocities
  - Check for collisions
  - Output joint angles, velocities, and estimated torques
  - Continuously publish actual end-effector pose via FK (10Hz)
  - Maintain joint state from IK solutions only

Topics:
  Subscribe:  /arm_ik_bridge/target_pose    (geometry_msgs/PoseStamped)
  Subscribe:  /ik_solver/joint_solution     (sensor_msgs/JointState) - for state feedback
  Publish:    /ik_solver/joint_solution     (sensor_msgs/JointState)
  Publish:    /ik_solver/joint_torques      (sensor_msgs/JointState)
  Publish:    /arm_ik_bridge/actual_pose    (geometry_msgs/PoseStamped)
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from moveit_msgs.msg import (
    MotionPlanRequest,
    RobotState,
    PositionIKRequest,
    MoveItErrorCodes,
)
from moveit_msgs.srv import GetPositionIK, GetPositionFK
import numpy as np


JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
PLANNING_GROUP = 'arm'
END_EFFECTOR_LINK = 'link6'
BASE_FRAME = 'base_link'

# 关节最大速度 (rad/s)
JOINT_MAX_VELOCITY = {
    'j1': 1.5, 'j2': 1.5, 'j3': 1.5,
    'j4': 1.5, 'j5': 1.5, 'j6': 1.5,
}

# 关节最大力矩 (N·m) - 需要根据实际电机参数调整
JOINT_MAX_TORQUE = {
    'j1': 40.0, 'j2': 40.0, 'j3': 40.0,
    'j4': 14.0, 'j5': 14.0, 'j6': 14.0,
}


class IKSolverOnly(Node):

    def __init__(self):
        super().__init__('ik_solver_only')

        # Declare and get parameters
        self.declare_parameter('target_pose_topic', '/arm_ik_bridge/target_pose')
        self.declare_parameter('joint_solution_topic', '/ik_solver/joint_solution')
        self.declare_parameter('joint_torques_topic', '/ik_solver/joint_torques')

        target_pose_topic = self.get_parameter('target_pose_topic').value
        joint_solution_topic = self.get_parameter('joint_solution_topic').value
        joint_torques_topic = self.get_parameter('joint_torques_topic').value

        # Callback groups
        self._cb_services = MutuallyExclusiveCallbackGroup()
        self._cb_sub = MutuallyExclusiveCallbackGroup()

        # Service clients
        self.ik_client = self.create_client(
            GetPositionIK, '/compute_ik',
            callback_group=self._cb_services,
        )
        self.fk_client = self.create_client(
            GetPositionFK, '/compute_fk',
            callback_group=self._cb_services,
        )

        # Timer to continuously publish actual end-effector pose via FK
        self.create_timer(
            0.1, self._timer_publish_fk,
            callback_group=self._cb_services,
        )

        # Joint state cache (initialized to home position)
        # Home position: all joints at 0 radians
        self._current_joint_positions = [0.0] * 6
        self._current_joint_velocities = [0.0] * 6

        # Subscriptions
        # Subscribe to own joint solution output to maintain state
        self.create_subscription(
            JointState, joint_solution_topic,
            self._on_joint_solution, 10,
            callback_group=self._cb_sub,
        )
        self.create_subscription(
            PoseStamped, target_pose_topic,
            self._on_target_pose, 10,
            callback_group=self._cb_sub,
        )

        # Publishers
        self.joint_solution_pub = self.create_publisher(JointState, joint_solution_topic, 10)
        self.joint_torques_pub = self.create_publisher(JointState, joint_torques_topic, 10)
        self.actual_pose_pub = self.create_publisher(PoseStamped, '/arm_ik_bridge/actual_pose', 10)

        # Wait for services to be ready
        self.get_logger().info('Waiting for MoveIt IK service...')
        self.ik_client.wait_for_service()
        self.get_logger().info('✅ MoveIt IK service ready')
        self.get_logger().info(f'Subscribe: {target_pose_topic}')
        self.get_logger().info(f'Subscribe: {joint_solution_topic} (for state feedback)')
        self.get_logger().info(f'Publish: {joint_solution_topic}')
        self.get_logger().info(f'Publish: {joint_torques_topic}')
        self.get_logger().info('Publish: /arm_ik_bridge/actual_pose')
        self.get_logger().info('⚠️  No longer subscribing to /joint_states (joint_state_broadcaster)')
        self.get_logger().info('✅ Using only IK-computed joint states')

    # ────────────────────────────────────────────────────────────────
    # Update joint state from IK solution feedback
    # ────────────────────────────────────────────────────────────────
    def _on_joint_solution(self, msg: JointState):
        """Update joint state from own IK solution output (feedback loop)"""
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        self._current_joint_positions = [pos.get(j, 0.0) for j in JOINT_NAMES]
        self._current_joint_velocities = [vel.get(j, 0.0) for j in JOINT_NAMES]
        self.get_logger().debug(f'Updated joint state from IK solution: {[f"{p:.4f}" for p in self._current_joint_positions]}')

    # ────────────────────────────────────────────────────────────────
    # Receive target pose -> solve IK synchronously
    # ────────────────────────────────────────────────────────────────
    def _on_target_pose(self, msg: PoseStamped):
        """Receive target pose and process asynchronously"""
        try:
            self.get_logger().info(
                f'Received target pose: ({msg.pose.position.x:.3f}, '
                f'{msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})'
            )

            # Process asynchronously using executor
            future = self.executor.create_task(self._handle_target_pose_async(msg))

        except Exception as e:
            self.get_logger().error(f'Error in target pose callback: {str(e)}', exc_info=True)

    async def _handle_target_pose_async(self, msg: PoseStamped):
        """Asynchronously handle IK solving"""
        try:
            # 1. Solve IK asynchronously
            result = await self._solve_ik_async(msg)
            if result is None:
                self.get_logger().error('IK solving failed')
                return

            joint_positions, joint_velocities = result

            # 2. Estimate torques
            joint_torques = self._estimate_torques(joint_positions, joint_velocities)

            # 3. Publish joint solution
            self._publish_joint_solution(joint_positions, joint_velocities)

            # 4. Publish joint torques
            self._publish_joint_torques(joint_torques)

            self.get_logger().info('✅ IK solved and published')

        except Exception as e:
            self.get_logger().error(f'Error in async handling: {str(e)}')

    # ────────────────────────────────────────────────────────────────
    # IK solving (asynchronous)
    # ────────────────────────────────────────────────────────────────
    async def _solve_ik_async(self, target: PoseStamped):
        """Solve inverse kinematics for target pose (asynchronous)"""
        import time

        start_time = time.time()
        self.get_logger().info('═' * 80)
        self.get_logger().info('[IK SOLVING START] Building request...')

        req = PositionIKRequest()
        req.group_name = PLANNING_GROUP
        req.ik_link_name = END_EFFECTOR_LINK
        req.avoid_collisions = True
        req.robot_state = RobotState()
        req.robot_state.joint_state.name = JOINT_NAMES
        req.robot_state.joint_state.position = list(self._current_joint_positions)

        req.pose_stamped = target
        if not req.pose_stamped.header.frame_id:
            req.pose_stamped.header.frame_id = BASE_FRAME
        req.timeout.sec = 1
        # req.timeout.nanosec = 200_000_000  # 200ms

        build_time = time.time() - start_time
        self.get_logger().info(f'[IK] Request built in {build_time*1000:.1f}ms')
        self.get_logger().info(f'[IK] Current joint positions: {[f"{p:.4f}" for p in self._current_joint_positions]}')
        self.get_logger().info(f'[IK] Target pose: ({target.pose.position.x:.4f}, {target.pose.position.y:.4f}, {target.pose.position.z:.4f})')

        try:
            call_start = time.time()
            self.get_logger().info('[IK] Calling IK service (call_async)...')
            resp = await self.ik_client.call_async(GetPositionIK.Request(ik_request=req))
            call_time = time.time() - call_start

            self.get_logger().info(f'[IK] Service responded in {call_time:.2f}s')

        except Exception as e:
            elapsed = time.time() - start_time
            self.get_logger().error(f'[IK] ❌ SERVICE CALL EXCEPTION after {elapsed:.2f}s: {str(e)}')
            self.get_logger().error(f'[IK] Exception type: {type(e).__name__}')
            import traceback
            self.get_logger().error(f'[IK] Traceback: {traceback.format_exc()}')
            return None

        # Check error code
        self.get_logger().info(f'[IK] Response error code: {resp.error_code.val}')

        if resp.error_code.val != MoveItErrorCodes.SUCCESS:
            elapsed = time.time() - start_time
            self.get_logger().error(
                f'[IK] ❌ IK solving failed (error_code={resp.error_code.val}) after {elapsed:.2f}s'
            )
            error_msg = self._get_error_code_name(resp.error_code.val)
            self.get_logger().error(f'[IK] Error message: {error_msg}')
            return None

        # Parse solution
        parse_start = time.time()
        name_to_pos = dict(zip(
            resp.solution.joint_state.name,
            resp.solution.joint_state.position,
        ))
        joint_positions = [name_to_pos.get(j, 0.0) for j in JOINT_NAMES]
        joint_velocities = self._estimate_velocities(joint_positions)
        parse_time = time.time() - parse_start

        total_time = time.time() - start_time
        self.get_logger().info(f'[IK] Solution parsed in {parse_time*1000:.1f}ms')
        self.get_logger().info(f'[IK] ✅ Total IK solving time: {total_time:.2f}s')
        self.get_logger().info('═' * 80)

        self._log_ik_result(joint_positions, joint_velocities)
        return joint_positions, joint_velocities

    def _get_error_code_name(self, error_code):
        """Convert error code to human-readable name"""
        error_names = {
            MoveItErrorCodes.SUCCESS: 'SUCCESS',
            MoveItErrorCodes.FAILURE: 'FAILURE',
            MoveItErrorCodes.PLANNING_FAILED: 'PLANNING_FAILED',
            MoveItErrorCodes.INVALID_MOTION_PLAN: 'INVALID_MOTION_PLAN',
            MoveItErrorCodes.UNABLE_TO_AQUIRE_SENSOR_DATA: 'UNABLE_TO_AQUIRE_SENSOR_DATA',
            MoveItErrorCodes.TIMED_OUT: 'TIMED_OUT',
            MoveItErrorCodes.NO_IK_SOLUTION: 'NO_IK_SOLUTION',
        }
        return error_names.get(error_code, f'UNKNOWN_ERROR_{error_code}')

    # ────────────────────────────────────────────────────────────────
    # Velocity estimation
    # ────────────────────────────────────────────────────────────────
    def _estimate_velocities(self, target_positions):
        """Estimate required joint velocities based on position deltas"""
        deltas = [
            abs(target_positions[i] - self._current_joint_positions[i])
            for i in range(6)
        ]
        max_delta = max(deltas) if max(deltas) > 1e-6 else 1.0

        velocities = []
        for i, joint in enumerate(JOINT_NAMES):
            max_vel = JOINT_MAX_VELOCITY[joint]
            ratio = deltas[i] / max_delta
            vel = max_vel * 1.0 * ratio  # 使用最大速度的 100%
            vel = max(vel, 0.01) if deltas[i] > 1e-4 else 0.0
            velocities.append(vel)
        return velocities

    # ────────────────────────────────────────────────────────────────
    # Torque estimation
    # ────────────────────────────────────────────────────────────────
    def _estimate_torques(self, target_positions, velocities):
        """Estimate required joint torques based on velocities and inertia"""
        # 简单估计：根据速度和最大力矩的关系
        # 实际应该根据关节的动力学参数、负载等计算
        torques = []
        for i, joint in enumerate(JOINT_NAMES):
            max_torque = JOINT_MAX_TORQUE[joint]
            # 根据速度占比来估计力矩（速度越高，所需力矩越大）
            vel_ratio = velocities[i] / JOINT_MAX_VELOCITY[joint] if velocities[i] > 0 else 0
            torque = max_torque * vel_ratio * 0.8  # 使用 80% 的最大力矩作为估计
            torques.append(torque)
        return torques

    # ────────────────────────────────────────────────────────────────
    # Timer: FK -> publish current end-effector actual pose
    # ────────────────────────────────────────────────────────────────
    def _timer_publish_fk(self):
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [END_EFFECTOR_LINK]
        req.robot_state.joint_state.name = JOINT_NAMES
        req.robot_state.joint_state.position = list(self._current_joint_positions)

        future = self.fk_client.call_async(req)
        future.add_done_callback(self._fk_done)

    def _fk_done(self, future):
        try:
            resp = future.result()
        except Exception:
            return
        if resp.error_code.val != MoveItErrorCodes.SUCCESS:
            return
        if not resp.pose_stamped:
            return
        pose_msg = resp.pose_stamped[0]
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        self.actual_pose_pub.publish(pose_msg)

    # ────────────────────────────────────────────────────────────────
    def _publish_joint_solution(self, positions, velocities):
        """Publish joint positions and velocities"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = positions
        msg.velocity = velocities
        msg.effort = []
        self.joint_solution_pub.publish(msg)

    # ────────────────────────────────────────────────────────────────
    # Publish joint torques
    # ────────────────────────────────────────────────────────────────
    def _publish_joint_torques(self, torques):
        """Publish estimated joint torques"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.effort = torques
        msg.position = []
        msg.velocity = []
        self.joint_torques_pub.publish(msg)

    # ────────────────────────────────────────────────────────────────
    # Logging
    # ────────────────────────────────────────────────────────────────
    def _log_ik_result(self, positions, velocities):
        """Log IK solving result"""
        lines = ['─── IK Solving Result ──────────────────────────────────────']
        lines.append(f"  {'Joint':^6}  {'Angle(rad)':^12}  {'Angle(°)':^10}  {'Velocity(rad/s)':^12}")
        lines.append('  ' + '─' * 50)
        for i, joint in enumerate(JOINT_NAMES):
            lines.append(
                f'  {joint:^6}  {positions[i]:^12.4f}  '
                f'{np.degrees(positions[i]):^10.2f}  {velocities[i]:^12.4f}'
            )
        lines.append('─' * 54)
        for line in lines:
            self.get_logger().info(line)


def main(args=None):
    rclpy.init(args=args)
    node = IKSolverOnly()
    executor = MultiThreadedExecutor(num_threads=4)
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
