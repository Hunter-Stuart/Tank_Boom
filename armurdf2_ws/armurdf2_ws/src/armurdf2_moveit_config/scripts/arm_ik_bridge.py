#!/usr/bin/env python3
"""
arm_ik_bridge.py
----------------
Robotic Arm IK Bridge Node (Fully Asynchronous Version)

Features:
  - Receive target end-effector pose (input)
  - Call MoveIt IK solver to compute target joint angles and velocities
  - Drive robot motion in RViz via MoveGroup Action
  - Continuously publish current actual end-effector pose (output)

Topics:
  Subscribe:  /arm_ik_bridge/target_pose    (geometry_msgs/PoseStamped)
  Publish:    /arm_ik_bridge/actual_pose    (geometry_msgs/PoseStamped)
  Publish:    /arm_ik_bridge/joint_solution (sensor_msgs/JointState)
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    JointConstraint,
    RobotState,
    PositionIKRequest,
    MoveItErrorCodes,
)
from moveit_msgs.srv import GetPositionIK, GetPositionFK
from moveit_msgs.action import MoveGroup
import numpy as np


JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
PLANNING_GROUP = 'arm'
END_EFFECTOR_LINK = 'link6'
BASE_FRAME = 'base_link'

JOINT_MAX_VELOCITY = {
    'j1': 2.0, 'j2': 2.0, 'j3': 2.0,
    'j4': 2.0, 'j5': 2.0, 'j6': 2.0,
}


class ArmIKBridge(Node):

    def __init__(self):
        super().__init__('arm_ik_bridge')

        # Declare and get parameters
        self.declare_parameter('target_pose_topic', '/arm_ik_bridge/target_pose')
        self.declare_parameter('actual_pose_topic', '/arm_ik_bridge/actual_pose')
        self.declare_parameter('joint_solution_topic', '/arm_ik_bridge/joint_solution')

        target_pose_topic = self.get_parameter('target_pose_topic').value
        actual_pose_topic = self.get_parameter('actual_pose_topic').value
        joint_solution_topic = self.get_parameter('joint_solution_topic').value

        # Each callback group runs independently to avoid deadlocks
        self._cb_services   = MutuallyExclusiveCallbackGroup()
        self._cb_action     = MutuallyExclusiveCallbackGroup()
        self._cb_sub        = MutuallyExclusiveCallbackGroup()
        self._cb_timer      = MutuallyExclusiveCallbackGroup()

        # Service clients
        self.ik_client = self.create_client(
            GetPositionIK, '/compute_ik',
            callback_group=self._cb_services,
        )
        self.fk_client = self.create_client(
            GetPositionFK, '/compute_fk',
            callback_group=self._cb_services,
        )

        # Action client
        self.move_group_client = ActionClient(
            self, MoveGroup, '/move_action',
            callback_group=self._cb_action,
        )

        # Joint state cache
        self._current_joint_positions  = [0.0] * 6
        self._current_joint_velocities = [0.0] * 6
        self._busy = False   # Prevent concurrent execution

        # Subscriptions
        self.create_subscription(
            JointState, '/joint_states',
            self._on_joint_states, 10,
            callback_group=self._cb_sub,
        )
        self.create_subscription(
            PoseStamped, target_pose_topic,
            self._on_target_pose, 10,
            callback_group=self._cb_sub,
        )

        # Publishers
        self.actual_pose_pub   = self.create_publisher(PoseStamped, actual_pose_topic, 10)
        self.joint_solution_pub = self.create_publisher(JointState,  joint_solution_topic, 10)

        # Timer: Continuously publish current end-effector pose via FK
        self.create_timer(
            0.1, self._timer_publish_fk,
            callback_group=self._cb_timer,
        )

        # Wait for services to be ready
        self.get_logger().info('Waiting for MoveIt services...')
        self.ik_client.wait_for_service()
        self.fk_client.wait_for_service()
        self.get_logger().info('✅ MoveIt services ready')
        self.get_logger().info(f'Subscribe: {target_pose_topic}')
        self.get_logger().info(f'Publish: {actual_pose_topic}')
        self.get_logger().info(f'Publish: {joint_solution_topic}')

    # ────────────────────────────────────────────────────────────────
    # Update joint state cache
    # ────────────────────────────────────────────────────────────────
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        self._current_joint_positions  = [pos.get(j, 0.0) for j in JOINT_NAMES]
        self._current_joint_velocities = [vel.get(j, 0.0) for j in JOINT_NAMES]

    # ────────────────────────────────────────────────────────────────
    # Receive target pose -> handle asynchronously
    # ────────────────────────────────────────────────────────────────
    def _on_target_pose(self, msg: PoseStamped):
        if self._busy:
            self.get_logger().warn('Previous command still executing, ignoring this request')
            return
        # Submit to async task
        self._busy = True
        future = self.executor.create_task(self._handle_target_pose(msg))

    async def _handle_target_pose(self, msg: PoseStamped):
        try:
            self.get_logger().info(
                f'Received target pose: ({msg.pose.position.x:.3f}, '
                f'{msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})'
            )

            # 1. Solve IK
            result = await self._solve_ik_async(msg)
            if result is None:
                self.get_logger().error('IK solving failed')
                return

            joint_positions, joint_velocities = result

            # 2. Publish joint solution
            self._publish_joint_solution(joint_positions, joint_velocities)

            # 3. Drive RViz robot motion
            await self._execute_motion_async(joint_positions)

        finally:
            self._busy = False

    # ────────────────────────────────────────────────────────────────
    # Asynchronous IK solving
    # ────────────────────────────────────────────────────────────────
    async def _solve_ik_async(self, target: PoseStamped):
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
        req.timeout.sec = 5

        resp = await self.ik_client.call_async(
            GetPositionIK.Request(ik_request=req)
        )

        if resp.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f'IK solving failed (error_code={resp.error_code.val})'
            )
            return None

        name_to_pos = dict(zip(
            resp.solution.joint_state.name,
            resp.solution.joint_state.position,
        ))
        joint_positions = [name_to_pos.get(j, 0.0) for j in JOINT_NAMES]
        joint_velocities = self._estimate_velocities(joint_positions)

        self._log_ik_result(joint_positions, joint_velocities)
        return joint_positions, joint_velocities

    # ────────────────────────────────────────────────────────────────
    # Velocity estimation
    # ────────────────────────────────────────────────────────────────
    def _estimate_velocities(self, target_positions):
        deltas = [
            abs(target_positions[i] - self._current_joint_positions[i])
            for i in range(6)
        ]
        max_delta = max(deltas) if max(deltas) > 1e-6 else 1.0

        velocities = []
        for i, joint in enumerate(JOINT_NAMES):
            max_vel = JOINT_MAX_VELOCITY[joint]
            ratio = deltas[i] / max_delta
            vel = max_vel * 1.0 * ratio
            vel = max(vel, 0.01) if deltas[i] > 1e-4 else 0.0
            velocities.append(vel)
        return velocities

    # ────────────────────────────────────────────────────────────────
    # Asynchronous MoveGroup execution (drive RViz robot motion)
    # ────────────────────────────────────────────────────────────────
    async def _execute_motion_async(self, joint_positions):
        if not self.move_group_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('/move_action server not available')
            return

        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = PLANNING_GROUP
        req.num_planning_attempts = 10  # 增加规划尝试次数，从 5 改为 10
        req.allowed_planning_time = 8.0  # 增加规划时间，从 5.0 改为 8.0
        req.max_velocity_scaling_factor = 1.5  # 加快速度，从 1.0 改为 1.5
        req.max_acceleration_scaling_factor = 1.5  # 加快加速度，从 1.0 改为 1.5

        constraints = Constraints()
        for i, joint in enumerate(JOINT_NAMES):
            jc = JointConstraint()
            jc.joint_name = joint
            jc.position = joint_positions[i]
            jc.tolerance_above = 0.1745  # 10 degrees in radians
            jc.tolerance_below = 0.1745  # 10 degrees in radians
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req.goal_constraints = [constraints]
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        # Send goal
        goal_handle = await self.move_group_client.send_goal_async(goal)
        if not goal_handle.accepted:
            self.get_logger().error('MoveGroup goal rejected')
            return

        self.get_logger().info('MoveGroup goal accepted, waiting for execution...')
        result_resp = await goal_handle.get_result_async()
        result = result_resp.result

        if result.error_code.val == MoveItErrorCodes.SUCCESS:
            self.get_logger().info('✅ Motion execution successful')
        else:
            self.get_logger().error(
                f'❌ Motion execution failed (error_code={result.error_code.val})'
            )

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
    # Publish joint solution
    # ────────────────────────────────────────────────────────────────
    def _publish_joint_solution(self, positions, velocities):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name     = JOINT_NAMES
        msg.position = positions
        msg.velocity = velocities
        msg.effort   = []
        self.joint_solution_pub.publish(msg)

    # ────────────────────────────────────────────────────────────────
    # Logging
    # ────────────────────────────────────────────────────────────────
    def _log_ik_result(self, positions, velocities):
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
    node = ArmIKBridge()
    # MultiThreadedExecutor 允许多个回调并发，避免死锁
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
