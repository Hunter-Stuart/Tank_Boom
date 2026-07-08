#!/usr/bin/env python3
"""
rviz_instant_display.py
-----------------------
Display IK solver results in RViz with instant movement (no animation).

Features:
  - Subscribe to IK solution from ik_solver_only
  - Continuously republish to /rviz/joint_states at high frequency
  - Ensure RViz always shows the latest IK solution

Topics:
  Subscribe:  /ik_solver/joint_solution    (sensor_msgs/JointState)
  Publish:    /rviz/joint_states           (sensor_msgs/JointState) - for RViz display
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']


class RVizInstantDisplay(Node):

    def __init__(self):
        super().__init__('rviz_instant_display')

        # Declare parameters
        self.declare_parameter('ik_solution_topic', '/ik_solver/joint_solution')
        self.declare_parameter('rviz_joint_states_topic', '/rviz/joint_states')
        self.declare_parameter('publish_frequency', 100.0)  # Hz

        ik_solution_topic = self.get_parameter('ik_solution_topic').value
        rviz_joint_states_topic = self.get_parameter('rviz_joint_states_topic').value
        publish_frequency = self.get_parameter('publish_frequency').value

        # Subscription
        self.create_subscription(
            JointState,
            ik_solution_topic,
            self.ik_solution_callback,
            10
        )

        # Publisher - for RViz display
        self.rviz_joint_pub = self.create_publisher(
            JointState,
            rviz_joint_states_topic,
            10
        )

        # Store latest IK solution
        self.latest_joint_state = None
        self.solution_received = False

        # Timer to continuously publish at fixed frequency
        timer_period = 1.0 / publish_frequency
        self.create_timer(timer_period, self._timer_publish_joint_state)

        self.get_logger().info(f'Subscribe: {ik_solution_topic}')
        self.get_logger().info(f'Publish: {rviz_joint_states_topic} (for RViz display) at {publish_frequency} Hz')
        self.get_logger().info('RViz Instant Display initialized')

    def ik_solution_callback(self, msg: JointState):
        """Receive IK solution and store for continuous publishing"""
        try:
            # Store the latest solution
            self.latest_joint_state = JointState()
            self.latest_joint_state.header.frame_id = 'base_link'
            self.latest_joint_state.name = msg.name
            self.latest_joint_state.position = msg.position
            self.latest_joint_state.velocity = msg.velocity if msg.velocity else [0.0] * len(msg.name)
            self.latest_joint_state.effort = msg.effort if msg.effort else []

            self.solution_received = True

            self.get_logger().debug(f'New IK solution received: {msg.name}')

            # Print joint angles for monitoring
            print(f"\n{'='*80}")
            print(f"RViz INSTANT DISPLAY UPDATE")
            print(f"{'='*80}")
            print(f"{'Joint':^8} {'Angle(rad)':^15} {'Angle(°)':^12}")
            print(f"{'-'*35}")
            import math
            for i, joint_name in enumerate(msg.name):
                angle_rad = msg.position[i] if i < len(msg.position) else 0.0
                angle_deg = math.degrees(angle_rad)
                print(f"{joint_name:^8} {angle_rad:^15.4f} {angle_deg:^12.2f}")
            print(f"{'='*80}\n")

        except Exception as e:
            self.get_logger().error(f'Error processing IK solution: {str(e)}')

    def _timer_publish_joint_state(self):
        """Continuously publish the latest joint state"""
        if self.latest_joint_state is not None:
            self.latest_joint_state.header.stamp = self.get_clock().now().to_msg()
            self.rviz_joint_pub.publish(self.latest_joint_state)
            self.get_logger().debug('Published joint state to RViz')


def main(args=None):
    rclpy.init(args=args)
    node = RVizInstantDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

