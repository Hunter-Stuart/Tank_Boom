#!/usr/bin/env python3
"""
arm_ik_bridge.launch.py
-----------------------
Launch file for the arm_ik_bridge node with integrated RViz visualization.

This launch file:
  1. Launches the MoveIt demo setup (robot_state_publisher, move_group, RViz)
  2. Launches the arm_ik_bridge node for IK solving and motion planning
  3. Provides command-line arguments for customization

Usage:
  ros2 launch armurdf2_moveit_config arm_ik_bridge.launch.py

  With custom topic names:
  ros2 launch armurdf2_moveit_config arm_ik_bridge.launch.py \
    target_pose_topic:=/custom/target_pose \
    actual_pose_topic:=/custom/actual_pose \
    joint_solution_topic:=/custom/joint_solution
"""

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def launch_arm_ik_bridge(context, *args, **kwargs):
    """
    Generate the arm_ik_bridge node with configured topic names.
    """
    target_pose_topic = LaunchConfiguration('target_pose_topic').perform(context)
    actual_pose_topic = LaunchConfiguration('actual_pose_topic').perform(context)
    joint_solution_topic = LaunchConfiguration('joint_solution_topic').perform(context)

    arm_ik_bridge_node = Node(
        package='armurdf2_moveit_config',
        executable='arm_ik_bridge.py',
        name='arm_ik_bridge',
        output='screen',
        parameters=[
            {
                'target_pose_topic': target_pose_topic,
                'actual_pose_topic': actual_pose_topic,
                'joint_solution_topic': joint_solution_topic,
            }
        ],
    )

    return [arm_ik_bridge_node]


def generate_launch_description():
    """
    Generate the launch description with MoveIt demo and arm_ik_bridge node.
    """

    # Declare launch arguments for topic customization
    declare_target_pose_topic = DeclareLaunchArgument(
        'target_pose_topic',
        default_value='/arm_ik_bridge/target_pose',
        description='Topic name for target end-effector pose input'
    )

    declare_actual_pose_topic = DeclareLaunchArgument(
        'actual_pose_topic',
        default_value='/arm_ik_bridge/actual_pose',
        description='Topic name for actual end-effector pose output'
    )

    declare_joint_solution_topic = DeclareLaunchArgument(
        'joint_solution_topic',
        default_value='/arm_ik_bridge/joint_solution',
        description='Topic name for joint solution output'
    )

    # Generate MoveIt demo launch (includes robot_state_publisher, move_group, RViz)
    moveit_config = MoveItConfigsBuilder("armurdf2", package_name="armurdf2_moveit_config").to_moveit_configs()
    demo_launch = generate_demo_launch(moveit_config)

    # Create launch description
    ld = LaunchDescription()

    # Add launch arguments
    ld.add_action(declare_target_pose_topic)
    ld.add_action(declare_actual_pose_topic)
    ld.add_action(declare_joint_solution_topic)

    # Add demo launch actions (robot_state_publisher, move_group, RViz, etc.)
    ld.add_action(demo_launch)

    # Add arm_ik_bridge node
    ld.add_action(OpaqueFunction(function=launch_arm_ik_bridge))

    return ld
