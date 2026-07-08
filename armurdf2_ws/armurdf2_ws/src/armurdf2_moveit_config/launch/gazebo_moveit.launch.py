"""
gazebo_moveit.launch.py
-----------------------
启动 Gazebo Harmonic 仿真 + MoveIt 2 + RViz，三者协同工作。

启动顺序：
  1. 发布机器人描述 (robot_state_publisher)          ← use_sim_time=true
  2. 启动 Gazebo Harmonic (gz sim)
  3. 在 Gazebo 中生成机器人模型 (ros_gz_sim create)
  4. 加载 ros2_control 控制器 (controller_manager由gz_ros2_control接管)
  5. 激活 joint_state_broadcaster 和 arm_controller
  6. 启动 MoveIt 2 move_group
  7. 启动 RViz (可选)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # ──────────────────────────────────────────────
    # 设置 Gazebo 资源路径（让 Gazebo 能找到 package:// 资源）
    # ──────────────────────────────────────────────
    armurdf2_share = get_package_share_directory("armurdf2")

    # Gazebo 需要 GZ_SIM_RESOURCE_PATH 包含 package 的父目录
    # 这样它才能解析 model://armurdf2/meshes/...
    install_dir = os.path.dirname(armurdf2_share)

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=install_dir,
    )

    # ──────────────────────────────────────────────
    # 声明参数
    # ──────────────────────────────────────────────
    declared_arguments = [
        DeclareLaunchArgument(
            "gz_world",
            default_value="empty.sdf",
            description="Gazebo world file (empty.sdf or absolute path)",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz with MoveIt plugin",
        ),
        DeclareLaunchArgument(
            "gz_verbose",
            default_value="false",
            description="Verbose Gazebo output",
        ),
    ]

    gz_world  = LaunchConfiguration("gz_world")
    use_rviz  = LaunchConfiguration("use_rviz")

    # ──────────────────────────────────────────────
    # MoveIt 配置 (use_sim=true → GazeboSimSystem)
    # ──────────────────────────────────────────────
    moveit_config = (
        MoveItConfigsBuilder("armurdf2", package_name="armurdf2_moveit_config")
        .robot_description(
            mappings={
                "use_sim": "true",
                "initial_positions_file": os.path.join(
                    get_package_share_directory("armurdf2_moveit_config"),
                    "config",
                    "initial_positions.yaml",
                ),
            }
        )
        .robot_description_semantic()
        .robot_description_kinematics()
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # ──────────────────────────────────────────────
    # 1. robot_state_publisher
    # ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": True},
        ],
    )

    # ──────────────────────────────────────────────
    # 2. 启动 Gazebo Harmonic (无头模式，跳过 GUI)
    # ──────────────────────────────────────────────
    gz_sim = ExecuteProcess(
        cmd=["gz", "sim", "-r", gz_world],
        output="screen",
    )

    # ──────────────────────────────────────────────
    # 3. 生成机器人 (robot_description 已由 RSP 发布到 /robot_description)
    #    延迟 5 秒启动，等待 Gazebo 完全初始化
    # ──────────────────────────────────────────────
    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_armurdf2",
                output="screen",
                arguments=[
                    "-topic", "/robot_description",
                    "-name",  "armurdf2",
                    "-z",     "0.0",
                ],
                parameters=[{"use_sim_time": True}],
            )
        ],
    )

    # ──────────────────────────────────────────────
    # 4. /clock 桥接 (Gazebo → ROS 2)
    # ──────────────────────────────────────────────
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        parameters=[{"use_sim_time": True}],
    )

    # ──────────────────────────────────────────────
    # 5. 激活控制器 (spawn 之后)
    # ──────────────────────────────────────────────
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active",
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    load_arm_controller = ExecuteProcess(
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active",
            "arm_controller",
        ],
        output="screen",
    )

    # 等待 spawn 完成后再加载控制器
    load_controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_sim,
            on_exit=[
                TimerAction(
                    period=2.0,
                    actions=[load_joint_state_broadcaster],
                ),
            ],
        )
    )

    load_arm_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_arm_controller],
        )
    )

    # ──────────────────────────────────────────────
    # 6. MoveIt move_group
    # ──────────────────────────────────────────────
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
            {"trajectory_execution.allowed_execution_duration_scaling": 2.0},
            {"trajectory_execution.allowed_goal_duration_margin": 5.0},
            {"trajectory_execution.execution_duration_monitoring": False},
        ],
    )

    # ──────────────────────────────────────────────
    # 7. RViz
    # ──────────────────────────────────────────────
    rviz_config = os.path.join(
        get_package_share_directory("armurdf2_moveit_config"),
        "config",
        "moveit.rviz",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": True},
        ],
    )

    # ──────────────────────────────────────────────
    # 组装 LaunchDescription
    # ──────────────────────────────────────────────
    return LaunchDescription(
        [set_gz_resource_path]
        + declared_arguments
        + [
            robot_state_publisher,
            clock_bridge,
            gz_sim,
            spawn_robot,
            load_controllers_after_spawn,
            load_arm_after_jsb,
            move_group,
            rviz_node,
        ]
    )
