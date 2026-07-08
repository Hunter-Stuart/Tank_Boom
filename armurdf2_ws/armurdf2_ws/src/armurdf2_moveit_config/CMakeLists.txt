cmake_minimum_required(VERSION 3.22)
project(armurdf2_moveit_config)

find_package(ament_cmake REQUIRED)

ament_package()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

# Install Python scripts to lib directory for ros2 run
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts")
  install(
    PROGRAMS
    scripts/udp_unpacker.py
    scripts/target_pose_publisher.py
    scripts/actual_pose_monitor.py
    scripts/arm_ik_bridge.py
    scripts/controller_to_ik.py
    scripts/ik_execution_monitor.py
    scripts/ik_solver_only.py
    scripts/rviz_instant_display.py
    DESTINATION lib/${PROJECT_NAME})
endif()

# Note: Do NOT install scripts directory itself - only individual scripts above
