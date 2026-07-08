# arm_ik_bridge 使用指南

## 概述

`arm_ik_bridge` 是一个 ROS 2 节点，用于：
- 接收目标末端执行器位姿（xyz 位置 + 四元数方向）
- 使用 MoveIt 2 IK 求解器计算无碰撞的关节角度
- 发布求解的关节角度和目标速度
- 通过 RViz 可视化机械臂运动

## 快速开始

### 1. 启动完整系统（包括 RViz）

```bash
ros2 launch armurdf2_moveit_config arm_ik_bridge.launch.py
```

这个命令会：
- 启动 `robot_state_publisher`（发布机械臂描述）
- 启动 `move_group`（MoveIt 运动规划）
- 启动 `RViz`（可视化）
- 启动 `arm_ik_bridge` 节点

### 2. 在另一个终端发送目标位姿

```bash
ros2 run armurdf2_moveit_config test_arm_ik_bridge.py
```

或者手动发送目标位姿：

```bash
ros2 topic pub /arm_ik_bridge/target_pose geometry_msgs/PoseStamped \
  "header: {frame_id: 'base_link'} \
   pose: {position: {x: 0.3, y: 0.2, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}"
```

## 话题接口

### 订阅话题

**`/arm_ik_bridge/target_pose`** (geometry_msgs/PoseStamped)
- 目标末端执行器位姿
- 格式：
  ```
  header:
    frame_id: 'base_link'
  pose:
    position: {x, y, z}
    orientation: {x, y, z, w}  # 四元数
  ```

### 发布话题

**`/arm_ik_bridge/actual_pose`** (geometry_msgs/PoseStamped)
- 当前末端执行器实际位姿（通过正向运动学计算）
- 发布频率：10 Hz
- 格式与目标位姿相同

**`/arm_ik_bridge/joint_solution`** (sensor_msgs/JointState)
- 求解的关节角度和目标速度
- 包含字段：
  - `name`: 关节名称 ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
  - `position`: 关节角度（弧度）
  - `velocity`: 目标速度（rad/s）

## 自定义话题名称

可以通过启动参数自定义话题名称：

```bash
ros2 launch armurdf2_moveit_config arm_ik_bridge.launch.py \
  target_pose_topic:=/custom/target_pose \
  actual_pose_topic:=/custom/actual_pose \
  joint_solution_topic:=/custom/joint_solution
```

## 工作原理

### IK 求解流程

1. **接收目标位姿**：订阅 `/arm_ik_bridge/target_pose`
2. **调用 MoveIt IK 服务**：使用 `/compute_ik` 服务求解关节角度
   - 自动检查碰撞（`avoid_collisions=True`）
   - 使用当前关节状态作为初始猜测
   - 超时时间：5 秒
3. **估算目标速度**：根据关节角度变化量分配速度
   - 所有关节同时到达目标（比例分配）
   - 最大速度：2.0 rad/s（来自 `joint_limits.yaml`）
4. **发布关节解**：发布到 `/arm_ik_bridge/joint_solution`
5. **驱动 RViz 可视化**：通过 `/move_action` 执行轨迹
6. **发布实际位姿**：每 100ms 通过 `/compute_fk` 计算并发布实际末端位姿

### 速度估算算法

```python
# 计算关节角度变化量
deltas = [abs(target[i] - current[i]) for i in range(6)]
max_delta = max(deltas)

# 比例分配速度（所有关节同时到达）
for i in range(6):
    ratio = deltas[i] / max_delta
    velocity[i] = max_velocity * 0.5 * ratio
```

## 监控和调试

### 查看订阅的目标位姿

```bash
ros2 topic echo /arm_ik_bridge/target_pose
```

### 查看发布的关节解

```bash
ros2 topic echo /arm_ik_bridge/joint_solution
```

### 查看实际末端位姿

```bash
ros2 topic echo /arm_ik_bridge/actual_pose
```

### 查看节点日志

```bash
ros2 node info /arm_ik_bridge
```

## 常见问题

### Q: IK 求解失败怎么办？
A: 检查目标位姿是否在机械臂的工作空间内。可以尝试：
- 调整目标位置（x, y, z）
- 检查是否存在碰撞
- 查看 RViz 中的规划场景

### Q: 关节速度太快或太慢？
A: 修改 `joint_limits.yaml` 中的 `max_velocity` 值，或在 `arm_ik_bridge.py` 中调整速度缩放因子（当前为 0.5）。

### Q: 如何改变 IK 求解的超时时间？
A: 编辑 `arm_ik_bridge.py` 中的 `_solve_ik_async()` 方法，修改 `req.timeout.sec = 5`。

### Q: 如何禁用碰撞检查？
A: 编辑 `arm_ik_bridge.py` 中的 `_solve_ik_async()` 方法，将 `req.avoid_collisions = False`。

## 文件位置

- **节点脚本**：`/home/hanegi/armurdf2_ws/src/armurdf2_moveit_config/scripts/arm_ik_bridge.py`
- **启动文件**：`/home/hanegi/armurdf2_ws/src/armurdf2_moveit_config/launch/arm_ik_bridge.launch.py`
- **测试脚本**：`/home/hanegi/armurdf2_ws/src/armurdf2_moveit_config/scripts/test_arm_ik_bridge.py`
- **关节限制**：`/home/hanegi/armurdf2_ws/src/armurdf2_moveit_config/config/joint_limits.yaml`

## 技术细节

### 使用的 MoveIt 服务

- **`/compute_ik`** (moveit_msgs/GetPositionIK)
  - 求解逆运动学
  - 输入：目标末端位姿、当前关节状态、规划组名称
  - 输出：关节角度、错误代码

- **`/compute_fk`** (moveit_msgs/GetPositionFK)
  - 计算正向运动学
  - 输入：关节角度
  - 输出：末端执行器位姿

### 使用的 MoveIt Action

- **`/move_action`** (moveit_msgs/MoveGroup)
  - 执行运动规划和控制
  - 用于在 RViz 中可视化机械臂运动

### 关键参数

| 参数 | 值 | 说明 |
|------|-----|------|
| JOINT_NAMES | ['j1', 'j2', 'j3', 'j4', 'j5', 'j6'] | 关节名称 |
| PLANNING_GROUP | 'arm' | MoveIt 规划组 |
| END_EFFECTOR_LINK | 'link6' | 末端执行器链接 |
| BASE_FRAME | 'base_link' | 基础坐标系 |
| IK_TIMEOUT | 5.0 秒 | IK 求解超时 |
| FK_PUBLISH_RATE | 10 Hz | 实际位姿发布频率 |
| VELOCITY_SCALE | 0.5 | 速度缩放因子（相对于最大速度） |

## 架构设计

### 异步设计

节点使用 `MultiThreadedExecutor` 和独立的回调组来避免死锁：

```
┌─────────────────────────────────────────┐
│     MultiThreadedExecutor (4 threads)   │
├─────────────────────────────────────────┤
│ ┌──────────────┐  ┌──────────────┐     │
│ │ Services CB  │  │ Actions CB   │     │
│ │ (IK, FK)     │  │ (MoveGroup)  │     │
│ └──────────────┘  └──────────────┘     │
│ ┌──────────────┐  ┌──────────────┐     │
│ │ Subscriptions│  │ Timers       │     │
│ │ (target pose)│  │ (FK publish) │     │
│ └──────────────┘  └──────────────┘     │
└─────────────────────────────────────────┘
```

每个回调组在独立的线程中运行，防止一个慢速操作阻塞其他操作。

## 性能指标

- **IK 求解时间**：< 5 秒（超时时间）
- **FK 发布频率**：10 Hz（100ms 周期）
- **目标位姿处理延迟**：< 100ms（取决于 IK 求解时间）
- **并发处理**：支持多个回调同时执行

## 许可证

BSD-3-Clause
