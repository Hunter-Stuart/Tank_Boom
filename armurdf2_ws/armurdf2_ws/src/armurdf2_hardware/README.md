# armurdf2_hardware 使用指南

## 概述

`armurdf2_hardware` 是一个 Python 包，用于将真实的 ARMURDF2 机械臂与 ROS 2 的 `ros2_control` 框架集成。

## 包含的模块

### 1. `hardware_relay.py` - 硬件中继节点

**用途：** 简单的硬件通信中继，订阅 IK 解并发送给硬件。

**订阅话题：**
- `/ik_solver/joint_solution` - IK 计算的关节角度

**发布话题：**
- `/hardware/joint_states` - 硬件读取的实际关节状态

**启动方式：**
```bash
ros2 run armurdf2_hardware hardware_relay
```

**参数配置：**
```bash
ros2 run armurdf2_hardware hardware_relay \
  --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baud_rate:=115200 \
  -p read_frequency:=50.0
```

### 2. `hardware_interface.py` - ros2_control 集成节点

**用途：** 与 `ros2_control` 框架集成，提供 `FollowJointTrajectory` 动作服务。

**动作服务：**
- `/arm_controller/follow_joint_trajectory` - 接收轨迹命令

**发布话题：**
- `/joint_states` - 硬件读取的实际关节状态

**启动方式：**
```bash
ros2 run armurdf2_hardware hardware_interface
```

---

## 硬件通信实现

两个模块都包含了常见通信协议的示例代码（注释形式）。根据你的硬件，取消注释相应的代码段。

### 支持的协议

#### 1. 串口通信 (Serial)

**CSV 格式（推荐用于调试）：**
```python
# 发送：j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad\n
# 接收：j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad\n

# 在 _write_to_hardware() 中：
data = ','.join(f'{p:.6f}' for p in positions) + '\n'
self.hw.write(data.encode())

# 在 _read_from_hardware() 中：
line = self.hw.readline().decode().strip()
values = [float(v) for v in line.split(',')]
return values
```

**二进制格式（更高效）：**
```python
import struct

# 发送：[0xAA, 0xBB] + 6个float(24字节) + checksum
data = struct.pack('6f', *positions)
checksum = sum(data) & 0xFF
packet = b'\xAA\xBB' + data + bytes([checksum])
self.hw.write(packet)

# 接收：6个float(24字节)
raw = self.hw.read(24)
return list(struct.unpack('6f', raw))
```

#### 2. UDP 通信

```python
import socket
import struct

# 初始化（在 _connect_hardware() 中）：
self.hw = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
self.hw_addr = ('192.168.1.100', 8080)  # 硬件地址

# 发送：
data = struct.pack('6f', *positions)
self.hw.sendto(data, self.hw_addr)

# 接收：
data, _ = self.hw.recvfrom(24)
return list(struct.unpack('6f', data))
```

#### 3. CAN 通信

```python
import can
import struct

# 初始化（在 _connect_hardware() 中）：
self.hw = can.Bus(channel='can0', bustype='socketcan')

# 发送（每个关节一个 CAN 帧）：
for i, pos in enumerate(positions):
    data = struct.pack('f', pos)
    msg = can.Message(arbitration_id=0x100 + i, data=data)
    self.hw.send(msg)

# 接收：
for i in range(6):
    msg = self.hw.recv(timeout=0.1)
    positions[i] = struct.unpack('f', msg.data)[0]
```

---

## 集成到你的系统

### 方案 A: 使用 `hardware_relay.py`（推荐用于 IK 直接控制）

```bash
# 终端 1: 启动 MoveIt 服务
ros2 launch armurdf2_moveit_config move_group.launch.py

# 终端 2: 启动硬件中继
ros2 run armurdf2_hardware hardware_relay

# 终端 3: 启动 IK 求解器
ros2 run armurdf2_moveit_config ik_solver_only.py

# 终端 4: 启动 RViz 可视化
ros2 launch armurdf2_moveit_config moveit_rviz.launch.py

# 终端 5: 启动控制器
ros2 run armurdf2_moveit_config controller_to_ik.py
```

**数据流：**
```
VR Controller → controller_to_ik → ik_solver_only → hardware_relay → 真实硬件
                                                          ↓
                                                   /hardware/joint_states
```

### 方案 B: 使用 `hardware_interface.py`（与 ros2_control 集成）

```bash
# 终端 1: 启动 MoveIt 服务
ros2 launch armurdf2_moveit_config move_group.launch.py

# 终端 2: 启动硬件接口
ros2 run armurdf2_hardware hardware_interface

# 终端 3: 启动 RViz
ros2 launch armurdf2_moveit_config moveit_rviz.launch.py
```

**优点：** 与 MoveIt 的 `JointTrajectoryController` 无缝集成

---

## 实现步骤

### 1. 确定硬件通信协议

- 你的硬件通过什么协议通信？（Serial/UDP/CAN）
- 数据格式是什么？（CSV/Binary）
- 波特率/IP地址/CAN ID 是多少？

### 2. 修改 `_connect_hardware()`

取消注释对应协议的代码，填入实际参数。

### 3. 修改 `_write_to_hardware()`

实现发送命令的逻辑。

### 4. 修改 `_read_from_hardware()`

实现读取状态的逻辑。

### 5. 测试

```bash
# 测试硬件连接
ros2 run armurdf2_hardware hardware_relay --ros-args -p serial_port:=/dev/ttyUSB0

# 观察日志
ros2 topic echo /hardware/joint_states
```

---

## 常见问题

**Q: 如何测试硬件通信？**
A: 在 `_write_to_hardware()` 和 `_read_from_hardware()` 中添加日志输出，观察数据是否正确。

**Q: 硬件响应很慢怎么办？**
A: 增加 `read_frequency` 参数，或检查硬件的通信延迟。

**Q: 如何同时运行多个硬件接口？**
A: 为每个硬件创建一个独立的节点实例，使用不同的参数。

---

## 文件结构

```
armurdf2_hardware/
├── armurdf2_hardware/
│   ├── __init__.py
│   ├── hardware_relay.py          # 简单硬件中继
│   └── hardware_interface.py      # ros2_control 集成
├── setup.py
├── package.xml
└── README.md
```

---

## 许可证

MIT
