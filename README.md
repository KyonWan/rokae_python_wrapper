# Rokae Python SDK Wrapper

对 [Rokae 官方 Python SDK](官方链接) 的高级封装，提供更易用的接口和额外功能。

## 特性

- 🚀 简化的 API，比官方 SDK 更易用
- 🔄 实时控制循环封装
- 📡 高性能 ZMQ API 服务器（延迟 1-5ms，支持跨平台、跨网络）
- 🤖 支持多种控制模式（关节位置、笛卡尔位置、速度控制），支持低频控制
- 🔧 夹爪控制抽象层
- 📝 完整的类型提示
- ⚡ 更好的错误处理

## 安装

### 从 GitHub 安装

```bash
# 从 GitHub 安装
pip install git+https://github.com/your-org/rokae-python-wrapper.git

# 或作为开发模式安装
git clone https://github.com/your-org/rokae-python-wrapper.git
cd rokae-python-wrapper
pip install -e .
```

### 作为 Git Submodule（推荐用于项目集成）

```bash
# 在主项目中添加子模块
git submodule add https://github.com/your-org/rokae-python-wrapper.git path/to/rokae_python_wrapper
```

## 快速开始

### 使用服务器（直接控制）

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper.rokae_sdk.xCoreSDK_python import RtControllerMode
import numpy as np

# 创建服务器实例
server = RokaeServer(
    robot_ip="192.168.1.100",
    host_ip="192.168.1.1",
    joint_num=7,
    arm_side="right"
)

# 启动实时控制循环
server.start_realtime_loop(
    rt_control_mode=RtControllerMode.jointPosition,
    callback_mode="joint_pos"
)

# 设置目标关节位置（弧度）
target_joints = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
server.set_target_joint_pos(target_joints)

# 获取当前状态
print(f"当前关节位置: {server.joint_pos_feedback}")
print(f"当前笛卡尔位置: {server.cart_pos_feedback}")

# 停止控制循环
server.stop_realtime_loop()
```

### 使用 ZMQ 客户端（远程控制）

首先启动 ZMQ 服务器：

```bash
python -m rokae_python_wrapper.rokae_server \
    --robot_ip=192.168.1.100 \
    --host_ip=192.168.1.1 \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=linkerhand_v10
```

然后在另一个程序中使用客户端：

```python
from rokae_python_wrapper import RokaeZmqClient
import numpy as np

# 创建客户端（连接到运行中的服务器）
# TCP 模式（跨网络）: "tcp://192.168.1.100:5555"
# IPC 模式（本地，更快）: "ipc:///tmp/rokae_server_5555"
client = RokaeZmqClient(address="ipc:///tmp/rokae_server_5555")

# 启动实时控制
client.start_realtime_loop("joint_position", "joint_pos")

# 设置目标位置
client.set_target_joint_pos(np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]))

# 获取状态
state = client.get_state(["joint_pos_cmd", "gripper_pos"])
print(f"关节位置命令: {state['joint_pos_cmd']}")
print(f"夹爪位置: {state['gripper_pos']}")

# 控制夹爪
client.open_gripper()
client.close_gripper()

# 停止控制循环
client.stop_realtime_loop()
```

### 使用夹爪控制

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper import LinkerhandV10Server

# 创建服务器
server = RokaeServer(
    robot_ip="192.168.1.100",
    host_ip="192.168.1.1",
    joint_num=7
)

# 创建夹爪服务器
gripper = LinkerhandV10Server(
    rokae_robot=server.robot,
    ec=server.ec,
    arm_side="right"
)

# 控制夹爪
gripper.open()   # 打开
gripper.close()  # 关闭
```

## API 文档

### RokaeServer

主要的机器人服务器类，封装了官方 SDK 的控制功能。

#### 初始化

```python
server = RokaeServer(
    robot_ip: str,           # 机器人 IP 地址
    host_ip: str,            # 主机 IP 地址
    joint_num: Literal[6, 7], # 关节数量（6 或 7）
    arm_side: str = "right"  # 手臂侧，"left" 或 "right"
)
```

#### 主要方法

- `start_realtime_loop(rt_control_mode, callback_mode)` - 启动实时控制循环
- `stop_realtime_loop()` - 停止实时控制循环
- `set_target_joint_pos(joint_pos)` - 设置目标关节位置
- `set_target_cart_pos(cart_pos)` - 设置目标笛卡尔位置
- `set_target_cart_vel(cart_vel)` - 设置目标笛卡尔速度
- `reset_position()` - 重置到拖拽位姿

#### 状态属性

- `joint_pos_feedback` - 当前关节位置（弧度）
- `joint_pos_cmd` - 关节位置命令（弧度）
- `joint_vel_feedback` - 当前关节速度（弧度/秒）
- `cart_pos_feedback` - 当前笛卡尔位置 [x, y, z, rx, ry, rz]
- `cart_vel_feedback` - 当前笛卡尔速度
- `ext_wrench` - 外部力和力矩
- `psi` - 臂角（仅7轴机器人）

### RokaeZmqClient

ZMQ API 客户端，用于远程控制机器人。提供高性能通信（延迟 1-5ms）。

#### 初始化

```python
client = RokaeZmqClient(
    address: str = "tcp://127.0.0.1:5555",  # 服务器地址
    timeout: float = 1.0                   # 请求超时（秒）
)
```

#### 地址格式

- **TCP 模式**（跨网络）: `"tcp://192.168.1.100:5555"`
- **IPC 模式**（本地，更快，Unix/Linux only）: `"ipc:///tmp/rokae_server_5555"`

#### 主要方法

- `start_realtime_loop(rt_control_mode, callback_mode)` - 启动实时控制
- `stop_realtime_loop()` - 停止实时控制
- `is_in_realtime_loop()` - 检查是否在控制循环中
- `set_target_joint_pos(joint_pos)` - 设置目标关节位置
- `set_target_cart_pos(cart_pos)` - 设置目标笛卡尔位置
- `set_target_cart_vel(cart_vel)` - 设置目标笛卡尔速度
- `get_state(quantities)` - 获取机器人状态
- `send_action_and_get_state(...)` - 一次性发送动作并获取状态（最快）
- `open_gripper()` - 打开夹爪
- `close_gripper()` - 关闭夹爪
- `reset_position()` - 重置位置

## 控制模式

### 实时控制模式（rt_control_mode）

- `jointPosition` - 关节位置控制
- `jointImpedance` - 关节阻抗控制
- `cartesianPosition` - 笛卡尔位置控制
- `cartesianImpedance` - 笛卡尔阻抗控制

### 回调模式（callback_mode）

- `joint_pos` - 关节位置回调
- `cart_pos` - 笛卡尔位置回调
- `cart_vel` - 笛卡尔速度回调

## 与官方 SDK 的区别

| 特性 | 官方 Python SDK | 本封装 |
|------|----------------|--------|
| 基础控制 | ✅ | ✅ |
| ZMQ API | ❌ | ✅ |
| 类型提示 | 部分 | ✅ 完整 |
| 夹爪抽象 | ❌ | ✅ |
| 错误处理 | 基础 | ✅ 增强 |
| 文档 | 基础 | ✅ 完整 |
| 速度饱和 | ❌ | ✅ |
| 工具坐标系支持 | ❌ | ✅ |
| 跨平台支持 | ✅ | ✅ |
| 跨网络支持 | ❌ | ✅ (TCP模式) |

## 项目结构

```
rokae_python_wrapper/
├── rokae_server.py          # 机器人服务器（核心类）
├── rokae_zmq_server.py      # ZMQ API 服务器
├── rokae_zmq_client.py      # ZMQ API 客户端
├── grippers/                 # 夹爪模块
│   ├── gripper_server.py     # 夹爪服务器基类
│   ├── linkerhand_v10_server.py # 灵心巧手 V10 夹爪
│   └── dahuan_gripper_server.py  # 大寰夹爪
├── rokae_sdk/                # 官方 SDK（或引用）
│   └── xCoreSDK_python/
├── scripts/                  # 启动脚本
│   ├── start_bi_rokae_servers.sh    # 启动双臂服务器（Linux/macOS）
│   ├── start_rokae_left_server.sh   # 启动左臂服务器（Linux/macOS）
│   └── start_rokae_right_server.sh  # 启动右臂服务器（Linux/macOS）
├── test/                     # 测试文件
└── __init__.py              # 包初始化
```

## 命令行工具

### 启动 ZMQ 服务器

#### 方法一：使用启动脚本（推荐）

我们提供了便捷的启动脚本，位于 `scripts/` 目录：

**单臂服务器：**
```bash
# Linux/macOS
chmod +x scripts/start_rokae_left_server.sh
./scripts/start_rokae_left_server.sh
```

**双臂服务器（同时启动左右两个服务器）：**
```bash
# Linux/macOS
chmod +x scripts/start_bi_rokae_servers.sh
./scripts/start_bi_rokae_servers.sh
```

**注意：** 启动脚本中的 IP 地址和端口需要根据实际情况修改。

#### 方法二：直接使用命令行

```bash
python -m rokae_python_wrapper.rokae_server \
    --robot_ip=192.168.1.100 \
    --host_ip=192.168.1.1 \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=linkerhand_v10
```

#### 参数说明

- `--robot_ip`: 机器人 IP 地址（必需）
- `--host_ip`: 主机 IP 地址（必需）
- `--zmq_port`: ZMQ 服务器端口（默认 5555，左臂用 5555，右臂用 5556）
- `--zmq_transport`: ZMQ 传输协议
  - `tcp` - TCP 模式（跨网络，所有平台支持）
  - `ipc` - IPC 模式（本地，更快，仅 Unix/Linux）
- `--joint_num`: 关节数量，6 或 7（默认 7）
- `--end_effector`: 末端执行器类型
  - `linkerhand_v10` - 灵心巧手 V10
  - `dahuan_gripper` - 大寰夹爪
  - `none` - 无末端执行器

## 示例

### 示例 1：基本关节控制

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper.rokae_sdk.xCoreSDK_python import RtControllerMode
import numpy as np
import time

server = RokaeServer("192.168.1.100", "192.168.1.1", 7)
server.start_realtime_loop(RtControllerMode.jointPosition, "joint_pos")

# 移动到目标位置
target = np.array([0.5, 0.3, -0.5, 1.0, 0.5, -0.3, 0.0])
server.set_target_joint_pos(target)

time.sleep(2)

# 获取当前位置
print(f"当前位置: {server.joint_pos_feedback}")

server.stop_realtime_loop()
```

### 示例 2：笛卡尔速度控制

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper.rokae_sdk.xCoreSDK_python import RtControllerMode
import numpy as np
import time

server = RokaeServer("192.168.1.100", "192.168.1.1", 7)
server.start_realtime_loop(RtControllerMode.cartesianImpedance, "cart_vel")

# 设置速度命令 [vx, vy, vz, wx, wy, wz]
vel_cmd = np.array([0.01, 0.0, 0.0, 0.0, 0.0, 0.1])  # 向前移动并旋转
server.set_target_cart_vel(vel_cmd)

time.sleep(1)

# 停止运动
server.set_target_cart_vel(np.zeros(6))
time.sleep(0.5)

server.stop_realtime_loop()
```

### 示例 3：双臂控制

```python
from rokae_python_wrapper import RokaeZmqClient
import numpy as np

# 创建左右臂客户端
# IPC 模式（本地，更快）
left_client = RokaeZmqClient("ipc:///tmp/rokae_server_5555")
right_client = RokaeZmqClient("ipc:///tmp/rokae_server_5556")

# 或 TCP 模式（跨网络）
# left_client = RokaeZmqClient("tcp://192.168.1.100:5555")
# right_client = RokaeZmqClient("tcp://192.168.1.100:5556")

# 启动控制
left_client.start_realtime_loop("joint_position", "joint_pos")
right_client.start_realtime_loop("joint_position", "joint_pos")

# 同步控制
left_joints = np.array([0.5, 0.3, -0.5, 1.0, 0.5, -0.3, 0.0])
right_joints = np.array([-0.5, 0.3, 0.5, -1.0, 0.5, 0.3, 0.0])

left_client.set_target_joint_pos(left_joints)
right_client.set_target_joint_pos(right_joints)
```

## 故障排除

### 常见问题

1. **连接失败**
   - 检查机器人 IP 和主机 IP 是否正确
   - 确保网络连接正常
   - 检查防火墙设置

2. **ZMQ 连接超时**
   - 确保服务器正在运行
   - 检查地址和端口是否正确
   - TCP 模式：确保网络连接正常，防火墙允许端口
   - IPC 模式：确保在同一台机器上运行
   - 增加客户端超时时间：`RokaeZmqClient(address="...", timeout=5.0)`

3. **控制不响应**
   - 确保已启动实时控制循环
   - 检查控制模式和回调模式是否匹配
   - 查看服务器日志

## 许可证

MIT License

## 贡献

欢迎提交 Issue 和 Pull Request！

## 相关项目

- [LeRobot with Rokae](https://github.com/your-org/lerobot-robot-rokae) - LeRobot 框架的 Rokae 机器人集成