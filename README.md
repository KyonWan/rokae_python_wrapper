# Rokae Python SDK Wrapper

对 Rokae 官方 Python SDK 的高级封装，提供更易用的接口和 ZMQ 远程控制功能。

## 特性

- 🚀 简化的 API，比官方 SDK 更易用
- 📡 高性能 ZMQ API（延迟 1-5ms，支持 TCP/IPC）
- 🤖 支持多种控制模式（关节位置、笛卡尔位置/速度、阻抗控制）
- 🔧 夹爪控制抽象层

## 安装

### 方式一：直接克隆使用

```bash
git clone git@gitlab.i.rokae.com:embodied_ai_group/rokae_python_wrapper.git
cd rokae_python_wrapper
pip install -e .
```

### 方式二：作为 Git 子模块（推荐用于项目集成）

在你的主项目中添加子模块：

```bash
git submodule add git@gitlab.i.rokae.com:embodied_ai_group/rokae_python_wrapper.git rokae_python_wrapper
cd rokae_python_wrapper
pip install -e .
```

`pip install -e .` 会安装 `pyproject.toml` 中的依赖。若使用 **7 轴 Pink 逆解**（`rokae_kinematics/pink_ik_solver.py`），需 **PyPI 包 `pin-pink`**（提供 `import pink`；勿与同名 `pink` 包混淆）以及 **`qpsolvers[open_source_solvers]`**。

### `rokae_kinematics` 模块（独立可用，不依赖 LeRobot）

| 模块 | 职责 |
|------|------|
| `transform_utils` | 齐次变换、pose ↔ 4×4 矩阵 |
| `cartesian_frames` | 工具链、end@ref twist → flange@base、法兰积分 |
| `urdf_presets` | 按 `robotInfo.type` 在 `rokae_urdf/` 自动匹配 URDF 与末端 link |
| `pink_ik_solver` | Pink 7 轴 IK（含低层 `IKState`/`step_and_get` 与 `Pink7AxisIkSolver`） |
| `cartesian_ik_solver` | `XCoreModel6IkSolver`、`Pink7AxisIkSolver`、`create_cartesian_ik_solver`（推荐） |
| `rokae_ik_solver` | xCoreSDK `model.getJointPos` 6 轴逆解封装（flange@base，不设置 TCP） |
| `action_fields` | Rokae 观测/动作 dict 键读写（`joint_pos*`、`cart_pos*` 等） |
| `rokae_urdf/` | 内置 AR5-5 机型 URDF |

7 轴 Pink 逆解的 URDF 不再由上层配置路径；连接机器人后通过 `get_robot_info()["type"]` 解析：

```python
from rokae_python_wrapper.rokae_kinematics import resolve_arm_kinematics, list_available_urdf_models

print(list_available_urdf_models())
urdf_path, ee_frame = resolve_arm_kinematics("AR5-5_07L-W4C4A2")

from rokae_python_wrapper.rokae_kinematics import create_cartesian_ik_solver

solver = create_cartesian_ik_solver(
    7,
    robot_type="AR5-5_07L-W4C4A2",
)
# q, ok = solver.solve(T_flan_in_base, q_current, dt)
```

6 轴 SpaceMouse / 录制链路使用 xCoreSDK model 逆解，需要传入机器人 IP 初始化 model：

```python
solver = create_cartesian_ik_solver(
    6,
    robot_ip="192.168.2.180",
)
```

## 快速开始

### 1. 启动服务器

> ⚠️ 注意：服务器启动后，会自动运动到`--q_drag`指定关节角度，务必确保设置正确，无碰撞风险。

> ⚠️ 注意：`--q_drag`、`--robot_ip`、`--host_ip`、`--gripper_slave_addr`（夹爪脚本用）等参数都需要与你的硬件实际配置匹配，否则可能导致启动异常或机器人动作异常。建议仅在充分了解参数含义后再修改和启动服务器。

> ⚠️ **工具信息设置（强烈建议只用命令行参数）**  
> 如果使用自定义工具（如夹爪、末端执行器等），有两种方式配置工具参数：  
> 1）**推荐方式（面向普通用户）**：启动 `rokae_zmq_server` 时，通过命令行参数显式传入：`--tool_mass`、`--tool_cog`、`--tool_inertia`、`--tool_end_pos`、`--tool_ref_pos`。其中：  
>    - `tool_mass` 单位为 kg  
>    - `tool_cog` 为质心，单位为 mm（例如 `"0.0,0.0,50.0"` 表示 z 方向 50mm）  
>    - `tool_inertia` 单位为 kg·mm²（例如 `"1000000.0,1000000.0,1000000.0"`）  
>    - `tool_end_pos` / `tool_ref_pos` 采用 `[x,y,z,rx,ry,rz]`，其中 `x,y,z` 单位为 mm，`rx,ry,rz` 单位为 degree  
>    服务器内部会自动将这些值转换为 SI 制（m、kg·m²、rad）供 `RokaeServer` 使用。  
> 2）**高级方式（仅面向开发者 / 维护者，不建议普通用户直接修改）**：如果未传这些参数，则会回退到 `rokae_server.py` 中 `RokaeServer` 类的工具信息常量（`TOOL_MASS`、`TOOL_CENTER_OF_MASS`、`TOOL_INERTIA_TENSOR`、`TOOL_END_POS`、`TOOL_REF_POS` 等）。  
>    这些常量的单位全部为 **SI 单位**：`TOOL_CENTER_OF_MASS` 以米为单位，`TOOL_INERTIA_TENSOR` 以 kg·m² 为单位，`TOOL_END_POS` / `TOOL_REF_POS` 中的位置部分为米、姿态部分为弧度。  
>    **请不要将 CLI 使用的 mm / degree 数值直接抄到这些常量里，否则会导致工具参数放大 1000 倍或角度错误。** 普通用户如需调整工具参数，建议始终通过命令行 `--tool_*` 方式完成。

```bash
# 编辑 scripts/start_rokae_left_server.sh，修改其中的 --robot_ip、--host_ip、--zmq_port、--zmq_transport、--q_drag、END_EFFECTOR 等参数为你的配置
vim scripts/start_rokae_left_server.sh
# 或用其他文本编辑器打开上述脚本

# 编辑好参数后，启动服务器
./scripts/start_rokae_left_server.sh
```

**夹爪仅支持独立进程**：使用夹爪时，**必须**先启动 rokae_gripper_server，再启动 rokae_zmq_server 并传入 `--gripper_address`。启动脚本会自动完成此流程。主进程通过 ZMQ 转发 open/close 命令，不等待 Modbus 完成。`get_state` 返回的 `gripper_pos` 为命令状态（主进程记录），不依赖夹爪进程反馈。

如需直接命令行手动启动，参考如下（参数同样请根据你的实际情况调整）：

```bash
# 使用夹爪时，先启动夹爪进程（另开终端）：
python -m rokae_python_wrapper.rokae_gripper_server \
  --robot_ip=<你的机器人IP> --joint_num=7 \
  --end_effector=linkerhand_v10 --gripper_port=5557 --gripper_slave_addr=0x28

# 再启动主服务器，传入 --gripper_address（Windows 下用 tcp://127.0.0.1:5557）：
python -m rokae_python_wrapper.rokae_zmq_server \
  --robot_ip=<你的机器人IP> \
  --host_ip=<你的主机IP> \
  --zmq_port=5555 \
  --zmq_transport=ipc \
  --joint_num=7 \
  --q_drag="-70,34,-64,105,50,0,-10" \
  --gripper_address=ipc:///tmp/rokae_gripper_5557 \
  --tool_mass=0.5 \
  --tool_cog="0.0,0.0,50.0" \
  --tool_inertia="1000000.0,1000000.0,1000000.0" \
  --tool_end_pos="0.0,0.0,200.0,0.0,0.0,0.0" \
  --tool_ref_pos="0.0,0.0,0.0,0.0,0.0,0.0"
```


### 2. 使用客户端控制（含插值时间）

```python
from rokae_python_wrapper import RokaeZmqClient
import numpy as np

# 创建客户端
# IPC 模式（本地，更快）: "ipc:///tmp/rokae_server_5555"
# TCP 模式（跨网络）: "tcp://192.168.1.100:5555"
client = RokaeZmqClient("ipc:///tmp/rokae_server_5555")

# 启动实时控制（例如以 30 FPS 进行数据采集）
fps = 30
control_period = 1.0 / fps
client.start_realtime_loop("joint_position", "joint_pos")

# 设置目标位置，并指定插值时间为控制周期
client.set_target_joint_pos(
    np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]),
    interpolate_time=control_period,
)

# 获取状态
state = client.get_state(["joint_pos_cmd", "gripper_pos"])
print(f"关节位置: {state['joint_pos_cmd']}")

# 停止控制
client.stop_realtime_loop()
```

### 3. 直接使用服务器（无需 ZMQ）

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper.rokae_sdk.xCoreSDK_python import RtControllerMode
import numpy as np

server = RokaeServer(
    robot_ip="192.168.1.100",
    host_ip="192.168.1.1",
    joint_num=7,
    q_drag=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
)

server.start_realtime_loop(RtControllerMode.jointPosition, "joint_pos")
server.set_target_joint_pos(np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]))
server.stop_realtime_loop()
```

> ⚠️ **重要：工具信息设置**
> 
> 如果使用自定义工具（如夹爪、末端执行器等），需要在代码中设置正确的工具信息。在 `rokae_server.py` 中修改 `RokaeServer` 类的类常量：
> 
> ```python
> # 在 rokae_server.py 中修改这些常量
> class RokaeServer:
>     TOOL_MASS: float = 0.5  # 工具质量（kg）
>     TOOL_CENTER_OF_MASS: np.ndarray = np.array([0.0, 0.0, 0.05], dtype=np.float64)  # 工具质心（m）
>     TOOL_INERTIA_TENSOR: np.ndarray = np.array([0.001, 0.001, 0.001], dtype=np.float64)  # 工具惯性张量
>     TOOL_END_POS: np.ndarray = np.array([0.0, 0.0, 0.2, 0.0, 0.0, 0.0], dtype=np.float64)  # 工具末端位置 [x, y, z, rx, ry, rz]（m, rad）
>     TOOL_REF_POS: np.ndarray = np.zeros(6, dtype=np.float64)  # 工具参考位置
> ```
> 
> 工具信息设置不正确可能导致位置控制偏差、动力学计算错误等问题。

## API 参考

### RokaeZmqClient

ZMQ 客户端，用于远程控制机器人。

```python
client = RokaeZmqClient(
    address: str = "tcp://127.0.0.1:5555",  # 服务器地址
    timeout: float = 1.0                    # 请求超时（秒）
)
```

**主要方法：**

- `start_realtime_loop(rt_control_mode, callback_mode)` - 启动实时控制
- `stop_realtime_loop()` - 停止实时控制
- `set_target_joint_pos(joint_pos, interpolate_time)` - 设置目标关节位置；`interpolate_time` 为插值总时间（秒），数据采集时应设置为 `1.0 / fps`
- `set_target_cart_pos(cart_pos, interpolate_time)` - 设置目标笛卡尔位置；`interpolate_time` 为插值总时间（秒），数据采集时应设置为 `1.0 / fps`
- `set_target_cart_vel(cart_vel)` - 设置目标笛卡尔速度（速度控制不使用插值时间）
- `get_state(quantities)` - 获取状态（如 `["joint_pos_cmd", "gripper_pos"]`）
- `send_action_and_get_state(..., interpolate_time)` - 批量操作（一次 RPC 完成 set_target + get_state，最快）；当 `action_type` 为 `"joint_pos"` 或 `"cart_pos"` 时，`interpolate_time` 应设置为 `1.0 / fps` 以匹配数据采集频率；`"cart_vel"` 时该参数会被忽略
- `open_gripper()` / `close_gripper()` - 控制夹爪
- `reset_position(timeout_seconds=30.0)` - 重置到拖拽位姿

### RokaeServer

机器人服务器类，封装官方 SDK。

```python
server = RokaeServer(
    robot_ip: str,              # 机器人 IP
    host_ip: str,               # 主机 IP
    joint_num: Literal[6, 7],   # 关节数量
    q_drag: np.ndarray          # 拖拽位姿（弧度）
)
```

**主要方法：**

- `start_realtime_loop(rt_control_mode, callback_mode)` - 启动实时控制循环
- `stop_realtime_loop()` - 停止实时控制循环
- `set_target_joint_pos(joint_pos, interpolate_time)` - 设置目标关节位置，内部根据 `interpolate_time` 计算插补次数
- `set_target_cart_pos(cart_pos, interpolate_time)` - 设置目标笛卡尔位置，内部根据 `interpolate_time` 计算插补次数
- `set_target_cart_vel(cart_vel)` - 设置目标笛卡尔速度（速度控制不使用插值时间）
- `reset_position()` - 重置到拖拽位姿

**状态属性：**

- `joint_pos_feedback` / `joint_pos_cmd` - 关节位置（反馈/命令）
- `cart_pos_feedback` / `cart_pos_cmd` - 笛卡尔位置（反馈/命令）
- `cart_vel_feedback` - 笛卡尔速度
- `ext_wrench` - 外部力和力矩

## 控制模式

**实时控制模式（rt_control_mode）：**

- `jointPosition` - 关节位置控制
- `jointImpedance` - 关节阻抗控制
- `cartesianPosition` - 笛卡尔位置控制
- `cartesianImpedance` - 笛卡尔阻抗控制

**回调模式（callback_mode）：**

- `joint_pos` - 关节位置回调
- `cart_pos` - 笛卡尔位置回调
- `cart_vel` - 笛卡尔速度回调

## 命令行参数

启动服务器时的参数：

- `--robot_ip` - 机器人 IP 地址（必需）
- `--host_ip` - 主机 IP 地址（必需）
- `--zmq_port` - ZMQ 端口（默认 5555，右臂用 5556）
- `--zmq_transport` - 传输协议：`tcp`（跨网络）或 `ipc`（本地，更快，仅 Unix/Linux）
- `--joint_num` - 关节数量：6 或 7（默认 7）
- `--gripper_address` - 夹爪独立进程的 ZMQ 地址。Unix/Linux 用 `ipc:///tmp/rokae_gripper_5557`；Windows 用 `tcp://127.0.0.1:5557`。使用夹爪时**必须**提供，需先启动 rokae_gripper_server

## 故障排除

**ZMQ 连接失败：**

- 确保服务器正在运行
- 检查地址和端口是否正确
- IPC 模式：确保在同一台机器上运行
- TCP 模式：检查防火墙设置

**控制不响应：**

- 确保已调用 `start_realtime_loop()`
- 检查控制模式和回调模式是否匹配
- 查看服务器日志
- 确保输入指令未超出机器人运动范围

**Linux 权限问题（HID 设备）：**

```bash
# 安装 HID API 库
sudo apt-get install libhidapi-dev libhidapi-hidraw0

# 配置 udev 规则（可选）
echo 'KERNEL=="hidraw*", SUBSYSTEM=="hidraw", MODE="0664", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/99-hidraw-permissions.rules
sudo usermod -aG plugdev $USER
newgrp plugdev
```

## 许可证

MIT License