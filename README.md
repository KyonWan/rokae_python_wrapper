# Rokae Python SDK Wrapper

Rokae 官方 Python SDK 的工程化封装，提供：
- `RokaeServer`：本机直接控制；
- `RokaeZmqClient`：通过 ZMQ 远程控制；
- `rokae_kinematics`：与运动学/IK 相关的通用模块。

## 克隆与 Git LFS

本仓库的 Rokae SDK 原生库（`src/rokae_python_wrapper/rokae_sdk/Release/**/*.so`）使用 **Git LFS**。仓库内提交的是指针，真实二进制在 LFS 存储。

```bash
# 一次性（每台机器）
sudo apt-get install -y git-lfs   # 按需
git lfs install

# 克隆本仓库后
git clone <本仓库 URL>
cd rokae_python_wrapper
git lfs pull

# 日常 git pull 之后若 .so 无法加载或只有指针文本
git lfs pull
```

验证：`git lfs ls-files` 应列出各版本 `.so`；`git show HEAD:src/.../xxx.so` 开头应为 `version https://git-lfs.github.com/spec/v1`。

作为 `lerobot_rokae` 子模块时，在**本子模块目录**执行上述 `git lfs pull`（父仓库 `git pull` 不会代替拉取 LFS 对象）。

## 安装

在本仓库根目录执行：

```bash
pip install -e .
```

## 快速开始

### 1) 启动服务（推荐入口）

```bash
# 单臂
./scripts/rokae_run.sh --config config/server/single.example.yaml

# 双臂
./scripts/rokae_run.sh --config config/server/dual.example.yaml
```

YAML 配置使用结构化字段；向底层 CLI 启动服务时会自动转换为逗号分隔参数。例如：

```yaml
reset_joint_pos: [-10.0, 55.5, -40.0, 90.0, 30.0, 0.0, 0.0]  # degree
tool_cog: [0, 0, 0]                                  # mm
tool_ref_pos: [0, 0, 0, 0, 0, 0]                     # mm, degree
tool_end_pos: [0, 0, 0, 0, 0, 0]                     # mm, degree

end_effector:
  type: "none"  # "none", "linkerhand_v10", or "dahuan_gripper"
```

使用夹爪时，在 `end_effector` 中配置类型、端口、绑核和夹爪参数：

```yaml
end_effector:
  type: "linkerhand_v10"
  port: 5558
  cpu: "8"
  slave_addr: "0x27"
  open_angles: [170, 120, 230, 230, 230, 230, 128, 128, 128, 60]
  close_angles: [120, 120, 90, 90, 90, 230, 128, 128, 128, 60]
```

### 2) 客户端控制示例

```python
from rokae_python_wrapper import RokaeZmqClient
import numpy as np

fps = 30
dt = 1.0 / fps

client = RokaeZmqClient("ipc:///tmp/rokae_server_5555")
client.start_realtime_loop("joint_position", "joint_pos")
client.set_target_joint_pos(np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]), interpolate_time=dt)
state = client.get_state(["joint_pos_cmd", "gripper_pos"])
client.stop_realtime_loop()
```

### 3) 直接使用 `RokaeServer`（不走 ZMQ）

```python
from rokae_python_wrapper import RokaeServer
from rokae_python_wrapper.rokae_sdk.xCoreSDK_python import RtControllerMode
import numpy as np

server = RokaeServer(
    robot_ip="192.168.1.100",
    host_ip="192.168.1.1",
    joint_num=7,
    reset_joint_pos=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
)
dt = 1.0 / 30.0
server.start_realtime_loop(RtControllerMode.jointPosition, "joint_pos")
server.set_target_joint_pos(
    np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]),
    interpolate_time=dt,
)
server.stop_realtime_loop()
```

## 关键注意事项

- 调用 `reset_position`（或等效 reset 接口）时，机器人会运动到 `reset_joint_pos`，参数必须确认无碰撞风险。
- `robot_ip`、`host_ip`、`joint_num`、`reset_joint_pos` 和 `end_effector`（夹爪场景）必须和现场硬件一致。
- 工具参数优先通过 YAML 或命令行 `--tool_*` 传入，不建议直接改代码常量。
- YAML / CLI 中的 `reset_joint_pos` 单位是 degree；程序内部会自动转 rad。
- YAML / CLI 中的 `tool_cog` 单位是 mm，`tool_inertia` 单位是 kg·mm²，`tool_end_pos/tool_ref_pos` 的位移是 mm、姿态是 degree；程序内部会自动转 SI 单位。
- 如果你必须改 `RokaeServer` 里的 `TOOL_*` 常量，注意这些常量使用 SI（m、kg·m²、rad），不要直接照抄命令行数值。
- 使用 YAML launcher 时，夹爪服务会根据 `end_effector` 自动启动；手动直接调用 `rokae_zmq_server` 时，才需要先启动夹爪服务并传入 `--gripper_address`。

## 常用参数（`rokae_zmq_server`）

- `--robot_ip`：机器人 IP（必需）
- `--host_ip`：主机 IP（必需）
- `--joint_num`：关节数（6 或 7）
- `--zmq_port`：ZMQ 端口（默认 5555）
- `--zmq_transport`：`tcp` 或 `ipc`
- `--reset_joint_pos`：`reset_position` 时回到的关节位置（degree，逗号分隔）
- `--gripper_address`：夹爪服务地址（使用夹爪时必需）

## 故障排查

**ZMQ 连不上**
- 确认服务已启动。
- 确认地址、端口、传输协议一致。
- 使用 `ipc` 时，客户端和服务端必须在同一台机器。

**控制没反应**
- 先调用 `start_realtime_loop()` 再下发动作。
- 控制模式和回调模式需匹配。
- 检查目标值是否超机器人可达范围。

**Linux HID 权限问题（SpaceMouse）**
```bash
sudo apt-get install -y libhidapi-dev libhidapi-hidraw0
echo 'KERNEL=="hidraw*", SUBSYSTEM=="hidraw", MODE="0664", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/99-hidraw-permissions.rules
sudo usermod -aG plugdev $USER
newgrp plugdev
```

## 许可证

本仓库中由 ROKAE Robotics 开发的 Python wrapper 代码以 Apache License 2.0 授权。使用、修改和分发时请保留版权、许可证和 NOTICE 中的署名信息。

Rokae SDK 原生库（`src/rokae_python_wrapper/rokae_sdk/**/*.so`）是 ROKAE Robotics 的 SDK 二进制组件，按 ROKAE SDK 适用许可或书面协议单独授权，不因本仓库 Python wrapper 代码采用 Apache License 2.0 而被重新授权。除非 ROKAE Robotics 的适用许可或书面协议允许，请勿单独再授权、反编译或独立分发这些 SDK 二进制。
