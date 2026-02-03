"""Rokae Python SDK Wrapper

对 Rokae 官方 Python SDK 的高级封装，提供更易用的接口和额外功能。
"""

# 检查是否正在作为模块执行（python -m rokae_python_wrapper.rokae_server）
# 如果是，则延迟导入 rokae_server 以避免 RuntimeWarning
import sys

# 检查是否正在执行 rokae_server 模块
# 当使用 python -m rokae_python_wrapper.rokae_server 时，__main__ 模块的名称会是 'rokae_python_wrapper.rokae_server'
_is_running_rokae_server = (
    hasattr(sys.modules.get("__main__", None), "__name__") and sys.modules["__main__"].__name__ == "rokae_python_wrapper.rokae_server"
)

if not _is_running_rokae_server:
    # 正常导入模式（作为包导入时）
    from .rokae_server import RokaeServer, RobotState, ArmSide, CallbackMode
    from .rokae_client import RokaeClient, RokaeClientError
    from .rokae_zmq_server import RokaeZmqServer
    from .rokae_zmq_client import RokaeZmqClient, RokaeZmqClientError
    from .grippers.gripper_server import GripperServer
    from .grippers.linkerhand_v10_server import LinkerhandV10Server
    from .grippers.dahuan_gripper_server import DahuanGripperServer
else:
    # 作为模块执行时，延迟导入以避免 RuntimeWarning
    # 这些导入会在首次使用时进行
    RokaeServer = None
    RobotState = None
    ArmSide = None
    CallbackMode = None
    RokaeClient = None
    RokaeClientError = None
    RokaeZmqServer = None
    RokaeZmqClient = None
    RokaeZmqClientError = None
    GripperServer = None
    LinkerhandV10Server = None
    DahuanGripperServer = None

__version__ = "0.1.0"
__all__ = [
    "RokaeServer",
    "RokaeClient",
    "RokaeClientError",
    "RokaeZmqServer",
    "RokaeZmqClient",
    "RokaeZmqClientError",
    "RobotState",
    "ArmSide",
    "CallbackMode",
    "GripperServer",
    "LinkerhandV10Server",
    "DahuanGripperServer",
]
