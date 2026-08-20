"""Rokae Python SDK Wrapper

对 Rokae 官方 Python SDK 的高级封装，提供更易用的接口和额外功能。
"""

from __future__ import annotations

import importlib
from typing import Any

__version__ = "0.1.0"

__all__ = [
    "RokaeServer",
    "RokaeZmqServer",
    "RokaeZmqClient",
    "RokaeZmqClientError",
    "RobotState",
    "CallbackMode",
    "GripperServer",
    "LinkerhandV10Server",
    "DahuanGripperServer",
    "JodellRG050GripperServer",
]


def __getattr__(name: str) -> Any:
    """惰性导入子模块，避免在 `python -m` 运行子模块时出现 RuntimeWarning。"""
    if name in {"RokaeServer", "RobotState", "CallbackMode"}:
        mod = importlib.import_module(".rokae_server", __name__)
        return getattr(mod, name)
    if name in {"RokaeZmqServer"}:
        mod = importlib.import_module(".rokae_zmq_server", __name__)
        return getattr(mod, name)
    if name in {"RokaeZmqClient", "RokaeZmqClientError"}:
        mod = importlib.import_module(".rokae_zmq_client", __name__)
        return getattr(mod, name)
    if name in {"GripperServer"}:
        mod = importlib.import_module(".grippers.gripper_server", __name__)
        return getattr(mod, name)
    if name in {"LinkerhandV10Server"}:
        mod = importlib.import_module(".grippers.linkerhand_v10_server", __name__)
        return getattr(mod, name)
    if name in {"DahuanGripperServer"}:
        mod = importlib.import_module(".grippers.dahuan_gripper_server", __name__)
        return getattr(mod, name)
    if name in {"JodellRG050GripperServer"}:
        mod = importlib.import_module(".grippers.jodell_rg050_gripper_server", __name__)
        return getattr(mod, name)

    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
