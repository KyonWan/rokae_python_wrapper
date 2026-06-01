"""夹爪代理：将 open/close 命令通过 ZMQ 转发到独立夹爪进程

主进程维护 binary_gripper_pose（命令状态），不依赖夹爪进程反馈。
"""

from __future__ import annotations

import logging
import msgpack
import zmq

from .gripper_server import GripperServer

logger = logging.getLogger(__name__)


class GripperProxy(GripperServer):
    """夹爪代理：通过 ZMQ PUSH 将命令转发到独立进程，主进程立即返回。"""

    def __init__(self, address: str):
        super().__init__()
        self.binary_gripper_pose = 1  # 命令状态，默认张开
        self._address = address
        self._ctx = zmq.Context()
        self._sock = self._ctx.socket(zmq.PUSH)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.connect(address)
        logger.info(f"GripperProxy connected to {address}")

    def open(self) -> None:
        self.binary_gripper_pose = 1
        try:
            self._sock.send(msgpack.packb({"cmd": "open"}, use_bin_type=True), zmq.NOBLOCK)
        except zmq.Again:
            pass
        except Exception as e:
            logger.warning(f"GripperProxy open send failed: {e}")

    def close(self) -> None:
        self.binary_gripper_pose = 0
        try:
            self._sock.send(msgpack.packb({"cmd": "close"}, use_bin_type=True), zmq.NOBLOCK)
        except zmq.Again:
            pass
        except Exception as e:
            logger.warning(f"GripperProxy close send failed: {e}")

    def set_joint_angles(self, angles: list) -> bool:
        try:
            self._sock.send(
                msgpack.packb({"cmd": "set_hand_angles", "angles": list(angles)}, use_bin_type=True),
                zmq.NOBLOCK,
            )
            return True
        except (zmq.Again, Exception) as e:
            logger.warning(f"GripperProxy set_joint_angles send failed: {e}")
            return False

    def close_socket(self) -> None:
        if self._sock is not None:
            self._sock.close()
        if self._ctx is not None:
            self._ctx.term()
