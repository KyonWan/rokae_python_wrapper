"""Rokae 夹爪独立进程

将夹爪/灵巧手的 Modbus/RS485 控制放到独立进程，避免 50ms+ 阻塞主控制循环。
主进程通过 ZMQ PUSH 发送命令，本进程 PULL 接收并执行，主进程不等待。
"""

from __future__ import annotations

import argparse
import logging
import platform
import sys

import msgpack
import zmq

from .grippers.dahuan_gripper_server import DahuanGripperServer
from .grippers.linkerhand_v10_server import LinkerhandV10Server
from .rokae_sdk import xCoreSDK_python as rokae_sdk_api

logger = logging.getLogger(__name__)


def get_bind_address(port: int) -> str:
    """Windows 上 IPC 支持有限，使用 TCP；Unix 使用 IPC 更低延迟。"""
    if platform.system() == "Windows":
        return f"tcp://127.0.0.1:{port}"
    return f"ipc:///tmp/rokae_gripper_{port}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Rokae Gripper Server (standalone process)")
    parser.add_argument("--robot_ip", type=str, required=True, help="Robot IP address")
    parser.add_argument(
        "--joint_num",
        type=int,
        default=7,
        choices=[6, 7],
        help="Number of joints (must match robot)",
    )
    parser.add_argument(
        "--end_effector",
        type=str,
        required=True,
        choices=["linkerhand_v10", "dahuan_gripper"],
        help="End effector type",
    )
    parser.add_argument(
        "--gripper_port",
        type=int,
        default=5557,
        help="ZMQ port for gripper (default 5557 for left arm, 5558 for right)",
    )
    parser.add_argument(
        "--gripper_slave_addr",
        type=str,
        default="0x27",
        help="Modbus slave address for linkerhand_v10 (e.g. 0x27, 0x28)",
    )
    parser.add_argument(
        "--open_angles",
        type=str,
        default=None,
        help="逗号分隔的10个整数，表示灵巧手张开状态的关节角度（0-255），例如 '170,120,230,230,230,230,128,128,128,60'",
    )
    parser.add_argument(
        "--close_angles",
        type=str,
        default=None,
        help="逗号分隔的10个整数，表示灵巧手闭合状态的关节角度（0-255），例如 '120,120,90,90,90,230,128,128,128,60'",
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    # 创建仅用于 Modbus 的 robot 实例（不启动实时控制）
    ec: dict = {}
    if args.joint_num == 6:
        robot = rokae_sdk_api.xMateRobot(args.robot_ip)
    else:
        robot = rokae_sdk_api.xMateErProRobot(args.robot_ip)

    if args.end_effector == "dahuan_gripper":
        open_angles = [int(x) for x in args.open_angles.split(",")] if args.open_angles else None

        gripper = DahuanGripperServer(robot, ec,open_angles)
    else:
        slave_addr = int(args.gripper_slave_addr, 16)
        open_angles = [int(x) for x in args.open_angles.split(",")] if args.open_angles else None
        close_angles = [int(x) for x in args.close_angles.split(",")] if args.close_angles else None
        gripper = LinkerhandV10Server(
            robot,
            ec,
            slave_addr=slave_addr,
            open_angles=open_angles,
            close_angles=close_angles,
        )

    # ZMQ PULL：接收主进程发来的命令，不回复
    ctx = zmq.Context()
    sock = ctx.socket(zmq.PULL)
    addr = get_bind_address(args.gripper_port)
    sock.bind(addr)
    sock.setsockopt(zmq.RCVTIMEO, 5000)

    logger.info(f"RokaeGripperServer listening on {addr} (end_effector={args.end_effector})")
    print(f"RokaeGripperServer is up on {addr}", flush=True)

    try:
        while True:
            try:
                raw = sock.recv()
                msg = msgpack.unpackb(raw, raw=False)
                cmd = msg.get("cmd")
                if cmd == "open":
                    gripper.open()
                elif cmd == "close":
                    gripper.close()
                elif cmd == "set_hand_angles" and hasattr(gripper, "set_joint_angles"):
                    angles = msg.get("angles", [])
                    gripper.set_joint_angles(angles)
                else:
                    logger.warning(f"Unknown or unsupported cmd: {cmd}")
            except zmq.Again:
                continue
            except Exception as e:
                logger.error(f"Error handling command: {e}", exc_info=True)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        ctx.term()
        logger.info("RokaeGripperServer stopped")


if __name__ == "__main__":
    main()
    sys.exit(0)
