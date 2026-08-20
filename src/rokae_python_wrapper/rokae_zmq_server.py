"""Rokae 机器人 ZMQ 服务器

提供高性能的 ZMQ 通信接口，延迟远低于 Flask HTTP。
使用 REQ/REP 模式进行请求-响应通信。
"""

from __future__ import annotations

import logging
import os
import platform
import signal
import threading
import time
from typing import TYPE_CHECKING, Dict, List, Optional, Union

import msgpack
import numpy as np
import zmq

if TYPE_CHECKING:
    from .grippers.gripper_proxy import GripperProxy
    from .grippers.gripper_server import GripperServer
    from .rokae_server import RokaeServer

logger = logging.getLogger(__name__)


def get_ipc_address(port: int) -> str:
    """根据操作系统生成正确的 IPC 地址
    
    Args:
        port: 端口号
    
    Returns:
        IPC 地址字符串
    """
    if platform.system() == "Windows":
        # Windows 上使用命名管道格式
        return f"ipc://rokae_server_{port}"
    else:
        # Unix/Linux 上使用文件系统路径
        return f"ipc:///tmp/rokae_server_{port}"


class RokaeZmqServer:
    """Rokae 机器人 ZMQ 服务器
    
    提供高性能的 ZMQ 通信接口，延迟通常在 1-5ms（TCP）或 0.5-2ms（IPC）。
    
    Args:
        rokae_server: RokaeServer 实例
        gripper_server: 夹爪服务器实例
        port: ZMQ 服务器端口，默认 5555
        transport: 传输协议，"tcp" 或 "ipc"，默认 "tcp"
        bind_address: 绑定地址，TCP 模式下为 "*"，IPC 模式下为文件路径
    """
    
    def __init__(
        self,
        rokae_server: RokaeServer,
        gripper_server: Union[GripperProxy, GripperServer],
        port: int = 5555,
        transport: str = "tcp",
        bind_address: Optional[str] = None,
    ):
        self.rokae_server = rokae_server
        self.gripper_server = gripper_server
        self.port = port
        
        # Windows 上 IPC 不支持，自动回退到 TCP
        if transport == "ipc" and platform.system() == "Windows":
            logger.warning(
                f"IPC transport is not supported on Windows. "
                f"Falling back to TCP on 127.0.0.1:{port}"
            )
            transport = "tcp"
        
        self.transport = transport
        
        # 设置绑定地址
        if bind_address is None:
            if transport == "tcp":
                bind_address = "*"
            else:  # ipc
                bind_address = get_ipc_address(port)
        self.bind_address = bind_address
        
        # ZMQ 上下文和套接字
        self.context = None
        self.socket = None
        self.running = False
        self.server_thread = None
        
        # 模式映射
        self.mode_map = {
            "cartesian_impedance": "cartesian_impedance",
            "cartesian_position": "cartesian_position",
            "joint_impedance": "joint_impedance",
            "joint_position": "joint_position",
        }
    
    def _handle_request(self, request_data: Dict) -> Dict:
        """处理单个请求
        
        Args:
            request_data: 请求数据字典，包含 "method" 和 "params"
        
        Returns:
            响应数据字典，包含 "success" 和 "result" 或 "error"
        """
        try:
            method = request_data.get("method")
            params = request_data.get("params", {})
            
            if method == "start_realtime_loop":
                rt_control_mode = params.get("rt_control_mode")
                callback_mode = params.get("callback_mode")
                
                if rt_control_mode not in self.mode_map:
                    return {
                        "success": False,
                        "error": f"Invalid rt_control_mode: {rt_control_mode}",
                        "valid": list(self.mode_map.keys()),
                    }
                
                # 导入 RtControllerMode
                from .rokae_sdk.xCoreSDK_python import RtControllerMode
                
                mode_map: Dict[str, RtControllerMode] = {
                    "cartesian_impedance": RtControllerMode.cartesianImpedance,
                    "cartesian_position": RtControllerMode.cartesianPosition,
                    "joint_impedance": RtControllerMode.jointImpedance,
                    "joint_position": RtControllerMode.jointPosition,
                }
                
                self.rokae_server.start_realtime_loop(
                    mode_map[rt_control_mode], callback_mode
                )
                return {"success": True, "result": None}
            
            elif method == "stop_realtime_loop":
                self.rokae_server.stop_realtime_loop()
                return {"success": True, "result": None}
            
            elif method == "is_in_realtime_loop":
                result = self.rokae_server.is_in_realtime_loop
                return {"success": True, "result": result}
            
            elif method == "reset_position":
                self.rokae_server.reset_position()
                if self.gripper_server is not None:
                    self.gripper_server.open()
                return {"success": True, "result": None}
            
            elif method == "set_target_joint_pos":
                joint_pos = np.array(params.get("joint_pos"))
                interpolate_time = params.get("interpolate_time")
                self.rokae_server.set_target_joint_pos(joint_pos, interpolate_time)
                return {"success": True, "result": None}
            
            elif method == "set_target_cart_pos":
                cart_pos = np.array(params.get("cart_pos"))
                interpolate_time = params.get("interpolate_time")
                self.rokae_server.set_target_cart_pos(cart_pos, interpolate_time)
                return {"success": True, "result": None}
            
            elif method == "set_target_cart_vel":
                cart_vel = np.array(params.get("cart_vel"))
                self.rokae_server.set_target_cart_vel(cart_vel)
                return {"success": True, "result": None}
            
            elif method == "open_gripper":
                if self.gripper_server is not None:
                    self.gripper_server.open()
                return {"success": True, "result": None}
            
            elif method == "close_gripper":
                if self.gripper_server is not None:
                    self.gripper_server.close()
                return {"success": True, "result": None}
            
            elif method == "set_hand_angles":
                # 直接设置灵巧手10个关节角度，用于交互式调试
                if self.gripper_server is None or not hasattr(self.gripper_server, "set_joint_angles"):
                    return {
                        "success": False,
                        "error": "Gripper server does not support joint angle control",
                    }
                angles = params.get("angles")
                if not isinstance(angles, list):
                    return {
                        "success": False,
                        "error": "Parameter 'angles' must be a list of 10 integers",
                    }
                try:
                    success = self.gripper_server.set_joint_angles(angles)
                except Exception as e:
                    logger.error(f"set_hand_angles failed: {e}", exc_info=True)
                    return {
                        "success": False,
                        "error": str(e),
                    }
                return {"success": bool(success), "result": None}
            
            elif method == "get_state":
                quantities = params.get("quantities", [])
                if isinstance(quantities, str):
                    quantities = quantities.split(",")
                
                quantity_map: Dict[str, List[float]|float] = {
                    "joint_pos_real": self.rokae_server.joint_pos_feedback.tolist(),
                    "cart_pos_real": self.rokae_server.cart_pos_feedback.tolist(),
                    "psi": self.rokae_server.psi,
                    "gripper_pos": [self.gripper_server.binary_gripper_pose],
                }
                
                result: Dict[str, List[float]] = {}
                for q in quantities:
                    if q not in quantity_map:
                        return {
                            "success": False,
                            "error": f"Invalid quantity '{q}'",
                            "valid": list(quantity_map.keys()),
                        }
                    result[q] = quantity_map[q]
                
                return {"success": True, "result": result}
            
            elif method == "get_robot_info":
                info = self.rokae_server.get_robot_info()
                return {"success": True, "result": info}

            elif method == "get_joint_position_limits":
                limits = self.rokae_server.get_joint_position_limits()
                return {"success": True, "result": limits}

            elif method == "get_tool_info":
                """
                返回当前 RokaeServer 使用的工具参数，供上层（例如 IK）通过 ZMQ 读取。
                所有量均来自 rokae_server.toolset，确保与控制侧完全一致。
                """
                toolset = self.rokae_server.toolset
                load = toolset.load
                end = toolset.end
                ref = toolset.ref

                result = {
                    "mass": float(load.mass),
                    "center_of_mass": list(load.cog),
                    "inertia_tensor": list(load.inertia),
                    "end_pos": list(end.trans) + list(end.rpy),
                    "ref_pos": list(ref.trans) + list(ref.rpy),
                }
                return {"success": True, "result": result}

            elif method == "get_base_frame":
                """
                返回基坐标系相对于世界坐标系的位姿 [x, y, z, rx, ry, rz]。
                直接调用底层 SDK 的 baseFrame 接口。
                """
                pose = self.rokae_server.robot.baseFrame(self.rokae_server.ec)
                return {"success": True, "result": list(pose)}
            
            elif method == "send_action_and_get_state":
                # 一次 RPC 完成 set_target + 可选 gripper + get_state，减少往返次数
                action_type = params.get("action_type")  # "joint_pos" | "cart_pos" | "cart_vel"
                action_value = params.get("action_value")  # list of floats
                gripper_pos = params.get("gripper_pos")  # 0 or 1 or None
                quantities = params.get("quantities", ["joint_pos_real", "gripper_pos"])

                # 仅在关节/笛卡尔位置控制下使用 interpolate_time；cart_vel 不需要
                if action_type in ("joint_pos", "cart_pos"):
                    interpolate_time = params.get("interpolate_time")
                else:
                    interpolate_time = 0.0
                if isinstance(quantities, str):
                    quantities = quantities.split(",")
                if action_value is not None:
                    arr = np.array(action_value, dtype=np.float64)
                    if action_type == "joint_pos":
                        self.rokae_server.set_target_joint_pos(arr, interpolate_time)
                    elif action_type == "cart_pos":
                        self.rokae_server.set_target_cart_pos(arr, interpolate_time)
                    elif action_type == "cart_vel":
                        self.rokae_server.set_target_cart_vel(arr)
                    else:
                        return {"success": False, "error": f"Invalid action_type: {action_type}"}
                if gripper_pos is not None:
                    if self.gripper_server is not None:
                        if gripper_pos >= 0.5:
                            self.gripper_server.open()
                        else:
                            self.gripper_server.close()
                quantity_map: Dict[str, List[float] | float] = {
                    "joint_pos_real": self.rokae_server.joint_pos_feedback.tolist(),
                    "cart_pos_real": self.rokae_server.cart_pos_feedback.tolist(),
                    "psi": self.rokae_server.psi,
                    "gripper_pos": [self.gripper_server.binary_gripper_pose],
                }
                result = {q: quantity_map[q] for q in quantities if q in quantity_map}
                return {"success": True, "result": result}
            
            else:
                return {
                    "success": False,
                    "error": f"Unknown method: {method}",
                }
        
        except Exception as e:
            logger.error(f"Error handling request {request_data.get('method')}: {e}", exc_info=True)
            return {
                "success": False,
                "error": str(e),
            }
    
    def _server_loop(self):
        """服务器主循环"""
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REP)
        
        # 设置套接字选项以提高性能
        self.socket.setsockopt(zmq.LINGER, 0)  # 立即关闭
        self.socket.setsockopt(zmq.RCVTIMEO, 1000)  # 1秒接收超时
        self.socket.setsockopt(zmq.SNDTIMEO, 1000)  # 1秒发送超时
        
        # 绑定地址
        if self.transport == "tcp":
            address = f"tcp://{self.bind_address}:{self.port}"
        else:  # ipc
            address = self.bind_address
        
        self.socket.bind(address)
        logger.info(f"RokaeZmqServer listening on {address}")
        
        while self.running:
            try:
                # 接收请求
                request_bytes = self.socket.recv()
                
                # 反序列化
                request_data = msgpack.unpackb(request_bytes, raw=False)
                
                # 处理请求
                response_data = self._handle_request(request_data)
                
                # 序列化响应
                response_bytes = msgpack.packb(response_data, use_bin_type=True)
                
                # 发送响应
                self.socket.send(response_bytes)
            
            except zmq.Again:
                # 超时，继续循环
                continue
            except Exception as e:
                logger.error(f"Error in server loop: {e}", exc_info=True)
                # 发送错误响应
                try:
                    error_response = {
                        "success": False,
                        "error": str(e),
                    }
                    error_bytes = msgpack.packb(error_response, use_bin_type=True)
                    self.socket.send(error_bytes)
                except Exception:
                    pass
    
    def start(self):
        """启动 ZMQ 服务器（在后台线程中运行）"""
        if self.running:
            logger.warning("Server is already running")
            return
        
        self.running = True
        self.server_thread = threading.Thread(target=self._server_loop, daemon=True)
        self.server_thread.start()
        logger.info("RokaeZmqServer started")
    
    def stop(self):
        """停止 ZMQ 服务器"""
        if not self.running:
            return
        
        self.running = False
        
        # 等待线程结束
        if self.server_thread is not None:
            self.server_thread.join(timeout=2.0)
        
        # 关闭套接字和上下文
        if self.socket is not None:
            self.socket.close()
        if self.context is not None:
            self.context.term()
        
        logger.info("RokaeZmqServer stopped")
    
    def __enter__(self):
        """上下文管理器入口"""
        self.start()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """上下文管理器出口"""
        self.stop()


if __name__ == "__main__":
    import argparse
    import platform
    import time
    from math import pi as M_PI

    parser = argparse.ArgumentParser(description="Rokae Robot ZMQ Server")
    parser.add_argument(
        "--robot_ip",
        type=str,
        default="192.168.21.10",
        help="Robot IP address",
    )
    parser.add_argument(
        "--host_ip",
        type=str,
        default="192.168.21.1",
        help="Host IP address",
    )
    parser.add_argument(
        "--zmq_port",
        type=int,
        default=5555,
        help="ZMQ server port. Use 5555 for left arm, 5556 for right arm",
    )
    parser.add_argument(
        "--joint_num",
        type=int,
        default=7,
        choices=[6, 7],
        help="Number of joints (6 or 7)",
    )
    parser.add_argument(
        "--zmq_transport",
        type=str,
        default="tcp",
        choices=["tcp", "ipc"],
        help="ZMQ transport protocol: 'tcp' for network, 'ipc' for local (faster, Unix/Linux only)",
    )
    parser.add_argument(
        "--reset_joint_pos",
        type=str,
        required=True,
        help="Reset joint position (joint angles in degrees, comma-separated). Required. "
             "Example for 7-DOF: '-70,34,-64,105,50,0,-10'",
    )
    parser.add_argument(
        "--gripper_address",
        type=str,
        default=None,
        help="ZMQ address of standalone gripper process. Unix: ipc:///tmp/rokae_gripper_5557; Windows: tcp://127.0.0.1:5557. "
             "Requires gripper process to be running.",
    )
    parser.add_argument(
        "--tool_mass",
        type=float,
        default=None,
        help="Tool mass in kg. If not set, RokaeServer default is used.",
    )
    parser.add_argument(
        "--tool_cog",
        type=str,
        default=None,
        help="Tool center of mass as 'x,y,z' in millimeters. If not set, RokaeServer default is used.",
    )
    parser.add_argument(
        "--tool_inertia",
        type=str,
        default=None,
        help="Tool inertia tensor as 'ix,iy,iz' in kg*mm^2. If not set, RokaeServer default is used.",
    )
    parser.add_argument(
        "--tool_end_pos",
        type=str,
        default=None,
        help="Tool end pose '[x,y,z,rx,ry,rz]' where x,y,z are in millimeters and rx,ry,rz are in degrees. If not set, RokaeServer default is used.",
    )
    parser.add_argument(
        "--tool_ref_pos",
        type=str,
        default=None,
        help="Tool reference pose '[x,y,z,rx,ry,rz]' where x,y,z are in millimeters and rx,ry,rz are in degrees. If not set, RokaeServer default is used.",
    )
    parser.add_argument(
        "--joint_coupling_vertices",
        type=str,
        default=None,
        help=(
            "AR robots only: symmetric J6/J7 coupled-limit corners in degrees as "
            "'x_top,y_max,x_max,y_right', for example '17,90,60,53'."
        ),
    )
    parser.add_argument(
        "--fake_sdk",
        type=str,
        default=None,
        choices=["true", "false", "1", "0", "yes", "no", "on", "off"],
        help="Use fake Rokae SDK backend for dry-run 1kHz command logging.",
    )
    parser.add_argument(
        "--fake_sdk_log_dir",
        type=str,
        default=None,
        help="Fake SDK CSV log directory. Only used when fake SDK is enabled.",
    )
    parser.add_argument(
        "--fake_sdk_log_every_n",
        type=int,
        default=None,
        help="Log every N fake 1kHz callback frames. Default: 1.",
    )
    args = parser.parse_args()

    if args.fake_sdk is not None:
        fake_sdk_enabled = args.fake_sdk.lower() in {"true", "1", "yes", "on"}
        os.environ["ROKAE_FAKE_SDK"] = "1" if fake_sdk_enabled else "0"
    if args.fake_sdk_log_dir is not None:
        os.environ["ROKAE_FAKE_SDK_LOG_DIR"] = args.fake_sdk_log_dir
    if args.fake_sdk_log_every_n is not None:
        os.environ["ROKAE_FAKE_SDK_LOG_EVERY_N"] = str(args.fake_sdk_log_every_n)

    from .grippers.gripper_proxy import GripperProxy
    from .grippers.gripper_server import GripperServer
    from .rokae_server import RokaeServer

    # 解析 reset 关节位置（必需参数）
    reset_joint_pos = np.array(
        [float(x.strip()) * M_PI / 180 for x in args.reset_joint_pos.split(",")], dtype=np.float64
    )

    logger.info(
        f"启动Rokae服务器: 机器人IP={args.robot_ip}, "
        f"主机IP={args.host_ip}, ZMQ端口={args.zmq_port}, "
        f"关节数={args.joint_num}"
    )

    # 解析工具参数（可选）
    def _parse_vec(str_value: str | None, expected_len: int, name: str) -> np.ndarray | None:
        if str_value is None:
            return None
        parts = [x.strip() for x in str_value.split(",") if x.strip() != ""]
        if len(parts) != expected_len:
            raise ValueError(f"{name} should have {expected_len} comma-separated values, got {len(parts)}: {str_value}")
        return np.array([float(x) for x in parts], dtype=np.float64)

    # 用户输入单位：
    #   tool_cog: mm
    #   tool_inertia: kg*mm^2
    #   tool_end_pos / tool_ref_pos: [x,y,z,rx,ry,rz] 其中 x,y,z 为 mm，rx,ry,rz 为 degree
    # 转换为 RokaeServer 期望的内部单位：
    #   cog: m
    #   inertia: kg*m^2
    #   end_pos / ref_pos: [m,rad]
    tool_cog_mm = _parse_vec(args.tool_cog, 3, "tool_cog")
    tool_inertia_kg_mm2 = _parse_vec(args.tool_inertia, 3, "tool_inertia")
    tool_end_pos_raw = _parse_vec(args.tool_end_pos, 6, "tool_end_pos")
    tool_ref_pos_raw = _parse_vec(args.tool_ref_pos, 6, "tool_ref_pos")
    joint_coupling_vertices_deg = _parse_vec(
        args.joint_coupling_vertices, 4, "joint_coupling_vertices"
    )

    tool_cog = None
    if tool_cog_mm is not None:
        tool_cog = tool_cog_mm / 1000.0  # mm -> m

    tool_inertia = None
    if tool_inertia_kg_mm2 is not None:
        tool_inertia = tool_inertia_kg_mm2 * 1e-6  # kg*mm^2 -> kg*m^2

    tool_end_pos = None
    if tool_end_pos_raw is not None:
        tool_end_pos = tool_end_pos_raw.copy()
        tool_end_pos[:3] = tool_end_pos[:3] / 1000.0  # mm -> m
        tool_end_pos[3:] = tool_end_pos[3:] * M_PI / 180.0  # deg -> rad

    tool_ref_pos = None
    if tool_ref_pos_raw is not None:
        tool_ref_pos = tool_ref_pos_raw.copy()
        tool_ref_pos[:3] = tool_ref_pos[:3] / 1000.0  # mm -> m
        tool_ref_pos[3:] = tool_ref_pos[3:] * M_PI / 180.0  # deg -> rad

    joint_coupling_vertices = None
    if joint_coupling_vertices_deg is not None:
        joint_coupling_vertices = np.deg2rad(
            joint_coupling_vertices_deg.reshape(2, 2)
        )

    shutdown_event = threading.Event()

    def _request_shutdown(signum, _frame):
        signal_name = signal.Signals(signum).name
        logger.info(f"收到信号 {signal_name}，准备退出主循环")
        shutdown_event.set()

    signal.signal(signal.SIGTERM, _request_shutdown)
    signal.signal(signal.SIGINT, _request_shutdown)

    rokae_server = None
    gripper_server = None
    zmq_server = None

    try:
        rokae_server = RokaeServer(
            args.robot_ip,
            args.host_ip,
            args.joint_num,
            reset_joint_pos=reset_joint_pos,
            tool_mass=args.tool_mass,
            tool_center_of_mass=tool_cog,
            tool_inertia_tensor=tool_inertia,
            tool_end_pos=tool_end_pos,
            tool_ref_pos=tool_ref_pos,
            joint_coupling_vertices=joint_coupling_vertices,
        )

        # 创建夹爪服务器：有 gripper_address 则用 GripperProxy，否则用 GripperServer stub（无夹爪）
        if args.gripper_address:
            gripper_server = GripperProxy(args.gripper_address)
        else:
            gripper_server = GripperServer()

        # 启动 ZMQ 服务器
        zmq_port = args.zmq_port
        # Windows 上 IPC 不支持，自动回退到 TCP
        zmq_transport = args.zmq_transport
        if zmq_transport == "ipc" and platform.system() == "Windows":
            logger.warning(f"IPC transport is not supported on Windows. Using TCP on 127.0.0.1:{zmq_port} instead.")
            zmq_transport = "tcp"

        zmq_server = RokaeZmqServer(
            rokae_server=rokae_server,
            gripper_server=gripper_server,
            port=zmq_port,
            transport=zmq_transport,
        )
        zmq_server.start()

        # 明确打印一条“服务器已启动”的提示，便于从 shell 直接判断
        if zmq_transport == "tcp":
            msg = f"RokaeZmqServer is up and running on tcp://127.0.0.1:{zmq_port}"
            logger.info(msg)
            print(msg, flush=True)
        else:  # ipc (Unix/Linux only)
            msg = f"RokaeZmqServer is up and running on ipc:///tmp/rokae_server_{zmq_port}"
            logger.info(msg)
            print(msg, flush=True)

        # 保持主线程运行，直到收到退出信号
        while not shutdown_event.is_set():
            time.sleep(0.2)
    finally:
        logger.info("Shutting down...")
        if zmq_server is not None:
            zmq_server.stop()
        if gripper_server is not None:
            gripper_server.close_socket()
        if rokae_server is not None:
            rokae_server.shutdown_robot()
