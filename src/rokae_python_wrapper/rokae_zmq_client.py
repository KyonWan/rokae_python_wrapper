"""Rokae 机器人 ZMQ 客户端

提供高性能的 ZMQ 通信接口，延迟远低于 HTTP。
使用 REQ/REP 模式进行请求-响应通信。
"""

import logging
import time
from typing import Dict, List, Optional, Any

import msgpack
import numpy as np
import zmq

logger = logging.getLogger(__name__)


class RokaeZmqClientError(Exception):
    """Rokae ZMQ 客户端错误基类"""
    pass


class RokaeZmqClient:
    """Rokae 机器人 ZMQ 客户端
    
    提供高性能的 ZMQ 通信接口，延迟通常在 1-5ms（TCP）或 0.5-2ms（IPC）。
    
    Args:
        address: 服务器地址
            - TCP 模式: "tcp://127.0.0.1:5555"
            - IPC 模式: "ipc:///tmp/rokae_server_5555"
        timeout: 请求超时时间（秒），默认 1.0
    
    Example:
        >>> # TCP 模式
        >>> client = RokaeZmqClient("tcp://127.0.0.1:5555")
        >>> client.start_realtime_loop("joint_position", "joint_pos")
        >>> client.set_target_joint_pos(np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]))
        >>> state = client.get_state(["joint_pos_real", "gripper_pos"])
        
        >>> # IPC 模式（同一台机器，更快）
        >>> client = RokaeZmqClient("ipc:///tmp/rokae_server_5555")
    """
    
    def __init__(self, address: str = "tcp://127.0.0.1:5555", timeout: float = 1.0):
        self.address = address
        self.timeout_seconds = timeout
        self.timeout_ms = int(timeout * 1000)  # 转换为毫秒（ZMQ 使用毫秒）
        
        # 创建 ZMQ 上下文和套接字
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        
        # 设置套接字选项以提高性能
        self.socket.setsockopt(zmq.LINGER, 0)  # 立即关闭
        self.socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
        
        # 连接到服务器
        self.socket.connect(address)
        logger.debug(f"RokaeZmqClient connected to {address}")

    def _reconnect(self) -> None:
        """重建套接字并重新连接。
        ZMQ REQ 要求严格的一发一收；若某次请求在 send 后失败（recv 超时或连接断开），
        套接字会停留在「等待 recv」状态，下次 send 会触发 EFSM。
        在发生此类失败后调用本方法，使后续请求从干净状态开始。
        """
        if self.socket is not None:
            try:
                self.socket.close()
            except Exception:
                pass
            self.socket = None
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
        self.socket.connect(self.address)
        logger.debug(f"RokaeZmqClient reconnected to {self.address}")
    
    def _request(
        self,
        method: str,
        params: Optional[Dict[str, Any]] = None,
        timeout_seconds: Optional[float] = None,
    ) -> Dict[str, Any]:
        """发送请求并接收响应
        
        Args:
            method: 方法名
            params: 参数字典
            timeout_seconds: 可选，本次请求的超时时间（秒）。不传则使用默认 timeout（如 1s）。
                            用于耗时较长的操作（如 reset_position）。
        
        Returns:
            响应数据字典
        
        Raises:
            RokaeZmqClientError: 请求失败时抛出
        """
        if params is None:
            params = {}
        
        request_data = {
            "method": method,
            "params": params,
        }
        
        if timeout_seconds is not None:
            timeout_ms = int(timeout_seconds * 1000)
            self.socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
            self.socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        
        try:
            request_bytes = msgpack.packb(request_data, use_bin_type=True)
            self.socket.send(request_bytes)
            response_bytes = self.socket.recv()
            response_data = msgpack.unpackb(response_bytes, raw=False)
            if not response_data.get("success", False):
                error = response_data.get("error", "Unknown error")
                raise RokaeZmqClientError(f"{method} failed: {error}")
            return response_data.get("result")
        except zmq.Again:
            self._reconnect()
            used = timeout_seconds if timeout_seconds is not None else self.timeout_seconds
            raise RokaeZmqClientError(f"{method} timeout after {used}s")
        except zmq.ZMQError as e:
            self._reconnect()
            raise RokaeZmqClientError(f"{method} failed: {e}") from e
        except msgpack.exceptions.ExtraData as e:
            raise RokaeZmqClientError(f"{method} received invalid data: {e}")
        except Exception as e:
            if isinstance(e, RokaeZmqClientError):
                raise
            raise RokaeZmqClientError(f"{method} failed: {e}") from e
        finally:
            if timeout_seconds is not None and self.socket is not None:
                self.socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
                self.socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
    
    def is_in_realtime_loop(self) -> bool:
        """检查是否在实时控制循环中
        
        Returns:
            如果在实时控制循环中返回 True，否则返回 False
        """
        result = self._request("is_in_realtime_loop")
        return bool(result)
    
    def start_realtime_loop(self, rt_control_mode: str, callback_mode: str) -> None:
        """启动实时控制循环
        
        Args:
            rt_control_mode: 实时控制模式，例如 "joint_position", "cartesian_position"
            callback_mode: 回调模式，例如 "joint_pos", "cart_pos", "cart_vel"
        """
        self._request(
            "start_realtime_loop",
            {
                "rt_control_mode": rt_control_mode,
                "callback_mode": callback_mode,
            },
        )
    
    def stop_realtime_loop(self) -> None:
        """停止实时控制循环"""
        self._request("stop_realtime_loop")
    
    def set_target_joint_pos(self, joint_pos: np.ndarray, interpolate_time: float) -> None:
        """设置目标关节位置
        
        Args:
            joint_pos: 关节位置数组（numpy array）
            interpolate_time: 插值总时间（秒），必须显式提供。
                对于固定频率的数据采集控制循环，应设置为 1.0 / fps。
        """
        params: Dict[str, Any] = {
            "joint_pos": joint_pos.tolist(),
            "interpolate_time": float(interpolate_time),
        }
        self._request("set_target_joint_pos", params)
    
    def set_target_cart_pos(self, cart_pos: np.ndarray, interpolate_time: float) -> None:
        """设置目标笛卡尔位置
        
        Args:
            cart_pos: 笛卡尔位置数组（numpy array），通常为 6 维 [x, y, z, rx, ry, rz]
            interpolate_time: 插值总时间（秒），必须显式提供。
                对于固定频率的数据采集控制循环，应设置为 1.0 / fps。
        """
        params: Dict[str, Any] = {
            "cart_pos": cart_pos.tolist(),
            "interpolate_time": float(interpolate_time),
        }
        self._request("set_target_cart_pos", params)
    
    def set_target_cart_vel(self, cart_vel: np.ndarray) -> None:
        """设置目标笛卡尔速度
        
        Args:
            cart_vel: 笛卡尔速度数组（numpy array），通常为 6 维 [vx, vy, vz, wx, wy, wz]
        """
        self._request("set_target_cart_vel", {"cart_vel": cart_vel.tolist()})
    
    def open_gripper(self) -> None:
        """打开夹爪"""
        self._request("open_gripper")
    
    def close_gripper(self) -> None:
        """关闭夹爪"""
        self._request("close_gripper")
    
    def set_hand_angles(self, angles: List[int]) -> None:
        """直接设置灵巧手10个关节角度。
        
        Args:
            angles: 长度为10的整数列表，范围[0, 255]
        """
        self._request("set_hand_angles", {"angles": list(angles)})
    
    def get_state(self, quantities: List[str]) -> Dict[str, Any]:
        """获取机器人状态
        
        Args:
            quantities: 要获取的状态量列表，例如 ["joint_pos_real", "cart_pos_real", "gripper_pos"]
        
        Returns:
            包含请求状态量的字典
        
        Raises:
            RokaeZmqClientError: 如果请求的状态量无效
        """
        result = self._request("get_state", {"quantities": quantities})
        
        if result is None:
            raise RokaeZmqClientError("Get state returned None")
        
        return result
    
    def get_robot_info(self) -> Dict[str, Any]:
        """获取机器人机型信息（id / version / type / joint_num / mac / robot_ip）。"""
        result = self._request("get_robot_info")
        if result is None:
            raise RokaeZmqClientError("get_robot_info returned None")
        return result

    def get_joint_position_limits(self) -> Optional[Dict[str, Any]]:
        """读取控制器软限位及服务端带余量的安全限位（单位 rad）。"""
        return self._request("get_joint_position_limits")

    def get_tool_info(self) -> Dict[str, Any]:
        """获取当前服务器侧配置的工具参数。
        
        Returns:
            包含以下键的字典：
                - "mass": float
                - "center_of_mass": list[float] 长度 3
                - "inertia_tensor": list[float] 长度 3
                - "end_pos": list[float] 长度 6 [x, y, z, rx, ry, rz]
                - "ref_pos": list[float] 长度 6
        """
        result = self._request("get_tool_info")
        if result is None:
            raise RokaeZmqClientError("get_tool_info returned None")
        return result

    def get_base_frame(self) -> List[float]:
        """获取基坐标系相对于世界坐标系的位姿 [x, y, z, rx, ry, rz]。"""
        result = self._request("get_base_frame")
        if result is None:
            raise RokaeZmqClientError("get_base_frame returned None")
        return result
    
    def send_action_and_get_state(
        self,
        action_type: str,
        action_value: np.ndarray,
        gripper_pos: Optional[float] = None,
        quantities: Optional[List[str]] = None,
        interpolate_time: float = 0.0,
    ) -> Dict[str, Any]:
        """一次 RPC 完成 set_target + 可选夹爪 + get_state，减少往返延迟。
        
        Args:
            action_type: "joint_pos" | "cart_pos" | "cart_vel"
            action_value: 对应的目标数组
            gripper_pos: 0 或 1，None 表示不改变夹爪
            quantities: 要返回的状态量，默认 ["joint_pos_real", "gripper_pos"]
            interpolate_time: 插值总时间（秒），仅在 action_type 为 "joint_pos" 或 "cart_pos"
                时生效；对于固定频率的数据采集控制循环，应设置为 1.0 / fps。
        
        Returns:
            状态字典，包含 quantities 中的项
        """
        params: Dict[str, Any] = {
            "action_type": action_type,
            "action_value": action_value.tolist(),
        }
        if action_type in {"joint_pos", "cart_pos"}:
            params["interpolate_time"] = float(interpolate_time)
        if gripper_pos is not None:
            params["gripper_pos"] = float(gripper_pos)
        if quantities is not None:
            params["quantities"] = quantities
        result = self._request("send_action_and_get_state", params)
        if result is None:
            raise RokaeZmqClientError("send_action_and_get_state returned None")
        return result
    
    def reset_position(self, timeout_seconds: float = 30.0) -> None:
        """重置机器人到配置的关节位置（耗时可长达数秒，使用较长超时）"""
        self._request("reset_position", timeout_seconds=timeout_seconds)
    
    def close(self):
        """关闭客户端连接"""
        if self.socket is not None:
            self.socket.close()
        if self.context is not None:
            self.context.term()
        logger.debug("RokaeZmqClient closed")
    
    def __enter__(self):
        """上下文管理器入口"""
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """上下文管理器出口"""
        self.close()
