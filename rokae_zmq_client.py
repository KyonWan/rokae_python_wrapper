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
        >>> state = client.get_state(["joint_pos_cmd", "gripper_pos"])
        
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
    
    def _request(self, method: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """发送请求并接收响应
        
        Args:
            method: 方法名
            params: 参数字典
        
        Returns:
            响应数据字典
        
        Raises:
            RokaeZmqClientError: 请求失败时抛出
        """
        if params is None:
            params = {}
        
        # 构建请求
        request_data = {
            "method": method,
            "params": params,
        }
        
        try:
            # 序列化请求
            request_bytes = msgpack.packb(request_data, use_bin_type=True)
            
            # 发送请求
            self.socket.send(request_bytes)
            
            # 接收响应
            response_bytes = self.socket.recv()
            
            # 反序列化响应
            response_data = msgpack.unpackb(response_bytes, raw=False)
            
            # 检查是否有错误
            if not response_data.get("success", False):
                error = response_data.get("error", "Unknown error")
                raise RokaeZmqClientError(f"{method} failed: {error}")
            
            return response_data.get("result")
        
        except zmq.Again:
            raise RokaeZmqClientError(f"{method} timeout after {self.timeout_seconds}s")
        except msgpack.exceptions.ExtraData as e:
            raise RokaeZmqClientError(f"{method} received invalid data: {e}")
        except Exception as e:
            if isinstance(e, RokaeZmqClientError):
                raise
            raise RokaeZmqClientError(f"{method} failed: {e}") from e
    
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
    
    def set_target_joint_pos(self, joint_pos: np.ndarray) -> None:
        """设置目标关节位置
        
        Args:
            joint_pos: 关节位置数组（numpy array）
        """
        self._request("set_target_joint_pos", {"joint_pos": joint_pos.tolist()})
    
    def set_target_cart_pos(self, cart_pos: np.ndarray) -> None:
        """设置目标笛卡尔位置
        
        Args:
            cart_pos: 笛卡尔位置数组（numpy array），通常为 6 维 [x, y, z, rx, ry, rz]
        """
        self._request("set_target_cart_pos", {"cart_pos": cart_pos.tolist()})
    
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
    
    def get_state(self, quantities: List[str]) -> Dict[str, Any]:
        """获取机器人状态
        
        Args:
            quantities: 要获取的状态量列表，例如 ["joint_pos_cmd", "cart_pos_cmd", "gripper_pos"]
        
        Returns:
            包含请求状态量的字典
        
        Raises:
            RokaeZmqClientError: 如果请求的状态量无效
        """
        result = self._request("get_state", {"quantities": quantities})
        
        if result is None:
            raise RokaeZmqClientError("Get state returned None")
        
        return result
    
    def reset_position(self) -> None:
        """重置机器人到拖拽位姿"""
        self._request("reset_position")
    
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
