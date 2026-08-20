"""Rokae 机器人服务器

提供 Rokae 机器人的实时控制接口，支持关节位置、笛卡尔位置和速度控制。
"""

from __future__ import annotations

import logging
import time
from collections import deque
from dataclasses import dataclass
from datetime import timedelta
from enum import Enum
from math import pi as M_PI
from threading import Event, Lock, Thread
from typing import Callable, Deque, Dict, List, Literal, Optional, Tuple, Union

import numpy as np
from scipy.spatial.transform import Rotation as R

from .grippers.gripper_server import GripperServer
from .cart_fir_filter import CartPosFirFilter
from .joint_fir_filter import JointPosFirFilter
from .rokae_kinematics.joint_coupling_limit import (
    SymmetricJointCouplingLimit,
    is_ar_robot_type,
)
from .rokae_sdk import xCoreSDK_python as rokae_sdk_api
from .rokae_sdk.xCoreSDK_python import (
    CartesianPosition,
    JointPosition,
    PyTypeDouble,
    PyTypeVectorDouble,
    RtControllerMode,
    Toolset,
    Load,
    Frame,
)


def pose_to_T(pose: Optional[Union[List[float], np.ndarray]], degrees: bool = False) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = pose[:3]
    T[:3, :3] = R.from_euler("xyz", pose[3:], degrees=degrees).as_matrix()
    return T


def T_to_pose(T: np.ndarray, degrees: bool = False) -> np.ndarray:
    xyz = T[:3, 3]
    rot = R.from_matrix(T[:3, :3])
    rpy = rot.as_euler('xyz', degrees=degrees)
    return np.concatenate([xyz, rpy])


# 配置日志
logger = logging.getLogger(__name__)


class CallbackMode(str, Enum):
    """回调模式枚举"""
    CART_POS = "cart_pos"
    CART_VEL = "cart_vel"
    JOINT_POS = "joint_pos"


@dataclass
class RobotState:
    """机器人状态数据类
    
    Attributes:
        joint_pos_cmd: 关节位置命令（弧度）
        cart_pos_cmd: 笛卡尔位置命令 [x, y, z, rx, ry, rz]
    """
    joint_pos_cmd: List[float]
    cart_pos_cmd: List[float]


@dataclass
class JointTargetPoint:
    """带时间信息的关节目标点，用于延后一周期播放。"""

    pos: np.ndarray
    steps: int
    recv_time: float


@dataclass
class CartTargetPoint:
    """带时间信息的笛卡尔目标点，用于延后一周期播放。"""

    pos: np.ndarray
    steps: int
    recv_time: float


class RokaeServer:
    """Rokae 机器人服务器类
    
    提供实时控制接口，支持多种控制模式和回调模式。
    
    Attributes:
        robot_ip: 机器人 IP 地址
        host_ip: 主机 IP 地址
        joint_num: 关节数量（6 或 7）
        q: 当前关节角度（弧度，numpy array）
        q_cmd: 关节角度命令（弧度，numpy array）
        dq: 关节速度（弧度/秒，numpy array）
        pos: 笛卡尔位置 [x, y, z, rx, ry, rz]（米，弧度）
        twist: 末端速度 [vx, vy, vz, wx, wy, wz]（米/秒，弧度/秒）
        wrench: 力和力矩 [fx, fy, fz, mx, my, mz]（牛顿，牛米）
        psi: 臂角（仅7轴机器人，弧度）
    """

    # 常量定义
    CONTROL_PERIOD: float = 0.001  # 控制周期（秒）
    STATE_UPDATE_PERIOD: float = 0.001  # 状态读取周期（秒）
    ROBOT_STATE_RECEIVE_TIME_DELTA: int = 8
    CART_VEL_TIMEOUT: float = 0.2  # 笛卡尔速度命令超时（秒）
    MAX_LINEAR_VEL: float = 0.2      # 最大线速度（米/秒）
    MAX_ANGULAR_VEL: float = 0.5     # 最大角速度（弧度/秒）
    MAX_LINEAR_ACC: float = 2.0      # 最大线加速度（米/秒^2）
    MAX_ANGULAR_ACC: float = 2.0     # 最大角加速度（弧度/秒^2）
    MAX_JOINT_VEL: float = M_PI / 5  # 最大关节速度（弧度/秒）
    MAX_JOINT_ACC: float = M_PI     # 最大关节加速度（弧度/秒^2）
    JOINT_POSITION_LIMIT_MARGIN: float = 2.0 * M_PI / 180.0  # 控制器软限位内侧安全余量
    JOINT_POSITION_IK_INSET: float = 0.5 * M_PI / 180.0  # IK 限位相对硬截断线再内缩
    JOINT_FIR_WINDOW_SIZES: List[int] = [50,50]
    CART_FIR_WINDOW_SIZES: List[int] = [50, 50]
    NRT_MOVE_J_SPEED: float = 200.0
    NRT_MOVE_ZONE: float = 10.0
    NRT_MOVE_TIMEOUT: float = 30.0

    # 阻抗参数
    JOINT_IMPEDANCE_6DOF: List[float] = [1500, 1500, 1500, 300, 300, 300]
    JOINT_IMPEDANCE_7DOF: List[float] = [1500, 1500, 1500, 1000, 300, 300, 300]
    CART_IMPEDANCE: List[float] = [1500, 1500, 1500, 300, 300, 300]

    # 默认工具参数（可被实例级参数覆盖）
    TOOL_MASS: float = 0.0
    TOOL_CENTER_OF_MASS: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_INERTIA_TENSOR: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_END_POS: np.ndarray = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_REF_POS: np.ndarray = np.zeros(6, dtype=np.float64)

    # [debug] 一阶低通滤波相关参数
    LOOKAHEAD_TIME: float = 0.005 
    # FILTER_JOI_FREQ: float = 10.0 # 5.0
    # FILTER_CART_FREQ: float = 10.0
    # FILTER_TORQUE_FREQ: float = 10.0
    # [debug end]

    def __init__(
        self,
        robot_ip: str,
        host_ip: str,
        joint_num: Literal[6, 7],
        reset_joint_pos: np.ndarray,
        tool_mass: float | None = None,
        tool_center_of_mass: Optional[Union[List[float], np.ndarray]] = None,
        tool_inertia_tensor: Optional[Union[List[float], np.ndarray]] = None,
        tool_end_pos: Optional[Union[List[float], np.ndarray]] = None,
        tool_ref_pos: Optional[Union[List[float], np.ndarray]] = None,
        joint_coupling_vertices: Optional[Union[List[List[float]], np.ndarray]] = None,
    ) -> None:
        """初始化 RokaeServer
        
        Args:
            robot_ip: 机器人 IP 地址
            host_ip: 主机 IP 地址
            joint_num: 关节数量，必须是 6 或 7
            reset_joint_pos: reset 时的关节位置（弧度），必须指定
        
        Raises:
            ValueError: 如果 reset_joint_pos 长度与 joint_num 不匹配
            RuntimeError: 如果机器人初始化失败
        """
        # 验证并转换 reset_joint_pos
        reset_joint_pos = np.array(reset_joint_pos, dtype=np.float64)
        if reset_joint_pos.shape[0] != joint_num:
            raise ValueError(
                f"reset_joint_pos 长度应为 {joint_num}，当前长度: {reset_joint_pos.shape[0]}"
            )

        self.robot_ip: str = robot_ip
        self.host_ip: str = host_ip
        self.joint_num: Literal[6, 7] = joint_num
        self.reset_joint_pos: np.ndarray = reset_joint_pos
        self.robot_type: str = ""
        self.joint_coupling_limit: SymmetricJointCouplingLimit | None = None
        self._joint_coupling_vertices: np.ndarray | None = None
        if joint_coupling_vertices is not None:
            self._joint_coupling_vertices = np.asarray(
                joint_coupling_vertices, dtype=np.float64
            ).reshape(2, 2)

        # 实例级工具参数（允许不同服务器实例使用不同工具）
        self.tool_mass: float = float(tool_mass) if tool_mass is not None else float(self.TOOL_MASS)

        def _to_vec3(value: Optional[Union[List[float], np.ndarray]], default: np.ndarray) -> np.ndarray:
            if value is None:
                return default.astype(np.float64).copy()
            arr = np.array(value, dtype=np.float64)
            if arr.shape != (3,):
                raise ValueError(f"tool vector length should be 3, got shape {arr.shape}")
            return arr

        def _to_vec6(value: Optional[Union[List[float], np.ndarray]], default: np.ndarray) -> np.ndarray:
            if value is None:
                return default.astype(np.float64).copy()
            arr = np.array(value, dtype=np.float64)
            if arr.shape != (6,):
                raise ValueError(f"tool pose length should be 6, got shape {arr.shape}")
            return arr

        self.tool_center_of_mass: np.ndarray = _to_vec3(tool_center_of_mass, self.TOOL_CENTER_OF_MASS)
        self.tool_inertia_tensor: np.ndarray = _to_vec3(tool_inertia_tensor, self.TOOL_INERTIA_TENSOR)
        self.tool_end_pos: np.ndarray = _to_vec6(tool_end_pos, self.TOOL_END_POS)
        self.tool_ref_pos: np.ndarray = _to_vec6(tool_ref_pos, self.TOOL_REF_POS)

        self.toolset: Toolset = Toolset(
            load=Load(
                mass=self.tool_mass,
                cog=self.tool_center_of_mass.tolist(),
                inertia=self.tool_inertia_tensor.tolist(),
            ),
            end=Frame(frame=self.tool_end_pos.tolist()),
            ref=Frame(frame=self.tool_ref_pos.tolist()),
        )

        # 基坐标系变换矩阵（旋转矩阵的逆等于转置）
        matrix = R.from_euler("XYZ", [-90, 0, 0], degrees=True).as_matrix()
        self.M_base_in_ref: np.ndarray = matrix.T

        # 私有状态变量（SDK 类型）
        self.__joint_pos_feedback: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * self.joint_num) # 关节角度, 弧度
        self.__joint_pos_cmd: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * self.joint_num) # 关节角度命令, 弧度
        self.__joint_vel_feedback: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * self.joint_num) # 关节速度, 弧度/秒
        self.__cart_pos_feedback: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * 6) # 末端相对于基座标系
        self.__cart_vel_feedback: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * 6) # 末端相对于基座标系的速度
        self.__ext_wrench: PyTypeVectorDouble = PyTypeVectorDouble([0.0] * 6) # 末端受到的力和力矩, 相对于基座标系
        self.__psi: Optional[PyTypeDouble] = (
            PyTypeDouble(0.0) if self.joint_num == 7 else None
        )

        # 公共状态变量（numpy array）
        self.joint_pos_feedback: np.ndarray = np.zeros(self.joint_num, dtype=np.float64) # 关节角度, 弧度
        self.joint_pos_cmd: np.ndarray = np.zeros(self.joint_num, dtype=np.float64) # 关节角度命令, 弧度
        self.joint_vel_feedback: np.ndarray = np.zeros(self.joint_num, dtype=np.float64) # 关节速度, 弧度/秒
        self.cart_pos_cmd: np.ndarray = np.zeros(6, dtype=np.float64) # 笛卡尔位置命令, 末端相对于基座标系
        self.cart_pos_feedback: np.ndarray = np.zeros(6, dtype=np.float64) # 末端相对于基座标系
        self.cart_vel_feedback: np.ndarray = np.zeros(6, dtype=np.float64) # 末端相对于基座标系的速度
        self.ext_wrench: np.ndarray = np.zeros(6, dtype=np.float64) # 末端受到的力和力矩, 相对于基座标系
        self.psi: float = 0.0  # 臂角, 弧度, 当前版本不对臂角控制，将反馈值下发，当作指令值。非7轴时为 0.0
        self.joint_vel_cmd: np.ndarray = np.zeros(self.joint_num, dtype=np.float64) # 关节速度命令, 弧度/秒
        self.cart_vel_cmd: np.ndarray = np.zeros(6, dtype=np.float64) # 末端相对于基座标系的速度命令, 米/秒

        # 控制命令
        self.target_cart_pos: np.ndarray = np.zeros(6, dtype=np.float64)
        self.target_psi: float = 0.0
        self.target_joint_pos: np.ndarray = np.zeros(self.joint_num, dtype=np.float64)
        self.target_cart_vel: np.ndarray = np.zeros(6, dtype=np.float64)

        # 控制器软限位及实际下发使用的安全限位。初始化连接后通过 getSoftLimit() 填充。
        self.joint_position_lower_limits: np.ndarray | None = None
        self.joint_position_upper_limits: np.ndarray | None = None
        self.safe_joint_position_lower_limits: np.ndarray | None = None
        self.safe_joint_position_upper_limits: np.ndarray | None = None
        self.ik_joint_position_lower_limits: np.ndarray | None = None
        self.ik_joint_position_upper_limits: np.ndarray | None = None
        self._last_joint_limit_warning_time: float = 0.0

        # 控制状态
        self.__terminate_realtime_loop: bool = False
        self.__in_realtime_loop: bool = False
        self.__state_update_stop_event: Event = Event()
        self.__state_update_thread: Optional[Thread] = None
        self.__last_vel_cmd_time: float = 0.0
        self.rt_control_mode: Optional[RtControllerMode] = None
        self.callback_mode: Optional[str] = None
        self.interpolate_num = 0

        # 插值相关参数
        self.joint_interp_start_pos: np.ndarray = np.zeros(self.joint_num, dtype=np.float64)
        self.joint_interp_remain_step: int = 0
        self._joint_ref: np.ndarray = self.reset_joint_pos.copy()
        self.joint_target_buffer: Deque[JointTargetPoint] = deque()
        self.cart_interp_start_pos: np.ndarray = np.zeros(6, dtype=np.float64)
        self.cart_interp_remain_step: int = 0
        self._cart_ref: np.ndarray = np.zeros(6, dtype=np.float64)
        self.cart_target_buffer: Deque[CartTargetPoint] = deque()
        self.joint_pos_fir_filter: JointPosFirFilter = JointPosFirFilter(
            init_pos=self.joint_pos_cmd.copy(),
            window_sizes=self.JOINT_FIR_WINDOW_SIZES,
        )
        self.cart_pos_fir_filter: CartPosFirFilter = CartPosFirFilter(
            init_pos=self.cart_pos_cmd.copy(),
            window_sizes=self.CART_FIR_WINDOW_SIZES,
        )

        # 线程锁
        self.lock: Lock = Lock()
        self._shutdown_lock: Lock = Lock()
        self._shutdown_done: bool = False

        # 错误码字典
        self.ec: Dict[str, int] = {}

        # 初始化机器人
        self._initialize_robot()

    def _initialize_robot(self) -> None:
        """初始化机器人连接和配置
        
        Raises:
            RuntimeError: 如果初始化失败
        """
        try:
            logger.info(f"开始连接机械臂 {self.robot_ip} -> {self.host_ip}")

            # 创建机器人实例
            if self.joint_num == 6:
                self.robot = rokae_sdk_api.xMateRobot(self.robot_ip, self.host_ip)
            elif self.joint_num == 7:
                self.robot = rokae_sdk_api.ArRobot(self.robot_ip, self.host_ip)

            logger.info("连接机械臂成功")
            robot_info = self.get_robot_info()
            self.robot_type = str(robot_info["type"])
            actual_joint_num = int(robot_info["joint_num"])
            if actual_joint_num != self.joint_num:
                raise RuntimeError(
                    "配置关节数与控制器不一致: "
                    f"joint_num={self.joint_num}, robotInfo.joint_num={actual_joint_num}"
                )
            self._configure_joint_coupling_limit()
            self._load_joint_position_limits()

            # 标定力传感器
            self._calibrate_force_sensor()

            # 切换到自动模式并上电
            logger.info("切换到自动模式...")
            self.robot.setOperateMode(rokae_sdk_api.OperateMode.automatic, self.ec)
            if self.ec.get("ec", 0) != 0:
                logger.warning(f"切换到自动模式失败，错误代码: {self.ec}")

            # 设置实时控制参数
            logger.info("设置实时控制参数...")
            self.robot.setRtNetworkTolerance(80, self.ec)
            self.robot.setMotionControlMode(
                rokae_sdk_api.MotionControlMode.RtCommandMode, self.ec, False
            )
            self.robot.setPowerState(True, self.ec)
            self.rtCon = self.robot.getRtMotionController()
            logger.info("实时控制器获取成功")

            # self.rtCon.setFilterFrequency(self.FILTER_JOI_FREQ, 
            #                               self.FILTER_CART_FREQ, 
            #                               self.FILTER_TORQUE_FREQ, 
            #                               self.ec)
            # logger.info("机器人控制器滤波截止频率摄制完成")

            self._apply_toolset()

            # 设置阻抗参数
            self._setup_impedance()

            # 打开 RS485 通信并输出 24V 供电
            self.robot.setxPanelRS485(opt=3, if_rs485=True, ec=self.ec)

            # 更新笛卡尔和关节位置
            self.update_cart_and_joint_pos()

            logger.info("RokaeServer 初始化完成")

        except Exception as e:
            logger.error(f"RokaeServer 初始化失败: {e}")
            raise RuntimeError(f"机器人初始化失败: {e}") from e

    def _calibrate_force_sensor(self) -> None:
        """标定力传感器"""
        self.robot.setToolset(self.toolset, self.ec)
        self.robot.calibrateForceSensor(all_axes=True, axis_index=0, ec=self.ec)
        time.sleep(0.2)
        logger.info("force sensor calibrate error code: %s", self.ec)

    def _apply_toolset(self) -> None:
        """设置工具集：robot.setToolset + rtCon.setEndEffectorFrame + rtCon.setLoad"""
        self.robot.setToolset(self.toolset, self.ec)
        end_frame = pose_to_T(list(self.toolset.end.trans) + list(self.toolset.end.rpy))
        self.rtCon.setEndEffectorFrame(end_frame.flatten().tolist(), self.ec)
        self.rtCon.setLoad(self.toolset.load, self.ec)

    def _setup_impedance(self) -> None:
        """设置阻抗参数"""
        logger.info("设置阻抗模式...")

        if self.joint_num == 6:
            self.joint_impedance_factor: List[float] = self.JOINT_IMPEDANCE_6DOF.copy()
        else:  # joint_num == 7
            self.joint_impedance_factor = self.JOINT_IMPEDANCE_7DOF.copy()

        self.cart_impedance_factor: List[float] = self.CART_IMPEDANCE.copy()

    def _read_joint_pos_from_robot(self) -> np.ndarray:
        """读取当前关节角（弧度）。SDK ``jointPos`` 可能长于 ``joint_num``，仅取前 N 轴。"""
        q = np.array(self.robot.jointPos(self.ec), dtype=np.float64)
        if q.size < self.joint_num:
            raise RuntimeError(
                f"jointPos 长度 {q.size} 小于配置的 joint_num={self.joint_num}"
            )
        return q[: self.joint_num].copy()

    def _load_joint_position_limits(self) -> None:
        """读取控制器软限位，并在内侧生成供 IK/实时命令使用的安全限位。"""
        try:
            soft_limits = rokae_sdk_api.PyTypeVectorArrayDouble2()
            self.ec.clear()
            self.robot.getSoftLimit(soft_limits, self.ec)
            if self.ec.get("ec", 0) != 0:
                raise RuntimeError(f"getSoftLimit failed, ec={self.ec}")

            limits = np.asarray(soft_limits.content(), dtype=np.float64)
            if limits.ndim != 2 or limits.shape[0] < self.joint_num or limits.shape[1] != 2:
                raise ValueError(
                    f"unexpected soft-limit shape {limits.shape}, expected ({self.joint_num}, 2)"
                )
            limits = limits[: self.joint_num]
            lower = limits[:, 0].copy()
            upper = limits[:, 1].copy()
            if not np.all(np.isfinite(limits)) or np.any(upper <= lower):
                raise ValueError(f"invalid controller soft limits: {limits.tolist()}")

            margin = float(self.JOINT_POSITION_LIMIT_MARGIN)
            safe_lower = lower + margin
            safe_upper = upper - margin
            if np.any(safe_upper <= safe_lower):
                raise ValueError(
                    f"soft limits are too narrow for {margin:.6f} rad margin: {limits.tolist()}"
                )

            ik_inset = float(self.JOINT_POSITION_IK_INSET)
            ik_lower = safe_lower + ik_inset
            ik_upper = safe_upper - ik_inset
            if np.any(ik_upper <= ik_lower):
                raise ValueError(
                    "safe limits are too narrow for the IK inset "
                    f"{ik_inset:.6f} rad: {limits.tolist()}"
                )

            self.joint_position_lower_limits = lower
            self.joint_position_upper_limits = upper
            self.safe_joint_position_lower_limits = safe_lower
            self.safe_joint_position_upper_limits = safe_upper
            self.ik_joint_position_lower_limits = ik_lower
            self.ik_joint_position_upper_limits = ik_upper
        except Exception as exc:
            logger.warning("读取控制器关节软限位失败，将不启用动态位置保护: %s", exc)

    def get_joint_position_limits(self) -> Dict[str, object] | None:
        """返回控制器原始软限位和带安全余量的命令限位（单位 rad）。"""
        if self.safe_joint_position_lower_limits is None:
            return None
        result: Dict[str, object] = {
            "lower": self.joint_position_lower_limits.tolist(),
            "upper": self.joint_position_upper_limits.tolist(),
            "safe_lower": self.safe_joint_position_lower_limits.tolist(),
            "safe_upper": self.safe_joint_position_upper_limits.tolist(),
            "ik_lower": self.ik_joint_position_lower_limits.tolist(),
            "ik_upper": self.ik_joint_position_upper_limits.tolist(),
            "margin": float(self.JOINT_POSITION_LIMIT_MARGIN),
            "ik_inset": float(self.JOINT_POSITION_IK_INSET),
        }
        if self.joint_coupling_limit is not None:
            result["coupling"] = self.joint_coupling_limit.to_dict(
                safe_inset=self.JOINT_POSITION_LIMIT_MARGIN,
                ik_inset=(
                    self.JOINT_POSITION_LIMIT_MARGIN + self.JOINT_POSITION_IK_INSET
                ),
            )
        return result

    def _clip_joint_position_target(self, target: np.ndarray) -> np.ndarray:
        """将关节目标限制在控制器软限位内侧；限位只阻止继续向外。"""
        if not np.all(np.isfinite(target)):
            raise ValueError(f"关节目标包含非有限值: {target.tolist()}")
        if self.safe_joint_position_lower_limits is None:
            return target
        clipped = np.clip(
            target,
            self.safe_joint_position_lower_limits,
            self.safe_joint_position_upper_limits,
        )
        if self.joint_coupling_limit is not None:
            indices = self.joint_coupling_limit.joint_indices
            clipped[list(indices)] = self.joint_coupling_limit.project(
                clipped[list(indices)], self.JOINT_POSITION_LIMIT_MARGIN
            )
        if not np.allclose(clipped, target, rtol=0.0, atol=1e-12):
            now = time.monotonic()
            if now - self._last_joint_limit_warning_time >= 1.0:
                indices = np.flatnonzero(np.abs(clipped - target) > 1e-12)
                details = [
                    {
                        "joint": int(i + 1),
                        "requested_deg": round(float(np.rad2deg(target[i])), 3),
                        "clipped_deg": round(float(np.rad2deg(clipped[i])), 3),
                    }
                    for i in indices
                ]
                logger.warning("关节目标触及安全限位，已截断而不中止实时控制: %s", details)
                self._last_joint_limit_warning_time = now
        return clipped

    def _clip_joint_position_command(self, command: np.ndarray) -> np.ndarray:
        """最终命令只做控制器边界兜底，避免把边界外的当前姿态瞬间拉到安全线。"""
        if not np.all(np.isfinite(command)):
            raise ValueError(f"关节命令包含非有限值: {command.tolist()}")
        if self.joint_position_lower_limits is None:
            return command
        epsilon = 1e-7
        clipped = np.clip(
            command,
            self.joint_position_lower_limits + epsilon,
            self.joint_position_upper_limits - epsilon,
        )
        if self.joint_coupling_limit is not None:
            indices = self.joint_coupling_limit.joint_indices
            clipped[list(indices)] = self.joint_coupling_limit.project(
                clipped[list(indices)], epsilon
            )
        return clipped

    @property
    def is_in_realtime_loop(self) -> bool:
        """检查是否在实时控制循环中
        
        Returns:
            如果在实时控制循环中返回 True，否则返回 False
        """
        return self.__in_realtime_loop

    def get_robot_info(self) -> Dict[str, Any]:
        """读取控制器机型信息（对应 SDK ``robot.robotInfo``）。"""
        if not hasattr(self, "robot") or self.robot is None:
            raise RuntimeError("Robot not connected; initialize server first")
        self.ec.clear()
        info = self.robot.robotInfo(self.ec)
        if self.ec.get("ec", 0) != 0:
            raise RuntimeError(f"robotInfo failed, ec={self.ec}")
        return {
            "id": info.id,
            "version": info.version,
            "type": str(info.type),
            "joint_num": int(info.joint_num),
            "mac": info.mac,
            "robot_ip": self.robot_ip,
        }

    def start_realtime_loop(
        self,
        rt_control_mode: RtControllerMode,
        callback_mode: Union[str, CallbackMode],
    ) -> None:
        """启动实时控制循环
        
        Args:
            rt_control_mode: 实时控制模式
            callback_mode: 回调模式，"cart_pos"、"cart_vel" 或 "joint_pos"
        
        Raises:
            ValueError: 如果回调模式无效
        """
        if self.is_in_realtime_loop:
            logger.warning("实时控制循环已在运行中")
            return

        # 标准化 callback_mode
        if isinstance(callback_mode, CallbackMode):
            callback_mode = callback_mode.value
        elif callback_mode not in ["cart_pos", "cart_vel", "joint_pos"]:
            raise ValueError(
                f"无效的回调模式: {callback_mode}, "
                f"必须是 'cart_pos'、'cart_vel' 或 'joint_pos'"
            )

        self.rt_control_mode = rt_control_mode
        self.callback_mode = callback_mode

        # 如果之前有终止标志，先停止
        if self.__terminate_realtime_loop:
            logger.info("停止之前的实时控制循环")
            self.__terminate_realtime_loop = False
            self.rtCon.stopLoop()
            self.robot.stopReceiveRobotState()

        if self.rtCon is None:
            self._enter_rt_command_mode()

        self._apply_toolset()

        # 初始化位置
        self.update_cart_and_joint_pos()
        if callback_mode == CallbackMode.JOINT_POS.value:
            self._joint_ref = self.joint_pos_feedback.copy()
            self.joint_target_buffer.clear()
            self.joint_interp_remain_step = 0
            self.interpolate_num = 0
            self.target_joint_pos = self._joint_ref.copy()
            self.joint_interp_start_pos = self._joint_ref.copy()
            self.joint_pos_fir_filter.reset(self._joint_ref.copy())
        elif callback_mode == CallbackMode.CART_POS.value:
            self._cart_ref = self.cart_pos_feedback.copy()
            self.cart_target_buffer.clear()
            self.cart_interp_remain_step = 0
            self.interpolate_num = 0
            self.target_cart_pos = self._cart_ref.copy()
            self.cart_interp_start_pos = self._cart_ref.copy()
            self.cart_pos_fir_filter.reset(self._cart_ref.copy())

        # 启动接收机器人状态
        read_data_names: List[str] = [
            "q_m", "q_c", "dq_m", "pos_abc_m", "pos_vel_m", "tau_ext_base"
        ]
        if self.joint_num == 7:
            read_data_names.append("psi_m")

        # 设置阻抗模式
        if rt_control_mode == RtControllerMode.cartesianImpedance:
            self.rtCon.setCartesianImpedance(self.cart_impedance_factor, self.ec)
        elif rt_control_mode == RtControllerMode.jointImpedance:
            self.rtCon.setJointImpedance(self.joint_impedance_factor, self.ec)

        # 启动运动控制
        self.robot.startReceiveRobotState(
            timedelta(milliseconds=self.ROBOT_STATE_RECEIVE_TIME_DELTA), read_data_names
        )
        self._start_state_update_loop()
        try:
            self.rtCon.startMove(rt_control_mode)
            if self.rt_control_mode == RtControllerMode.cartesianPosition or self.rt_control_mode == RtControllerMode.cartesianImpedance:
                self.rtCon.setControlLoopCar(self._create_callback(callback_mode))
            elif self.rt_control_mode == RtControllerMode.jointPosition or self.rt_control_mode == RtControllerMode.jointImpedance:
                self.rtCon.setControlLoopJoi(self._create_callback(callback_mode))

            self.rtCon.startLoop(False)
        except Exception:
            self._stop_state_update_loop()
            self.robot.stopReceiveRobotState()
            raise

        self.__in_realtime_loop = True

        logger.info(
            f"实时控制循环已启动: 控制模式={rt_control_mode}, "
            f"回调模式={callback_mode}"
        )

    def _configure_joint_coupling_limit(self) -> None:
        """Enable the configured J6/J7 polygon only for an actual AR robot."""
        self.joint_coupling_limit = None
        if self._joint_coupling_vertices is None:
            return
        if not is_ar_robot_type(self.robot_type):
            logger.warning(
                "机型 %s 不是 AR，忽略 joint_coupling_vertices，继续使用逐轴软限位",
                self.robot_type,
            )
            return
        if self.joint_num != 7:
            raise ValueError(
                f"AR J6/J7 coupling limit requires 7 joints, got {self.joint_num}"
            )
        self.joint_coupling_limit = SymmetricJointCouplingLimit(
            self._joint_coupling_vertices
        )
        logger.info("AR 机型 %s 已启用 J6/J7 耦合限位", self.robot_type)

    def _start_state_update_loop(self) -> None:
        """启动独立状态读取线程，避免在实时 callback 内阻塞读状态。"""
        if self.__state_update_thread is not None and self.__state_update_thread.is_alive():
            return
        self.__state_update_stop_event.clear()
        self.__state_update_thread = Thread(
            target=self._state_update_worker,
            daemon=True,
            name="rokae-state-update",
        )
        self.__state_update_thread.start()

    def _stop_state_update_loop(self) -> None:
        """停止独立状态读取线程。"""
        self.__state_update_stop_event.set()
        if self.__state_update_thread is not None:
            self.__state_update_thread.join(timeout=max(1.0, self.STATE_UPDATE_PERIOD * 5))
            if self.__state_update_thread.is_alive():
                raise RuntimeError("状态读取线程未能在超时内退出")
            self.__state_update_thread = None

    def _state_update_worker(self) -> None:
        """按 STATE_UPDATE_PERIOD 周期更新反馈状态，更新耗时计入周期内。"""
        next_update_time = time.perf_counter()
        while not self.__state_update_stop_event.is_set():
            try:
                self._update_proprioceptive_data()
            except Exception:
                logger.exception("状态读取线程异常")

            next_update_time += self.STATE_UPDATE_PERIOD
            sleep_time = next_update_time - time.perf_counter()
            if sleep_time > 0:
                self.__state_update_stop_event.wait(sleep_time)
            else:
                next_update_time = time.perf_counter()

    def update_cart_and_joint_pos(self) -> None:
        """初始化笛卡尔和关节位置, 不要在回调函数中调用"""
        cart_pos_feedback_flan_in_base = np.array(
            self.robot.posture(
                rokae_sdk_api.CoordinateType.flangeInBase, self.ec
            ),
            dtype=np.float64
        )
        tool_in_flan = pose_to_T(self.toolset.end.trans + self.toolset.end.rpy)
        cart_pos_feedback_end_in_base: np.ndarray = pose_to_T(cart_pos_feedback_flan_in_base) @ tool_in_flan
        self.cart_pos_feedback = T_to_pose(cart_pos_feedback_end_in_base)
        self.cart_pos_cmd = self.cart_pos_feedback.copy()
        self.target_cart_pos = self.cart_pos_feedback.copy()
        logger.debug(f"初始笛卡尔位置: {self.cart_pos_cmd}")

        self.joint_pos_feedback = self._read_joint_pos_from_robot()
        self.joint_pos_cmd = self.joint_pos_feedback.copy()
        self.target_joint_pos = self.joint_pos_feedback.copy()
        self.joint_interp_remain_step = 0
        self.interpolate_num = 0
        self.joint_target_buffer.clear()
        self.cart_interp_remain_step = 0
        self.cart_target_buffer.clear()
        self._cart_ref = self.cart_pos_feedback.copy()

        self.target_cart_vel = np.zeros(6, dtype=np.float64)

        if self.joint_num == 7:
            cart_posture = self.robot.cartPosture(
                rokae_sdk_api.CoordinateType.flangeInBase, self.ec
            )
            self.target_psi = float(cart_posture.elbow)

    def stop_realtime_loop(self) -> None:
        """停止实时控制循环"""
        if not self.__in_realtime_loop:
            logger.warning("实时控制循环未在运行")
            return
        if self.__terminate_realtime_loop:
            logger.warning("实时控制循环正在终止")
            return

        self.__terminate_realtime_loop = True
        self.__in_realtime_loop = False
        try:
            time.sleep(0.1)
            self.rtCon.stopLoop()
        finally:
            try:
                self._stop_state_update_loop()
            finally:
                self.robot.stopReceiveRobotState()
        logger.info("实时控制循环已停止")

    def _stop_realtime_if_needed(self) -> None:
        if not self.is_in_realtime_loop:
            return

        self.stop_realtime_loop()

    def _disconnect_rt_network(self) -> None:
        """关闭 RCI 网络端口，避免重新进入实时模式时 reconnect 失败。"""
        if not hasattr(self, "rtCon") or self.rtCon is None:
            return
        try:
            self.rtCon.disconnectNetwork()
            logger.info("RT network disconnected")
        except RuntimeError as exc:
            logger.warning("disconnectNetwork failed or already disconnected: %s", exc)

    def _wait_robot_idle(self, timeout: float = NRT_MOVE_TIMEOUT) -> None:
        """等待 NRT 运动结束。"""
        deadline = time.time() + timeout
        state = rokae_sdk_api.OperationState.unknown
        while time.time() < deadline:
            self.ec.clear()
            state = self.robot.operationState(self.ec)
            if state in (
                rokae_sdk_api.OperationState.idle,
                rokae_sdk_api.OperationState.unknown,
            ):
                return
            time.sleep(0.1)
        raise TimeoutError(f"NRT motion did not become idle within {timeout}s, state={state}")

    def _enter_nrt_command_mode(self) -> None:
        """干净退出实时控制并进入 NRT command mode。"""
        self._stop_realtime_if_needed()
        self._disconnect_rt_network()
        self.rtCon = None

        self.ec.clear()
        if self.robot.operateMode(self.ec) != rokae_sdk_api.OperateMode.automatic:
            self.robot.setOperateMode(rokae_sdk_api.OperateMode.automatic, self.ec)
        self.robot.setMotionControlMode(
            rokae_sdk_api.MotionControlMode.NrtCommandMode, self.ec, False
        )
        self.robot.moveReset(self.ec)
        logger.info("已进入 NRT command mode，错误码: %s", self.ec)

    def _enter_rt_command_mode(self) -> None:
        """恢复 RT command mode 并刷新 RT controller。"""
        self.ec.clear()
        if self.robot.operateMode(self.ec) != rokae_sdk_api.OperateMode.automatic:
            self.robot.setOperateMode(rokae_sdk_api.OperateMode.automatic, self.ec)
        self.robot.setRtNetworkTolerance(80, self.ec)
        self.robot.setMotionControlMode(
            rokae_sdk_api.MotionControlMode.RtCommandMode, self.ec, False
        )
        self.robot.setPowerState(True, self.ec)
        self.rtCon = self.robot.getRtMotionController()
        logger.info("已恢复 RT command mode，错误码: %s", self.ec)

    def _switch_motion_mode_to_idle(self) -> None:
        self.robot.setMotionControlMode(rokae_sdk_api.MotionControlMode.Idle, self.ec, False)
        logger.info("[shutdown] 已切换到 Idle 模式")

    def _switch_operate_mode_to_manual(self) -> None:
        self.robot.setOperateMode(rokae_sdk_api.OperateMode.manual, self.ec)
        logger.info("[shutdown] 已切换到手动模式")

    def _disable_tool_power(self) -> None:
        self.robot.setxPanelRS485(opt=3, if_rs485=False, ec=self.ec)
        logger.info("[shutdown] 末端24V已关闭")

    def _power_off_robot(self) -> None:
        self.robot.setPowerState(False, self.ec)
        logger.info("[shutdown] 机器人已下电")

    def shutdown_robot(self) -> None:
        """安全关闭机器人：停实时、退模式、切手动、关24V并下电（幂等）。"""
        with self._shutdown_lock:
            if self._shutdown_done:
                logger.info("[shutdown] 已执行过，跳过重复关闭")
                return
            self._shutdown_done = True

        logger.info("[shutdown] 开始执行安全关机流程")
        self._stop_realtime_if_needed()
        self._switch_motion_mode_to_idle()
        self._switch_operate_mode_to_manual()
        self._disable_tool_power()
        self._power_off_robot()
        logger.info("[shutdown] 安全关机流程结束")

    def reset_position(self) -> None:
        """重置机器人到配置的关节位置"""
        logger.info("重置机器人位置...")

        rt_control_mode = self.rt_control_mode
        callback_mode = self.callback_mode

        self._enter_nrt_command_mode()
        cmd = rokae_sdk_api.MoveAbsJCommand(
            JointPosition(self.reset_joint_pos.tolist()),
            self.NRT_MOVE_J_SPEED,
            self.NRT_MOVE_ZONE,
        )
        cmd_id = rokae_sdk_api.PyString()
        self.robot.moveAppend([cmd], cmd_id, self.ec)
        logger.info("NRT MoveAbsJ append 完成，cmd_id=%s，错误码: %s", cmd_id.content(), self.ec)
        self.robot.moveStart(self.ec)
        if self.ec.get("ec", 0) != 0:
            raise RuntimeError(f"NRT MoveAbsJ start failed, ec={self.ec}")
        self._wait_robot_idle()
        self.robot.moveReset(self.ec)
        self.update_cart_and_joint_pos()
        logger.info("NRT MoveAbsJ reset 完成，错误码: %s", self.ec)

        if rt_control_mode is not None and callback_mode is not None:
            logger.info("重新启动实时控制循环")
            self._enter_rt_command_mode()
            self.start_realtime_loop(rt_control_mode, callback_mode)

    def _update_proprioceptive_data(self) -> None:
        """更新本体感知数据（关节角度、位置、速度等）"""
        self.robot.updateRobotState(timedelta(milliseconds=int(self.STATE_UPDATE_PERIOD * 1000))) # todo: 确定是否需要删除

        # 获取状态数据
        self.robot.getStateData("q_m", self.__joint_pos_feedback, self.joint_num)  # rad
        self.robot.getStateData("q_c", self.__joint_pos_cmd, self.joint_num)  # rad
        self.robot.getStateData("dq_m", self.__joint_vel_feedback, self.joint_num)  # rad/s
        self.robot.getStateData("pos_abc_m", self.__cart_pos_feedback, 6)  # m
        self.robot.getStateData("pos_vel_m", self.__cart_vel_feedback, 6)  # m/s
        self.robot.getStateData("tau_ext_base", self.__ext_wrench, 6)  # Nm

        if self.joint_num == 7:
            self.robot.getStateData("psi_m", self.__psi)

        # 转换为 numpy array
        self.joint_pos_feedback = np.array(self.__joint_pos_feedback.content(), dtype=np.float64)
        self.joint_vel_feedback = np.array(self.__joint_vel_feedback.content(), dtype=np.float64)
        self.cart_pos_feedback = np.array(self.__cart_pos_feedback.content(), dtype=np.float64)
        self.cart_vel_feedback = np.array(self.__cart_vel_feedback.content(), dtype=np.float64)
        self.ext_wrench = np.array(self.__ext_wrench.content(), dtype=np.float64)

        # 当回调不是关节位置回调时，更新关节位置命令
        # if self.callback_mode != CallbackMode.JOINT_POS.value:
        #     self.joint_pos_cmd = np.array(self.__joint_pos_cmd.content(), dtype=np.float64)  # todo:测试实机上的值是否正确

        if self.joint_num == 7:
            self.psi = float(self.__psi.content())
        else:
            self.psi = 0.0  # 非7轴机器人时，psi 固定为 0.0

    @staticmethod
    def _interp_cart_pose(
        start: np.ndarray, target: np.ndarray, ratio: float
    ) -> np.ndarray:
        """笛卡尔位姿分段插值：平移线性，旋转沿 SO(3) 测地线。"""
        ratio = min(max(float(ratio), 0.0), 1.0)
        pose = np.zeros(6, dtype=np.float64)
        pose[:3] = start[:3] + ratio * (target[:3] - start[:3])
        R_start = R.from_euler("xyz", start[3:], degrees=False)
        R_target = R.from_euler("xyz", target[3:], degrees=False)
        R_ref = R_start * R.from_rotvec((R_start.inv() * R_target).as_rotvec() * ratio)
        pose[3:] = R_ref.as_euler("xyz", degrees=False)
        return pose

    def _create_callback(
        self, callback_mode: str
    ) -> Union[Callable[[], CartesianPosition], Callable[[], JointPosition]]:
        """创建回调函数
        
        Args:
            callback_mode: 回调模式，"cart_pos"、"cart_vel" 或 "joint_pos"
        
        Returns:
            回调函数
        
        Raises:
            ValueError: 如果回调模式无效
        """
        if callback_mode not in ["cart_pos", "cart_vel", "joint_pos"]:
            raise ValueError(
                f"无效的回调模式: {callback_mode}, "
                f"必须是 'cart_pos'、'cart_vel' 或 'joint_pos'"
            )

        def cart_pos_callback() -> CartesianPosition:
            """笛卡尔位置回调：buffer 延后一周期 + 分段插值 + 两级 FIR 平滑。"""
            last_cart_pos = self.cart_pos_cmd.copy()
            last_cart_vel = self.cart_vel_cmd.copy()

            with self.lock:
                if self.cart_interp_remain_step <= 0 and len(self.cart_target_buffer) >= 2:
                    delayed_target = self.cart_target_buffer.popleft()
                    self.target_cart_pos = delayed_target.pos.copy()
                    self.interpolate_num = delayed_target.steps
                    self.cart_interp_remain_step = self.interpolate_num
                    self.cart_interp_start_pos = self._cart_ref.copy()

                remain_step = self.cart_interp_remain_step
                interp_num = self.interpolate_num
                cart_interp_start_pos = self.cart_interp_start_pos.copy()
                target_cart_pos = self.target_cart_pos.copy()
                if remain_step > 0:
                    self.cart_interp_remain_step = remain_step - 1

            if remain_step > 0:
                current_step = interp_num - remain_step + 1
                ratio = min(float(current_step) / interp_num, 1.0)
                cart_ref = self._interp_cart_pose(
                    cart_interp_start_pos, target_cart_pos, ratio
                )
                with self.lock:
                    self._cart_ref = cart_ref.copy()
            else:
                cart_ref = self._cart_ref.copy()

            self.cart_pos_cmd = self.cart_pos_fir_filter.update(cart_ref)

            self.cart_pos_cmd, self.cart_vel_cmd = self._cart_vel_saturate(
                current_cart_pos=last_cart_pos,
                last_cart_vel=last_cart_vel,
                target_cart_pos=self.cart_pos_cmd,
                period=self.CONTROL_PERIOD,
                v_lin_max=self.MAX_LINEAR_VEL,
                v_ang_max=self.MAX_ANGULAR_VEL,
                a_lin_max=self.MAX_LINEAR_ACC,
                a_ang_max=self.MAX_ANGULAR_ACC,
            )
            self.cart_pos_fir_filter.sync_output(self.cart_pos_cmd)

            # 更新笛卡尔位置命令的SDK类型
            cart_pos_cmd_rokae = CartesianPosition(pose_to_T(self.cart_pos_cmd).flatten().tolist())

            if self.joint_num == 7:
                cart_pos_cmd_rokae.hasElbow = True
                # 注意：如果臂角（elbow）也剧烈抖动，这里同样可以对 target_psi 做 EMA 平滑
                cart_pos_cmd_rokae.elbow = self.target_psi

            if self.__terminate_realtime_loop:
                cart_pos_cmd_rokae.setFinished()
                self.__terminate_realtime_loop = False
                logger.debug("实时控制循环已终止")

            return cart_pos_cmd_rokae

        def cart_vel_callback() -> CartesianPosition:
            """笛卡尔速度回调函数, 返回值为末端相对于基座标系的位姿"""
            # 速度命令超时处理
            self.__last_vel_cmd_time += self.CONTROL_PERIOD
            if self.__last_vel_cmd_time > self.CART_VEL_TIMEOUT:
                self.target_cart_vel = np.zeros(6, dtype=np.float64)

            # 更新笛卡尔位置命令
            self.cart_pos_cmd[0:3] += self.target_cart_vel[0:3] * self.CONTROL_PERIOD

            # 计算新的姿态
            R_cur = R.from_euler("xyz", self.cart_pos_cmd[3:6])
            R_rot = R.from_rotvec(self.target_cart_vel[3:6] * self.CONTROL_PERIOD)
            R_cmd = R_rot * R_cur
            self.cart_pos_cmd[3:6] = R_cmd.as_euler("xyz", degrees=False)

            # 更新笛卡尔位置命令的SDK类型
            cart_pos_cmd_rokae = CartesianPosition(pose_to_T(self.cart_pos_cmd).flatten().tolist())

            if self.joint_num == 7:
                cart_pos_cmd_rokae.hasElbow = True
                cart_pos_cmd_rokae.elbow = self.target_psi

            if self.__terminate_realtime_loop:
                cart_pos_cmd_rokae.setFinished()
                self.__terminate_realtime_loop = False
                logger.debug("实时控制循环已终止")

            return cart_pos_cmd_rokae

        def joint_pos_callback() -> JointPosition:
            """关节位置回调函数：使用两级 FIR 平滑轨迹"""
            last_joint_pos = self.joint_pos_cmd.copy()
            last_joint_vel = self.joint_vel_cmd.copy()

            with self.lock:
                if self.joint_interp_remain_step <= 0 and len(self.joint_target_buffer) >= 2:
                    delayed_target = self.joint_target_buffer.popleft()
                    self.target_joint_pos = delayed_target.pos.copy()
                    self.interpolate_num = delayed_target.steps
                    self.joint_interp_remain_step = self.interpolate_num
                    self.joint_interp_start_pos = self._joint_ref.copy()

                remain_step = self.joint_interp_remain_step
                interp_num = self.interpolate_num
                joint_interp_start_pos = self.joint_interp_start_pos.copy()
                target_joint_pos = self.target_joint_pos.copy()
                if remain_step > 0:
                    self.joint_interp_remain_step = remain_step - 1

            if remain_step > 0:
                current_step = interp_num - remain_step + 1
                ratio = min(float(current_step) / interp_num, 1.0)
                joint_ref = (
                    joint_interp_start_pos
                    + ratio * (target_joint_pos - joint_interp_start_pos)
                )
                with self.lock:
                    self._joint_ref = joint_ref.copy()
            else:
                joint_ref = self._joint_ref.copy()

            # 1. 关节角度增量 FIR 平滑
            self.joint_pos_cmd = self.joint_pos_fir_filter.update(joint_ref)
            # self.joint_pos_cmd = joint_ref

            # # 2. 速度和加速度极限饱和截断
            # self.joint_pos_cmd = self._joint_vel_saturate(
            #     last_joint_pos=last_joint_pos,
            #     last_joint_vel=last_joint_vel,
            #     target_joint_pos=self.joint_pos_cmd,
            #     period=self.CONTROL_PERIOD,
            #     max_joint_vel=np.full(self.joint_num, self.MAX_JOINT_VEL, dtype=np.float64),
            #     max_joint_acc=np.full(self.joint_num, self.MAX_JOINT_ACC, dtype=np.float64),
            # )
            self.joint_pos_cmd = self._clip_joint_position_command(self.joint_pos_cmd)
            self.joint_pos_fir_filter.sync_output(self.joint_pos_cmd)

            # 更新内部命令速度估计，供下一次加速度约束使用
            self.joint_vel_cmd = (self.joint_pos_cmd - last_joint_pos) / self.CONTROL_PERIOD

            joint_pos_cmd_rokae: JointPosition = JointPosition(joints=self.joint_pos_cmd.tolist())

            if self.__terminate_realtime_loop:
                joint_pos_cmd_rokae.setFinished()
                self.__terminate_realtime_loop = False
                logger.debug("实时控制循环已终止")

            return joint_pos_cmd_rokae
            # [debug end]

        # 返回对应的回调函数
        callback_map: Dict[str, Callable] = {
            "cart_pos": cart_pos_callback,
            "cart_vel": cart_vel_callback,
            "joint_pos": joint_pos_callback,
        }

        return callback_map[callback_mode]

    def set_target_joint_pos(self, target_joint_pos: np.ndarray, interpolate_time: float) -> None:
        """设置目标关节位置
        
        Args:
            target_joint_pos: 目标关节位置数组（弧度）
            interpolate_time: 插值总时间（秒），由上层周期（如 1.0 / fps）决定
        """
        if target_joint_pos.shape != (self.joint_num,):
            raise ValueError(
                f"关节位置数组长度应为 {self.joint_num}, "
                f"当前长度: {target_joint_pos.shape[0]}"
            )

        interpolate_num = max(1, int(round(interpolate_time / self.CONTROL_PERIOD)))

        with self.lock:
            target_joint_pos = np.array(target_joint_pos, dtype=np.float64)
            target_joint_pos = self._clip_joint_position_target(target_joint_pos)
            self.joint_target_buffer.append(
                JointTargetPoint(
                    pos=target_joint_pos,
                    steps=interpolate_num,
                    recv_time=time.perf_counter(),
                )
            )

    def set_target_cart_pos(self, target_cart_pos: np.ndarray, interpolate_time: float) -> None:
        """设置目标笛卡尔位置
        
        Args:
            target_cart_pos: 目标笛卡尔位置 [x, y, z, rx, ry, rz]（米，弧度）, 末端相对于基座标系
            interpolate_time: 插值总时间（秒），由上层周期（如 1.0 / fps）决定
        """
        if target_cart_pos.shape != (6,):
            raise ValueError(
                f"笛卡尔位置数组长度应为 6，当前长度: {target_cart_pos.shape[0]}"
            )

        interpolate_num = max(1, int(round(interpolate_time / self.CONTROL_PERIOD)))

        with self.lock:
            target_cart_pos = np.array(target_cart_pos, dtype=np.float64)
            self.cart_target_buffer.append(
                CartTargetPoint(
                    pos=target_cart_pos,
                    steps=interpolate_num,
                    recv_time=time.perf_counter(),
                )
            )

    def set_target_cart_vel(self, target_cart_vel: np.ndarray) -> None:
        """设置目标笛卡尔速度
        
        Args:
            target_cart_vel: 目标笛卡尔速度 [vx, vy, vz, wx, wy, wz]（米/秒，弧度/秒）, 末端相对于基座标系
        """
        if target_cart_vel.shape != (6,):
            raise ValueError(
                f"笛卡尔速度数组长度应为 6，当前长度: {target_cart_vel.shape[0]}"
            )

        self.__last_vel_cmd_time = 0.0
        with self.lock:
            self.target_cart_vel = np.array(target_cart_vel, dtype=np.float64)
            self.interpolate_num = 0

    def _joint_vel_saturate(
        self,
        last_joint_pos: np.ndarray,
        last_joint_vel: np.ndarray,
        target_joint_pos: np.ndarray,
        period: float,
        max_joint_vel: np.ndarray,
        max_joint_acc: np.ndarray,
    ) -> np.ndarray:
        """关节速度 + 加速度饱和函数
        
        Args:
            last_joint_pos: 上一时刻关节位置（弧度）
            last_joint_vel: 上一时刻关节速度（弧度/秒）
            target_joint_pos: 目标关节位置（弧度）
            period: 控制周期（秒）
            max_joint_vel: 最大关节速度（弧度/秒）
            max_joint_acc: 最大关节加速度（弧度/秒^2）
        
        Returns:
            饱和后的关节位置列表（弧度）
        """
        # 基于位置误差得到期望速度（无加速度约束）
        desired_vel = (target_joint_pos - last_joint_pos) / period
        vel_discount_factor = max(np.max(np.abs(desired_vel / max_joint_vel)), 1.0)
        desired_vel = desired_vel / vel_discount_factor

        # 先根据加速度限制对速度进行二次约束：v_new = v_last + a * dt，且 |a| <= max_acc
        # desired_acc = (desired_vel - last_joint_vel) / period
        # acc_discount_factor = max(np.max(np.abs(desired_acc / max_joint_acc)), 1.0)
        # desired_acc = desired_acc / acc_discount_factor
        # joint_vel = last_joint_vel + desired_acc * period

        # joint_pos = last_joint_pos + last_joint_vel * period + 0.5 * desired_acc * (period ** 2)
        joint_pos = last_joint_pos + desired_vel * period

        return joint_pos

    def _cart_vel_saturate(
        self,
        current_cart_pos: np.ndarray,
        last_cart_vel: np.ndarray,
        target_cart_pos: np.ndarray,
        period: float,
        v_lin_max: float,
        v_ang_max: float,
        a_lin_max: float,
        a_ang_max: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Cartesian velocity + acceleration saturation (SE(3) style)
        
        Args:
            current_cart_pos: current Cartesian pose [x, y, z, rx, ry, rz]
            last_cart_vel: last commanded Cartesian velocity [vx, vy, vz, wx, wy, wz]
            target_cart_pos: target Cartesian pose  [x, y, z, rx, ry, rz]
            period: control period [s]
            v_lin_max: max linear velocity [m/s]
            v_ang_max: max angular velocity [rad/s]
            a_lin_max: max linear acceleration [m/s^2]
            a_ang_max: max angular acceleration [rad/s^2]
        
        Returns:
            (Saturated Cartesian pose [x, y, z, rx, ry, rz],
             Saturated Cartesian velocity [vx, vy, vz, wx, wy, wz])
        """
        
        # =====================
        # Linear part
        # =====================
        delta_pos = target_cart_pos[:3] - current_cart_pos[:3]
        desired_v_lin = delta_pos / period
        lin_speed = np.linalg.norm(desired_v_lin)
        if lin_speed > v_lin_max:
            desired_v_lin = desired_v_lin / lin_speed * v_lin_max
        
        raw_a_lin = (desired_v_lin - last_cart_vel[:3]) / period
        if np.linalg.norm(raw_a_lin) > a_lin_max:
            raw_a_lin = raw_a_lin / np.linalg.norm(raw_a_lin) * a_lin_max
        v_lin = last_cart_vel[:3] + raw_a_lin * period
        if np.linalg.norm(v_lin) > v_lin_max:
            v_lin = v_lin / np.linalg.norm(v_lin) * v_lin_max
        
        pos_sat = current_cart_pos[:3] + v_lin * period
        
        # =====================
        # Angular part (SO(3))
        # =====================
        R_curr = R.from_euler("xyz", current_cart_pos[3:], degrees=False)
        R_target = R.from_euler("xyz", target_cart_pos[3:], degrees=False)
        
        # Relative rotation: from current to target (body frame)
        R_rel = R_curr.inv() * R_target
        rotvec = R_rel.as_rotvec()
        desired_v_ang_body = rotvec / period
        
        # last_cart_vel 为 base 系；转为 body 系后与 desired_v_ang_body 做加速度饱和
        last_v_ang_body = R_curr.inv().apply(last_cart_vel[3:])
        ang_speed = np.linalg.norm(desired_v_ang_body)
        if ang_speed > v_ang_max:
            desired_v_ang_body = desired_v_ang_body / ang_speed * v_ang_max
        
        raw_a_ang = (desired_v_ang_body - last_v_ang_body) / period
        if np.linalg.norm(raw_a_ang) > a_ang_max:
            raw_a_ang = raw_a_ang / np.linalg.norm(raw_a_ang) * a_ang_max
        v_ang_body = last_v_ang_body + raw_a_ang * period
        if np.linalg.norm(v_ang_body) > v_ang_max:
            v_ang_body = v_ang_body / np.linalg.norm(v_ang_body) * v_ang_max
        
        # Body 系积分：R_sat = R_curr * R_step
        R_step = R.from_rotvec(v_ang_body * period)
        R_sat = R_curr * R_step
        v_ang = R_curr.apply(v_ang_body)  # 输出 base 系供下一帧 last_cart_vel
        
        rpy_sat = R_sat.as_euler("xyz", degrees=False)
        
        # =====================
        # Output
        # =====================
        cart_pose_sat = np.zeros(6, dtype=np.float64)
        cart_pose_sat[:3] = pos_sat
        cart_pose_sat[3:] = rpy_sat
        
        # Normalize angles to [-pi, pi)
        cart_pose_sat[3:] = (cart_pose_sat[3:] + np.pi) % (2 * np.pi) - np.pi
        
        cart_vel_sat = np.zeros(6, dtype=np.float64)
        cart_vel_sat[:3] = v_lin
        cart_vel_sat[3:] = v_ang
        
        return cart_pose_sat, cart_vel_sat
