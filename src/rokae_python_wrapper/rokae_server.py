"""Rokae 机器人服务器

提供 Rokae 机器人的实时控制接口，支持关节位置、笛卡尔位置和速度控制。
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from datetime import timedelta
from enum import Enum
from math import pi as M_PI
from threading import Lock
from typing import Callable, Dict, List, Literal, Optional, Tuple, Union

import numpy as np
from scipy.spatial.transform import Rotation as R

from .grippers.gripper_server import GripperServer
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
    CART_VEL_TIMEOUT: float = 0.2  # 笛卡尔速度命令超时（秒）
    MAX_LINEAR_VEL: float = 0.2      # 最大线速度（米/秒）
    MAX_ANGULAR_VEL: float = 0.5     # 最大角速度（弧度/秒）
    MAX_LINEAR_ACC: float = 2.0      # 最大线加速度（米/秒^2）
    MAX_ANGULAR_ACC: float = 2.0     # 最大角加速度（弧度/秒^2）
    MAX_JOINT_VEL: float = M_PI / 2  # 最大关节速度（弧度/秒）
    MAX_JOINT_ACC: float = M_PI * 2     # 最大关节加速度（弧度/秒^2）

    # 阻抗参数
    JOINT_IMPEDANCE_6DOF: List[float] = [1500, 1500, 1500, 300, 300, 300]
    JOINT_IMPEDANCE_7DOF: List[float] = [1500, 1500, 1500, 1500, 300, 300, 300]
    CART_IMPEDANCE: List[float] = [1500, 1500, 1500, 300, 300, 300]

    # 默认工具参数（可被实例级参数覆盖）
    TOOL_MASS: float = 0.0
    TOOL_CENTER_OF_MASS: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_INERTIA_TENSOR: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_END_POS: np.ndarray = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
    TOOL_REF_POS: np.ndarray = np.zeros(6, dtype=np.float64)

    # [debug] 一阶低通滤波相关参数
    LOOKAHEAD_TIME: float = 0.05  # 50ms 前瞻平滑时间，值越大越平滑但延迟越高
    # [debug end]

    def __init__(
        self,
        robot_ip: str,
        host_ip: str,
        joint_num: Literal[6, 7],
        q_drag: np.ndarray,
        tool_mass: float | None = None,
        tool_center_of_mass: Optional[Union[List[float], np.ndarray]] = None,
        tool_inertia_tensor: Optional[Union[List[float], np.ndarray]] = None,
        tool_end_pos: Optional[Union[List[float], np.ndarray]] = None,
        tool_ref_pos: Optional[Union[List[float], np.ndarray]] = None,
    ) -> None:
        """初始化 RokaeServer
        
        Args:
            robot_ip: 机器人 IP 地址
            host_ip: 主机 IP 地址
            joint_num: 关节数量，必须是 6 或 7
            q_drag: 拖拽位姿（弧度），必须指定
        
        Raises:
            ValueError: 如果 q_drag 长度与 joint_num 不匹配
            RuntimeError: 如果机器人初始化失败
        """
        # 验证并转换 q_drag
        q_drag = np.array(q_drag, dtype=np.float64)
        if q_drag.shape[0] != joint_num:
            raise ValueError(
                f"拖拽位姿长度应为 {joint_num}，当前长度: {q_drag.shape[0]}"
            )

        self.robot_ip: str = robot_ip
        self.host_ip: str = host_ip
        self.joint_num: Literal[6, 7] = joint_num
        self.q_drag: np.ndarray = q_drag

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

        # 控制状态
        self.__terminate_realtime_loop: bool = False
        self.__in_realtime_loop: bool = False
        self.__last_vel_cmd_time: float = 0.0
        self.rt_control_mode: Optional[RtControllerMode] = None
        self.callback_mode: Optional[str] = None
        self.interpolate_num = 0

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
                self.robot = rokae_sdk_api.xMateErProRobot(self.robot_ip, self.host_ip)

            logger.info("连接机械臂成功")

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
                rokae_sdk_api.MotionControlMode.RtCommandMode, self.ec
            )
            self.robot.setPowerState(True, self.ec)
            self.rtCon = self.robot.getRtMotionController()
            logger.info("实时控制器获取成功")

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

    def _move_to_drag_pose(self) -> None:
        """移动到拖拽位姿"""
        logger.info("移动到拖拽位姿...")
        self.rtCon.MoveJ(0.1, self._read_joint_pos_from_robot().tolist(), self.q_drag.tolist())
        logger.info("拖拽位姿设置完成")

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

        self._apply_toolset()

        # 初始化位置
        self.update_cart_and_joint_pos()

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
            timedelta(milliseconds=1), read_data_names
        )
        self.rtCon.startMove(rt_control_mode)
        if self.rt_control_mode == RtControllerMode.cartesianPosition or self.rt_control_mode == RtControllerMode.cartesianImpedance:
            self.rtCon.setControlLoopCar(self._create_callback(callback_mode))
        elif self.rt_control_mode == RtControllerMode.jointPosition or self.rt_control_mode == RtControllerMode.jointImpedance:
            self.rtCon.setControlLoopJoi(self._create_callback(callback_mode))

        self.rtCon.startLoop(False)
        self.__in_realtime_loop = True

        logger.info(
            f"实时控制循环已启动: 控制模式={rt_control_mode}, "
            f"回调模式={callback_mode}"
        )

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
        time.sleep(0.1)
        self.rtCon.stopLoop()
        self.robot.stopReceiveRobotState()
        logger.info("实时控制循环已停止")

    def _stop_realtime_if_needed(self) -> None:
        if not self.is_in_realtime_loop:
            return

        self.stop_realtime_loop()

    def _switch_motion_mode_to_idle(self) -> None:
        self.robot.setMotionControlMode(rokae_sdk_api.MotionControlMode.Idle, self.ec)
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
        """重置机器人到拖拽位姿"""
        logger.info("重置机器人位置...")
        self.stop_realtime_loop()

        self.rtCon.MoveJ(0.5, self._read_joint_pos_from_robot().tolist(), self.q_drag.tolist())
        logger.info(f"MoveJ 完成，错误码: {self.ec}")

        if self.rt_control_mode is not None and self.callback_mode is not None:
            logger.info("重新启动实时控制循环")
            self.start_realtime_loop(self.rt_control_mode, self.callback_mode)

    def _update_proprioceptive_data(self) -> None:
        """更新本体感知数据（关节角度、位置、速度等）"""
        self.robot.updateRobotState(timedelta(milliseconds=1)) # todo: 确定是否需要删除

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
        if self.callback_mode != CallbackMode.JOINT_POS.value:
            self.joint_pos_cmd = np.array(self.__joint_pos_cmd.content(), dtype=np.float64)  # todo:测试实机上的值是否正确

        if self.joint_num == 7:
            self.psi = float(self.__psi.content())
        else:
            self.psi = 0.0  # 非7轴机器人时，psi 固定为 0.0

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
            """笛卡尔位置回调函数：使用一阶低通滤波（EMA）平滑轨迹"""
            self._update_proprioceptive_data()
            last_cart_pos = self.cart_pos_cmd.copy()
            last_cart_vel = self.cart_vel_cmd.copy()

            # 计算滤波系数 alpha (当 LOOKAHEAD_TIME 为 0 时，alpha=1，即无滤波直接跳转)
            alpha = self.CONTROL_PERIOD / (self.CONTROL_PERIOD + self.LOOKAHEAD_TIME)

            # 1. 笛卡尔平移平滑 (x, y, z)
            self.cart_pos_cmd[:3] = self.cart_pos_cmd[:3] + (self.target_cart_pos[:3] - self.cart_pos_cmd[:3]) * alpha

            # 2. 笛卡尔旋转平滑 (rx, ry, rz)，使用基于四元数/旋转向量的测地线插值，防止万向锁或欧拉角突变
            R_cur = R.from_euler("xyz", self.cart_pos_cmd[3:], degrees=False)
            R_tgt = R.from_euler("xyz", self.target_cart_pos[3:], degrees=False)
            
            # 计算当前姿态到目标姿态的相对旋转
            R_rel = R_cur.inv() * R_tgt
            
            # 将相对旋转向量缩放 alpha 倍，并叠加回当前姿态
            R_cmd = R_cur * R.from_rotvec(R_rel.as_rotvec() * alpha)
            self.cart_pos_cmd[3:] = R_cmd.as_euler("xyz", degrees=False)

            # 3. 速度和加速度极限饱和截断 (双重保险，防止剧烈突变扯坏机械臂)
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
            self._update_proprioceptive_data()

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
            """关节位置回调函数：使用一阶低通滤波（EMA）平滑轨迹"""
            self._update_proprioceptive_data()
            last_joint_pos = self.joint_pos_cmd.copy()
            last_joint_vel = self.joint_vel_cmd.copy()

            # 计算滤波系数 alpha
            alpha = self.CONTROL_PERIOD / (self.CONTROL_PERIOD + self.LOOKAHEAD_TIME)

            # 1. 关节角度平滑
            self.joint_pos_cmd = self.joint_pos_cmd + (self.target_joint_pos - self.joint_pos_cmd) * alpha

            # 2. 速度和加速度极限饱和截断
            self.joint_pos_cmd = self._joint_vel_saturate(
                last_joint_pos=last_joint_pos,
                last_joint_vel=last_joint_vel,
                target_joint_pos=self.joint_pos_cmd,
                period=self.CONTROL_PERIOD,
                max_joint_vel=np.full(self.joint_num, self.MAX_JOINT_VEL, dtype=np.float64),
                max_joint_acc=np.full(self.joint_num, self.MAX_JOINT_ACC, dtype=np.float64),
            )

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

        interpolate_num = int(interpolate_time / self.CONTROL_PERIOD)

        with self.lock:
            self.target_joint_pos = np.array(target_joint_pos, dtype=np.float64)
            self.interpolate_num = interpolate_num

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

        interpolate_num = int(interpolate_time / self.CONTROL_PERIOD)

        with self.lock:
            self.target_cart_pos = np.array(target_cart_pos, dtype=np.float64)
            self.interpolate_num = interpolate_num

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
        desired_vel = np.clip(desired_vel, -max_joint_vel, max_joint_vel)

        # 先根据加速度限制对速度进行二次约束：v_new = v_last + a * dt，且 |a| <= max_acc
        raw_acc = (desired_vel - last_joint_vel) / period
        acc = np.clip(raw_acc, -max_joint_acc, max_joint_acc)
        joint_vel = last_joint_vel + acc * period
        joint_vel = np.clip(joint_vel, -max_joint_vel, max_joint_vel)

        joint_pos = last_joint_pos + joint_vel * period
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

