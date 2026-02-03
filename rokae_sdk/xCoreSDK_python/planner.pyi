from __future__ import annotations
import collections.abc
import typing
import xCoreSDK_python
import xCoreSDK_python.model
__all__: list[str] = ['CartMotionGenerator', 'FollowPosition_5', 'FollowPosition_6', 'FollowPosition_7', 'JointMotionGenerator']
class CartMotionGenerator:
    """
    S速度规划的笛卡尔空间运动。
    
    Note:
        参考文献: Wisama Khalil and Etienne Dombre. 2002. Modeling, Identification and Control of Robots
        (Kogan Page Science Paper edition).
    """
    def __init__(self, speed_factor: typing.SupportsFloat, s_goal: typing.SupportsFloat) -> None:
        """
        根据关节目标位置和速度系数生成一条轴空间轨迹，可用来回零或到达指定位置。
        
        Args:
            speed_factor: 速度系数，范围[0, 1].
            s_goal: 目标关节角度
        """
    def calculateDesiredValues(self, t: typing.SupportsFloat, delta_s_d: xCoreSDK_python.PyTypeDouble) -> bool:
        """
        计算时间t时的弧长s
        
        Args:
            t: 距开始规划的时间间隔，单位：秒
            delta_s_d: 计算结果
        
        Returns:
            false: 运动规划没有结束 | true: 运动规划结束
        """
    def calculateSynchronizedValues(self, s_init: typing.SupportsFloat) -> None:
        """
        同步当前弧长
        
        Args:
            s_init: 初始弧长
        """
    def getTime(self) -> float:
        """
        获得总运动时间
        
        Returns:
            运动时间，单位：秒
        """
    def setMax(self, ds_max: typing.SupportsFloat, dds_max_start: typing.SupportsFloat, dds_max_end: typing.SupportsFloat) -> None:
        """
        设置笛卡尔空间运动参数
        
        Args:
            ds_max: 最大速度
            dds_max_start: 最大开始加速度
            dds_max_end: 最大结束加速度
        """
class FollowPosition_5:
    """
    点位跟随, 点位可以是笛卡尔位姿或轴角度
    """
    @typing.overload
    def __init__(self) -> None:
        """
        Default constructor. Call init() to setup Robot instance
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_5, model: xCoreSDK_python.model.xmateModel_1_5) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_5, model: xCoreSDK_python.model.xmateModel_1_5, endInFlange: list) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
            endInFlange: 末端相对于法兰的位姿
        """
    def init(self, robot: xCoreSDK_python.Cobot_5, model: xCoreSDK_python.model.xmateModel_1_5) -> None:
        """
        初始化FollowPosition
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    def setScale(self, scale: typing.SupportsFloat) -> None:
        """
        置速度比例，可在目标跟随的过程中随时调整。
        
        Args:
            scale: 速度比例，默认为0.5
        """
    @typing.overload
    def start(self, jnt_desire: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(5)"]) -> None:
        """
        开始目标跟随 - 轴角度。该接口非阻塞。
        
        Args:
            jnt_desire: 期望的轴角度.
        """
    @typing.overload
    def start(self, bMe_desire: list) -> None:
        """
        开始目标跟随 - 笛卡尔位姿。该接口非阻塞。
        
        Args:
            bMe_desire: 期望的目标位姿，为末端相对于基坐标系，即TCP位姿.
        """
    def stop(self) -> None:
        """
        停止目标跟随
        """
    @typing.overload
    def update(self, jnt_desired: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(5)"]) -> None:
        """
        更新期望的目标轴角度
        
        Args:
            jnt_desired: 轴角度, 单位: 弧度.
        """
    @typing.overload
    def update(self, bMe_desire: list) -> None:
        """
        更新期望的位姿
        
        Args:
            bMe_desire: 末端相对于基坐标系，即TCP位姿.
        """
class FollowPosition_6:
    """
    点位跟随, 点位可以是笛卡尔位姿或轴角度
    """
    @typing.overload
    def __init__(self) -> None:
        """
        Default constructor. Call init() to setup Robot instance
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_6, model: xCoreSDK_python.model.xmateModel_1_6) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_6, model: xCoreSDK_python.model.xmateModel_1_6, endInFlange: list) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
            endInFlange: 末端相对于法兰的位姿
        """
    def init(self, robot: xCoreSDK_python.Cobot_6, model: xCoreSDK_python.model.xmateModel_1_6) -> None:
        """
        初始化FollowPosition
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    def setScale(self, scale: typing.SupportsFloat) -> None:
        """
        置速度比例，可在目标跟随的过程中随时调整。
        
        Args:
            scale: 速度比例，默认为0.5
        """
    @typing.overload
    def start(self, jnt_desire: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(6)"]) -> None:
        """
        开始目标跟随 - 轴角度。该接口非阻塞。
        
        Args:
            jnt_desire: 期望的轴角度.
        """
    @typing.overload
    def start(self, bMe_desire: list) -> None:
        """
        开始目标跟随 - 笛卡尔位姿。该接口非阻塞。
        
        Args:
            bMe_desire: 期望的目标位姿，为末端相对于基坐标系，即TCP位姿.
        """
    def stop(self) -> None:
        """
        停止目标跟随
        """
    @typing.overload
    def update(self, jnt_desired: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(6)"]) -> None:
        """
        更新期望的目标轴角度
        
        Args:
            jnt_desired: 轴角度, 单位: 弧度.
        """
    @typing.overload
    def update(self, bMe_desire: list) -> None:
        """
        更新期望的位姿
        
        Args:
            bMe_desire: 末端相对于基坐标系，即TCP位姿.
        """
class FollowPosition_7:
    """
    点位跟随, 点位可以是笛卡尔位姿或轴角度
    """
    @typing.overload
    def __init__(self) -> None:
        """
        Default constructor. Call init() to setup Robot instance
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_7, model: xCoreSDK_python.model.xmateModel_1_7) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    @typing.overload
    def __init__(self, robot: xCoreSDK_python.Cobot_7, model: xCoreSDK_python.model.xmateModel_1_7, endInFlange: list) -> None:
        """
        constructor
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
            endInFlange: 末端相对于法兰的位姿
        """
    def init(self, robot: xCoreSDK_python.Cobot_7, model: xCoreSDK_python.model.xmateModel_1_7) -> None:
        """
        初始化FollowPosition
        
        Args:
            robot: rokae::Robot实例
            model: rokae::xMateModel实例, 通过robot.model()获取
        """
    def setScale(self, scale: typing.SupportsFloat) -> None:
        """
        置速度比例，可在目标跟随的过程中随时调整。
        
        Args:
            scale: 速度比例，默认为0.5
        """
    @typing.overload
    def start(self, jnt_desire: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"]) -> None:
        """
        开始目标跟随 - 轴角度。该接口非阻塞。
        
        Args:
            jnt_desire: 期望的轴角度.
        """
    @typing.overload
    def start(self, bMe_desire: list) -> None:
        """
        开始目标跟随 - 笛卡尔位姿。该接口非阻塞。
        
        Args:
            bMe_desire: 期望的目标位姿，为末端相对于基坐标系，即TCP位姿.
        """
    def stop(self) -> None:
        """
        停止目标跟随
        """
    @typing.overload
    def update(self, jnt_desired: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"]) -> None:
        """
        更新期望的目标轴角度
        
        Args:
            jnt_desired: 轴角度, 单位: 弧度.
        """
    @typing.overload
    def update(self, bMe_desire: list) -> None:
        """
        更新期望的位姿
        
        Args:
            bMe_desire: 末端相对于基坐标系，即TCP位姿.
        """
class JointMotionGenerator:
    """
    S速度规划的关节空间运动。
    
    Note:
        参考文献: Wisama Khalil and Etienne Dombre. 2002. Modeling, Identification and Control of Robots
        (Kogan Page Science Paper edition).
    """
    def __init__(self, speed_factor: typing.SupportsFloat, q_goal: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"]) -> None:
        """
        根据关节目标位置和速度系数生成一条轴空间轨迹，可用来回零或到达指定位置。
            
        Args:
            speed_factor: 速度系数，范围[0, 1].
            q_goal: 目标关节角度
        """
    def calculateDesiredValues(self, t: typing.SupportsFloat, delta_q_d: list) -> bool:
        """
        计算时间t时的关节角度增量
        
        Args:
            t: 距开始规划的时间间隔，单位：秒
            delta_q_d: 计算结果
        
        Returns:
            false: 运动规划没有结束 | true: 运动规划结束
        """
    def calculateSynchronizedValues(self, q_init: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"]) -> None:
        """
        同步当前关节角度
        
        Args:
            q_init: 初始关节角度
        """
    def getTime(self) -> float:
        """
        获得总运动时间
        
        Returns:
            运动时间，单位：秒
        """
    def setMax(self, dq_max: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"], ddq_max_start: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"], ddq_max_end: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat], "FixedSize(7)"]) -> None:
        """
        设置关节空间运动参数
        
        Args:
            ds_max: 最大速度
            dds_max_start: 最大开始加速度
            dds_max_end: 最大结束加速度
        """
