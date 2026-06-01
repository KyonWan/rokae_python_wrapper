import logging
import time
import numpy as np
from .gripper_server import GripperServer
from ..rokae_sdk.xCoreSDK_python import PyTypeVectorInt

logger = logging.getLogger(__name__)

class LinkerhandV10Server(GripperServer):
    """灵心巧手V10控制服务器
    上层接口仍然是0/1状态（0=闭合，1=张开），底层自动转换为10个关节角度并下发
    """
    def __init__(
        self, 
        rokae_robot, 
        ec, 
        slave_addr: int = 0x27,
        open_angles=None, 
        close_angles=None
    ):
        """
        初始化灵巧手服务器

        Args:
            rokae_robot: Rokae机器人对象
            ec: 错误码字典
            slave_addr: Modbus从机地址（十六进制），默认0x27（右臂），左臂使用0x28
            open_angles: 张开状态的10个关节角度（每个值0-255），为None时使用默认值
            close_angles: 闭合状态的10个关节角度（每个值0-255），为None时使用默认值
        """
        super().__init__()
        self.ec = ec
        self.robot = rokae_robot

        # 灵巧手配置：张开和闭合状态的关节角度（10个关节，每个值0-255）
        # 参考 cr_record_linkerhand_teleprocess.py 中的配置
        self.open_angles = list(open_angles) if open_angles is not None else [170, 120, 230, 230, 230, 230, 128, 128, 128, 60]  # 张开状态
        self.close_angles = list(close_angles) if close_angles is not None else [120, 120, 90, 90, 90, 230, 128, 128, 128, 60]  # 闭合状态

        # 灵巧手Modbus配置
        self.slave_addr = slave_addr
        self.start_addr = 0x0000       # 起始地址
        self.kMaxChunk = 3             # 每次最多写入3个寄存器

        # 当前灵巧手状态（上层接口：0=闭合，1=张开）
        self.binary_gripper_pose = 0

    def activate_gripper(self):
        """激活灵巧手"""
        # 灵心巧手可能不需要特殊的激活指令，这里可以留空或实现具体激活逻辑
        self.binary_gripper_pose = 0
        logger.info("灵巧手已激活")

    def reset_gripper(self):
        """重置灵巧手"""
        self.activate_gripper()

    def set_joint_angles(self, angles):
        """直接设置灵巧手10个关节角度
        
        Args:
            angles: 长度为10的可迭代对象，每个元素在[0, 255]之间

        Returns:
            bool: 写入是否成功
        """
        if len(angles) != 10:
            raise ValueError(f"angles must have length 10, got {len(angles)}")

        # 将输入夹紧到 [0, 255] 且转为 int，避免非法值写入寄存器
        sanitized = []
        for a in angles:
            try:
                v = int(a)
            except (TypeError, ValueError):
                raise ValueError(f"Invalid angle value: {a!r}") from None
            if v < 0:
                v = 0
            elif v > 255:
                v = 255
            sanitized.append(v)

        success = self._write_angles(sanitized)
        if success:
            # 这里不强行更新 binary_gripper_pose，因为任意角度不一定对应简单的开/合状态
            time.sleep(0.01)
        return success

    def _write_angles(self, angles):
        """分块写入关节角度到灵巧手
        
        Args:
            angles: 10个关节角度的列表，每个值范围0-255
            
        Returns:
            bool: 写入是否成功
        """
        offset = 0
        write_success = True

        while offset < len(angles):
            remaining = len(angles) - offset
            chunk_size = min(remaining, self.kMaxChunk)

            # 准备当前块的数据
            buffer = angles[offset:offset + chunk_size]
            buffer_vector = PyTypeVectorInt(buffer)

            # 每次调用前重置 ec，避免上次错误残留
            self.ec["ec"] = 0
            self.ec["message"] = ""

            # 写入寄存器：单个用0x06，多个用0x10
            if chunk_size == 1:
                self.robot.XPRWModbusRTUReg(
                    self.slave_addr,
                    0x06,
                    self.start_addr + offset,
                    "uint16",
                    1,
                    buffer_vector,
                    False,
                    self.ec,
                )
            else:
                self.robot.XPRWModbusRTUReg(
                    self.slave_addr,
                    0x10,
                    self.start_addr + offset,
                    "uint16",
                    chunk_size,
                    buffer_vector,
                    False,
                    self.ec,
                )

            if self.ec["ec"]:
                logger.error(
                    "灵巧手 Modbus 写入失败: slave_addr=0x%02X, reg=0x%04X, ec=%s. "
                    "请检查: 1) 灵巧手从机地址是否与硬件一致(左臂0x28/右臂0x27); "
                    "2) 机器人是否已上电; 3) 电气连接是否正常",
                    self.slave_addr,
                    self.start_addr + offset,
                    self.ec,
                )
                write_success = False
                break

            time.sleep(0.005)  # 每次写入后等待5ms
            offset += chunk_size

        return write_success

    def open(self):
        """打开灵巧手（上层接口：1）"""
        if self.binary_gripper_pose == 1:
            return

        success = self._write_angles(self.open_angles)

        if success:
            self.binary_gripper_pose = 1
            time.sleep(0.01)  # 等待灵巧手执行
        else:
            logger.warning("灵巧手打开失败")

    def close(self):
        """闭合灵巧手（上层接口：0）"""
        if self.binary_gripper_pose == 0:
            return

        success = self._write_angles(self.close_angles)

        if success:
            self.binary_gripper_pose = 0
            time.sleep(0.01)  # 等待灵巧手执行
        else:
            logger.warning("灵巧手闭合失败")

    def close_slow(self):
        """缓慢闭合灵巧手（与close相同实现）"""
        self.close()

    def move(self, position: float):
        """移动灵巧手到指定位置
        
        Args:
            position: 位置值，范围[0, 1]，0表示闭合，1表示张开
            注意：灵心巧手是离散控制，暂时只支持完全张开或完全闭合
        """
        if position >= 0.5:
            self.open()
        else:
            self.close()
