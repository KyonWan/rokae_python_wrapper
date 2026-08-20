import logging
import time

from .gripper_server import GripperServer
from ..rokae_sdk.xCoreSDK_python import PyTypeVectorInt

logger = logging.getLogger(__name__)


class JodellRG050GripperServer(GripperServer):
    """JODELL RG050 gripper server.

    上层接口沿用 0/1 状态：0=闭合，1=张开。
    """

    ENABLE_REG = 0x03EA
    ACTION_REG = 0x03EB
    CLAMP_SPEED_REG = 0x03F0
    OPEN_SPEED_REG = 0x03F1
    CLAMP_FORCE_REG = 0x03F2
    OPEN_FORCE_REG = 0x03F3
    CLAMP_POSITION_REG = 0x03F4
    OPEN_POSITION_REG = 0x03F5

    ENABLE = 0x0001
    DISABLE = 0x0000
    ACTION_CLAMP = 0x0000
    ACTION_OPEN = 0x0001

    def __init__(
        self,
        rokae_robot,
        ec,
        slave_addr: int = 0x09,
        open_position: int = 5000,
        clamp_position: int = 0,
        open_speed: int = 2000,
        clamp_speed: int = 2000,
        open_force: int = 500,
        clamp_force: int = 500,
        activate_delay_s: float = 1.0,
    ):
        super().__init__()
        self.ec = ec
        self.robot = rokae_robot
        self.slave_addr = slave_addr
        self.open_position = self._clamp_u16(open_position)
        self.clamp_position = self._clamp_u16(clamp_position)
        self.open_speed = self._clamp_u16(open_speed)
        self.clamp_speed = self._clamp_u16(clamp_speed)
        self.open_force = self._clamp_force(open_force)
        self.clamp_force = self._clamp_force(clamp_force)
        self.activate_delay_s = activate_delay_s
        self.binary_gripper_pose = 1
        self._activated = False
        self.activate_gripper()

    @staticmethod
    def _clamp_u16(value: int) -> int:
        return max(0, min(0xFFFF, int(value)))

    @staticmethod
    def _clamp_force(value: int) -> int:
        return max(0, min(1000, int(value)))

    def _write_registers(self, start_addr: int, values: list[int]) -> bool:
        self.ec["ec"] = 0
        self.ec["message"] = ""
        function_code = 0x06 if len(values) == 1 else 0x10
        self.robot.XPRWModbusRTUReg(
            self.slave_addr,
            function_code,
            start_addr,
            "uint16",
            len(values),
            PyTypeVectorInt(values),
            False,
            self.ec,
        )
        if self.ec.get("ec"):
            logger.error(
                "JODELL RG050 Modbus write failed: slave_addr=0x%02X, reg=0x%04X, values=%s, ec=%s",
                self.slave_addr,
                start_addr,
                values,
                self.ec,
            )
            return False
        logger.info(
            "JODELL RG050 Modbus write ok: slave_addr=0x%02X, reg=0x%04X, values=%s",
            self.slave_addr,
            start_addr,
            values,
        )
        return True

    def activate_gripper(self):
        if not self._write_registers(self.CLAMP_SPEED_REG, [self.clamp_speed]):
            self._activated = False
            return
        if not self._write_registers(self.OPEN_SPEED_REG, [self.open_speed]):
            self._activated = False
            return
        if not self._write_registers(self.CLAMP_FORCE_REG, [self.clamp_force]):
            self._activated = False
            return
        if not self._write_registers(self.OPEN_FORCE_REG, [self.open_force]):
            self._activated = False
            return
        if not self._write_registers(self.CLAMP_POSITION_REG, [self.clamp_position]):
            self._activated = False
            return
        if not self._write_registers(self.OPEN_POSITION_REG, [self.open_position]):
            self._activated = False
            return
        if not self._write_registers(self.ENABLE_REG, [self.ENABLE]):
            self._activated = False
            return
        if not self._write_registers(self.ACTION_REG, [self.ACTION_OPEN]):
            self._activated = False
            return
        time.sleep(self.activate_delay_s)
        self.binary_gripper_pose = 1
        self._activated = True

    def reset_gripper(self):
        self._activated = False
        self.activate_gripper()

    def _ensure_activated(self) -> bool:
        if not self._activated:
            self.activate_gripper()
        return self._activated

    def _move_action(self, action: int) -> bool:
        if not self._ensure_activated():
            return False
        return self._write_registers(self.ACTION_REG, [action])

    def open(self):
        if self.binary_gripper_pose == 1:
            return
        if self._move_action(self.ACTION_OPEN):
            self.binary_gripper_pose = 1

    def close(self):
        if self.binary_gripper_pose == 0:
            return
        if self._move_action(self.ACTION_CLAMP):
            self.binary_gripper_pose = 0

    def close_slow(self):
        if self.binary_gripper_pose == 0:
            return
        old_speed = self.clamp_speed
        self.clamp_speed = min(self.clamp_speed, 500)
        try:
            self.close()
        finally:
            self.clamp_speed = old_speed

    def move(self, position: float):
        """Move to a normalized position.

        Args:
            position: 0.0 表示闭合，1.0 表示张开。
        """
        if float(position) >= 0.5:
            self.open()
        else:
            self.close()

    def set_joint_angles(self, angles: list) -> bool:
        logger.error("JodellRG050GripperServer 不支持 set_joint_angles，仅支持 open/close/move")
        return False
