"""xCoreSDK model 库 6 轴笛卡尔逆解（flange@base，不设置 TCP）。"""

from __future__ import annotations

import numpy as np


def T_flan_to_pos16(T: np.ndarray) -> list[float]:
    """齐次矩阵 → SDK getJointPos 行优先 4×4（16 元）。"""
    return np.asarray(T, dtype=np.float64).reshape(4, 4).flatten(order="C").tolist()


def solve_joint_pos(
    model: object,
    pos16: list[float],
    psi: float,
    q_init_rad: list[float],
) -> tuple[list[float], bool]:
    """调用 model.getJointPos，选取与 q_init 最近的解。"""
    out: list[float] = []
    ret = model.getJointPos(pos16, float(psi), list(q_init_rad), out)
    if not out or len(out) != len(q_init_rad):
        return list(q_init_rad), False
    return [float(x) for x in out], int(ret) == 0


class XCoreModelSession:
    """按 robot_ip 连接并持有 xCore model（仅运动学，不进 RtCommand）。"""

    def __init__(self, robot_ip: str, *, joint_num: int = 6) -> None:
        ip = str(robot_ip).strip()
        if not ip:
            raise ValueError("XCoreModelSession 需要非空 robot_ip")
        if joint_num != 6:
            raise ValueError(f"XCoreModelSession 当前仅支持 6 轴，got joint_num={joint_num}")
        self.robot_ip = ip
        self.joint_num = int(joint_num)
        from rokae_python_wrapper.rokae_sdk import xCoreSDK_python as rokae_sdk_api

        self._robot = rokae_sdk_api.xMateRobot(ip)
        self._model = self._robot.model()

    @property
    def model(self) -> object:
        return self._model

    def solve_flan_in_base(
        self,
        T_flan_in_base: np.ndarray,
        q_init_rad: list[float],
        *,
        psi: float = 0.0,
    ) -> tuple[list[float], bool]:
        pos16 = T_flan_to_pos16(T_flan_in_base)
        return solve_joint_pos(self._model, pos16, psi, q_init_rad)


class XCoreModel6IkSolver:
    """6 轴 xCore model.getJointPos 笛卡尔逆解（法兰 @ base）。"""

    def __init__(
        self,
        robot_ip: str,
        *,
        log_prefix: str = "[XCoreModel6IkSolver]",
    ) -> None:
        self._log_prefix = log_prefix
        self._session = XCoreModelSession(robot_ip, joint_num=6)

    def request_reset(self) -> None:
        return

    def reset(self, q_current: np.ndarray) -> None:
        return

    def solve(
        self,
        T_flan_in_base: np.ndarray,
        q_current: np.ndarray,
        dt: float,
        *,
        cart_vel: np.ndarray | None = None,
        posture_active: bool | None = None,
        posture_cost_scale: float = 1.0,
    ) -> tuple[list[float], bool]:
        del dt, cart_vel, posture_active, posture_cost_scale
        q_init = [float(x) for x in q_current.tolist()]
        try:
            q_solution, ok = self._session.solve_flan_in_base(
                T_flan_in_base,
                q_init,
                psi=0.0,
            )
            if ok and all(np.isfinite(q_solution)):
                return q_solution, True
            return q_init, False
        except Exception as e:
            print(f"{self._log_prefix} getJointPos 失败: {e}")
            return q_init, False
