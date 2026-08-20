"""
6/7 轴笛卡尔逆解器（面向 teleop / 录制 pipeline）。

- ``Pink7AxisIkSolver``：Pink + URDF，持久 ``IKState``
- ``XCoreModel6IkSolver``：xCoreSDK ``model.getJointPos``（flange@base）
"""

from __future__ import annotations

from typing import Union

from .pink_ik_solver import Pink7AxisIkSolver
from .rokae_ik_solver import XCoreModel6IkSolver

CartesianIkSolver = Union["Pink7AxisIkSolver", "XCoreModel6IkSolver"]


def create_cartesian_ik_solver(
    joint_num: int,
    *,
    robot_type: str = "",
    robot_ip: str = "",
    trans_max_vel: float = 0.1,
    joint_position_lower_limits=None,
    joint_position_upper_limits=None,
    joint_coupling_limit=None,
) -> CartesianIkSolver:
    if joint_num == 7:
        return Pink7AxisIkSolver(
            robot_type,
            joint_num=joint_num,
            trans_max_vel=trans_max_vel,
            joint_position_lower_limits=joint_position_lower_limits,
            joint_position_upper_limits=joint_position_upper_limits,
            joint_coupling_limit=joint_coupling_limit,
        )
    if joint_num == 6:
        if not str(robot_ip).strip():
            raise ValueError("6 轴逆解需要非空 robot_ip（xCore model）")
        return XCoreModel6IkSolver(robot_ip)
    raise ValueError(f"仅支持 6 或 7 轴逆解，got joint_num={joint_num}")
