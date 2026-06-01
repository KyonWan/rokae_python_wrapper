"""
Rokae 观测/动作 dict 键读写（与 LeRobot dataset 键名对齐，不依赖 lerobot）。
"""

from __future__ import annotations

import numpy as np


def scale_action_cart_vel(
    action: dict,
    trans_max_vel: float,
    rot_max_vel: float,
    key_prefix: str = "",
) -> np.ndarray:
    """从 action 读取 cart_vel0..5，再按线速度/角速度上限缩放（twist 在 ref 系，仅 pipeline 内部使用）。"""
    p = key_prefix
    cart_vel = np.array(
        [action.get(f"{p}cart_vel{i}", 0.0) for i in range(6)],
        dtype=np.float64,
    )
    cart_vel[:3] *= float(trans_max_vel)
    cart_vel[3:] *= float(rot_max_vel)
    return cart_vel


def obs_joint_vector(obs: dict, n: int, key_prefix: str = "") -> np.ndarray:
    """观测中的关节角向量；key_prefix 为 '' 时键为 joint_pos{i}，为 'left_' 时为 left_joint_pos{i}。"""
    p = key_prefix
    return np.array([obs[f"{p}joint_pos{i}"] for i in range(n)], dtype=np.float64)


def obs_cart_pos_end_in_base(obs: dict, key_prefix: str = "") -> np.ndarray:
    """end 相对 base 的笛卡尔位姿；缺省键时填 0.0。"""
    p = key_prefix
    return np.array(
        [obs.get(f"{p}cart_pos{i}", 0.0) for i in range(6)],
        dtype=np.float64,
    )


def read_action_cart_pos(action: dict, key_prefix: str = "") -> np.ndarray:
    """action 中的 cart_pos0..5（Integrate/Solve 阶段为 flange@base，Pos 写入后为 end@ref）。"""
    p = key_prefix
    return np.array(
        [action[f"{p}cart_pos{i}"] for i in range(6)],
        dtype=np.float64,
    )


def write_action_cart_pos(
    action: dict, key_prefix: str, cart_pos: np.ndarray
) -> None:
    """写入 action 的 cart_pos0..5（6D 位姿向量，帧含义由调用方约定）。"""
    p = key_prefix
    cart = np.asarray(cart_pos, dtype=np.float64).reshape(6)
    for i in range(6):
        action[f"{p}cart_pos{i}"] = float(cart[i])


def write_arm_kinematics_fields(
    action: dict,
    key_prefix: str,
    cart_pos_cmd_end_in_ref: np.ndarray,
    q_solution: np.ndarray | list[float],
    psi: float,
    joint_num: int,
) -> None:
    """写入单臂 action：cart_pos / joint_pos / psi（不含 cart_vel、gripper）。"""
    p = key_prefix
    for i in range(6):
        action[f"{p}cart_pos{i}"] = float(cart_pos_cmd_end_in_ref[i])
    for i in range(joint_num):
        action[f"{p}joint_pos{i}"] = float(q_solution[i])
    action[f"{p}psi"] = float(psi)
