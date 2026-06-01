"""
笛卡尔工具链与 flange@base 积分（几何层，无 IK、无观测键约定）。
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

from .transform_utils import (
    compute_base_ref_transform,
    inv_homogeneous,
    pose_to_transform,
    transform_to_pose,
)


def compute_tool_chain(
    tool_end_pos: np.ndarray,
    tool_ref_pos: np.ndarray,
    base_frame_in_world: np.ndarray,
):
    """end/flange 与 ref/base 相对关系：返回 (T_end_in_flan, T_flan_in_end, T_ref_in_base, T_base_in_ref)。"""
    T_end_in_flan = pose_to_transform(tool_end_pos)
    T_flan_in_end = inv_homogeneous(T_end_in_flan)
    T_ref_in_base, _ = compute_base_ref_transform(tool_ref_pos, base_frame_in_world)
    T_base_in_ref = inv_homogeneous(T_ref_in_base)
    return T_end_in_flan, T_flan_in_end, T_ref_in_base, T_base_in_ref


def flan_pose_from_end_observation(
    cart_pos_real_end_in_base: np.ndarray,
    T_flan_in_end: np.ndarray,
) -> np.ndarray:
    """由 end_in_base 与 flange/end 链得到法兰在基座标系下的 [x,y,z,rx,ry,rz]。"""
    T_end_in_base = pose_to_transform(cart_pos_real_end_in_base)
    return transform_to_pose(T_end_in_base @ T_flan_in_end)


def delta_pos_end_in_ref_to_flan_in_base(
    delta_pos_end_in_ref: np.ndarray,
    tool_end_pos: np.ndarray,
    tool_ref_pos: np.ndarray,
    base_frame_in_world: np.ndarray,
    cart_pose_flan_in_base: np.ndarray,
) -> np.ndarray:
    """
    end@ref 的 6D 增量（分量在 ref 轴上）→ flange@base 的 6D 增量（分量在 base 轴上）。

    ref 与 base 原点重合时：先用 R_ref_in_base 将 v、ω 转到 base；
    再用当前法兰位姿与 tool_end（end 在法兰系偏移）做刚体耦合 v_flan = v_end - ω×r。
    """
    delta_ref = np.asarray(delta_pos_end_in_ref, dtype=np.float64).reshape(6)
    T_end_in_flan, _, T_ref_in_base, _ = compute_tool_chain(
        tool_end_pos, tool_ref_pos, base_frame_in_world
    )
    R_ref_in_base = T_ref_in_base[:3, :3]
    v_end_base = R_ref_in_base @ delta_ref[:3]
    omega_base = R_ref_in_base @ delta_ref[3:]

    T_flan_in_base = pose_to_transform(
        np.asarray(cart_pose_flan_in_base, dtype=np.float64).reshape(6)
    )
    r_end_in_base = T_flan_in_base[:3, :3] @ T_end_in_flan[:3, 3]
    v_flan_base = v_end_base - np.cross(omega_base, r_end_in_base)
    return np.concatenate([v_flan_base, omega_base])


def apply_delta_pos_flan_in_base(
    cart_pose_flan_in_base: np.ndarray,
    delta_pose_flan_in_base: np.ndarray,
) -> np.ndarray:
    """在 base 下把法兰位姿叠加一个 6D 增量，返回新法兰 [x,y,z,rx,ry,rz]@base。"""
    T_flan = pose_to_transform(cart_pose_flan_in_base)
    T_new = T_flan.copy()
    delta = np.asarray(delta_pose_flan_in_base, dtype=np.float64).reshape(6)
    T_new[:3, 3] += delta[:3]
    R_rot = R.from_rotvec(delta[3:]).as_matrix()
    T_new[:3, :3] = R_rot @ T_new[:3, :3]
    return transform_to_pose(T_new)


def pos_flan_in_base_to_end_in_ref(
    cart_pose_flan_in_base: np.ndarray,
    tool_end_pos: np.ndarray,
    tool_ref_pos: np.ndarray,
    base_frame_in_world: np.ndarray,
) -> np.ndarray:
    """flange@base 位姿 → end@ref 的 cart_pos [x,y,z,rx,ry,rz]。"""
    T_end_in_flan, _, _, T_base_in_ref = compute_tool_chain(
        tool_end_pos, tool_ref_pos, base_frame_in_world
    )
    T_flan_in_base = pose_to_transform(cart_pose_flan_in_base)
    T_end_in_ref = T_base_in_ref @ T_flan_in_base @ T_end_in_flan
    return transform_to_pose(T_end_in_ref)


