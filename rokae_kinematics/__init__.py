"""Rokae 运动学：xCore 6 轴 IK、Pink 7 轴 IK、笛卡尔积分与 URDF 自动解析。"""

from . import pink_ik_solver
from .cartesian_frames import (
    apply_delta_pos_flan_in_base,
    delta_pos_end_in_ref_to_flan_in_base,
    pos_flan_in_base_to_end_in_ref,
)
from .cartesian_ik_solver import (
    CartesianIkSolver,
    Pink7AxisIkSolver,
    XCoreModel6IkSolver,
    create_cartesian_ik_solver,
)
from .pink_ik_solver import SNS_JOINT_ACC_MAX, SNS_JOINT_VEL_MAX
from .rokae_ik_solver import XCoreModelSession, T_flan_to_pos16, solve_joint_pos
from .urdf_presets import (
    find_end_effector_frame,
    find_urdf_path,
    list_available_urdf_models,
    resolve_arm_kinematics,
    resolve_dual_arm_kinematics_from_types,
    resolve_single_arm_kinematics_from_type,
    urdf_root,
)

__all__ = [
    "pink_ik_solver",
    "delta_pos_end_in_ref_to_flan_in_base",
    "apply_delta_pos_flan_in_base",
    "pos_flan_in_base_to_end_in_ref",
    "SNS_JOINT_VEL_MAX",
    "SNS_JOINT_ACC_MAX",
    "CartesianIkSolver",
    "Pink7AxisIkSolver",
    "XCoreModel6IkSolver",
    "XCoreModelSession",
    "T_flan_to_pos16",
    "solve_joint_pos",
    "create_cartesian_ik_solver",
    "find_urdf_path",
    "find_end_effector_frame",
    "resolve_arm_kinematics",
    "resolve_dual_arm_kinematics_from_types",
    "resolve_single_arm_kinematics_from_type",
    "list_available_urdf_models",
    "urdf_root",
]
