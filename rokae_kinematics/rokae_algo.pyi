"""Type stub for rokae_algo (rokae_kinematics C extension).

Corresponds to the interface exposed by bindings.cpp and
rokae_algo.cpython-*.so. All functions accept/return lists of float
unless noted.
"""

from __future__ import annotations

# ---------------------------------------------------------------------------
# 6-axis (CR6) interface
# ---------------------------------------------------------------------------


def cr_init(
    rbv: list[float],
    min_joint: list[float],
    max_joint: list[float],
) -> bool:
    """Init CR6 model. Returns True on success."""
    ...


def cr_init_mdh(
    dh_params: list[float],
    min_joint: list[float],
    max_joint: list[float],
) -> bool:
    """Init CR6 model using MDH parameters. Returns True on success."""
    ...


def init_by_cfg_rd(cfg_path: str) -> bool:
    """Init robot model using cfg file. Returns True on success."""
    ...


def cr6_jnt2cart(joint_pos: list[float]) -> tuple[list[float], int]:
    """Joint to cartesian.
    Returns (end_effector_pose, error_code)."""
    ...


def cr6_cart2jnt(
    init_joint_pos: list[float],
    end_effector: list[float],
) -> tuple[list[float], int]:
    """Cartesian to joint.
    Returns (joint_pose_6, error_code)."""
    ...


def cr6_conf_judge(joint_pos: list[float]) -> tuple[list[int], int]:
    """Configuration judge. Returns (conf_flags, error_code)."""
    ...


def cr6_cart2jnt_nearest(
    init_joint_pos: list[float],
    end_effector: list[float],
) -> tuple[list[float], int]:
    """Cartesian to the nearest joint solution.
    Returns (joint_pose_6, error_code)."""
    ...


def cr6_is_near_singularity(
    joint_pos: list[float],
    manipubility_eps: float = 1e-4,
) -> bool:
    """True if the robot is near singularity."""
    ...


def get_jacobian(q: list[float]) -> tuple[list[list[float]], bool]:
    """Get the Jacobian matrix. Returns (jacobian_2d, success)."""
    ...


def get_gravity_torque(q: list[float]) -> tuple[list[float], bool]:
    """Get gravity torque. Returns (torque_list, success)."""
    ...


def get_total_torque(
    q: list[float],
    dq: list[float],
    ddq: list[float],
) -> tuple[list[float], bool]:
    """Get total torque. Returns (torque_list, success)."""
    ...


def de_init() -> None:
    """De-initialize (release model)."""
    ...


# ---------------------------------------------------------------------------
# 7-axis (Cross Wrist 7) interface
# ---------------------------------------------------------------------------


def cross_wrist7_init(
    rbv: list[float],
    min_joint: list[float],
    max_joint: list[float],
) -> bool:
    """Init Cross Wrist 7-axis model. Returns True on success."""
    ...


def cross_wrist7_jnt2cart(joint_pos: list[float]) -> tuple[list[float], float, int]:
    """Joint to cartesian for Cross Wrist 7-axis.
    Returns (end_effector_pose, psi, error_code)."""
    ...


def cross_wrist7_cart2jnt(
    init_joint_pos: list[float],
    end_effector: list[float],
    psi: float,
) -> tuple[list[float], int]:
    """Cartesian to joint for Cross Wrist 7-axis.
    Returns (joint_pose_7, error_code)."""
    ...


def cross_wrist7_cart2jnt_nearest(
    init_joint_pos: list[float],
    end_effector: list[float],
    psi: float,
) -> tuple[list[float], int]:
    """Cartesian to the nearest joint for Cross Wrist 7-axis.
    Returns (joint_pose_7, error_code)."""
    ...


def cross_wrist7_get_psi(cur_joint: list[float]) -> tuple[float, bool]:
    """Get current arm angle (psi) for Cross Wrist 7-axis.
    Returns (psi, success)."""
    ...


def cross_wrist7_is_singular(joint_pos: list[float]) -> bool:
    """True if the robot is at singular configuration for Cross Wrist 7-axis."""
    ...
