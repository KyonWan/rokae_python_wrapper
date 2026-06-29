"""Pink + Pinocchio 7-axis IK low-level API and solver facade."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin
import qpsolvers
from pinocchio.robot_wrapper import RobotWrapper
from scipy.spatial.transform import Rotation as R

import pink
from pink import solve_ik
from pink.limits import AccelerationLimit, ConfigurationLimit, VelocityLimit
from pink.tasks import FrameTask, PostureTask

from .transform_utils import transform_to_pose
from .urdf_presets import resolve_arm_kinematics

PINK_FRAME_TASK_GAIN = 0.9
PINK_ACCELERATION_FROM_URDF_VELOCITY_SCALE = 50.0
PINK_POSTURE_ACTIVE_JOINTS = (5, 6)
PINK_POSTURE_CART_SPEED_OFF = 0.001
PINK_POSTURE_CART_SPEED_ON = 0.003
PINK_POSTURE_ROT_SPEED_WEIGHT = 0.05
PINK_POSTURE_COST = 1e-2


class SafeAccelerationLimit(AccelerationLimit):
    """Clamp braking margin before sqrt to avoid NaN near limits."""

    def compute_qp_inequalities(self, configuration: pink.Configuration, dt: float):
        if self.projection_matrix is None:
            return None
        dq_max = pin.difference(
            self.model, configuration.q, self.model.upperPositionLimit
        )[self.indices]
        dq_min = pin.difference(
            self.model, self.model.lowerPositionLimit, configuration.q
        )[self.indices]
        dq_max = np.maximum(dq_max, 0.0)
        dq_min = np.maximum(dq_min, 0.0)
        dt_sq = dt * dt
        G = np.vstack([self.projection_matrix, -self.projection_matrix])
        h = np.hstack(
            [
                np.minimum(
                    self.a_max * dt_sq + self.Delta_q_prev,
                    dt * np.sqrt(2 * self.a_max * dq_max),
                ),
                np.minimum(
                    self.a_max * dt_sq - self.Delta_q_prev,
                    dt * np.sqrt(2 * self.a_max * dq_min),
                ),
            ]
        )
        return G, h


class PerJointConfigurationLimit(ConfigurationLimit):
    """Configuration limits with per-joint gains."""

    def __init__(self, model: pin.Model, gains: np.ndarray):
        super().__init__(model, config_limit_gain=1.0)
        gains = np.asarray(gains, dtype=float)
        if np.any(gains <= 0.0) or np.any(gains > 1.0):
            raise ValueError("Each gain must be in (0, 1].")
        if gains.shape != (len(self.indices),):
            raise ValueError(
                "gains shape must match number of limited dofs "
                f"({len(self.indices)}), got {gains.shape}."
            )
        self.gains = gains

    def compute_qp_inequalities(self, configuration: pink.Configuration, dt: float):
        if self.projection_matrix is None:
            return None
        delta_q_max = pin.difference(
            self.model, configuration.q, self.model.upperPositionLimit
        )
        delta_q_min = pin.difference(
            self.model, configuration.q, self.model.lowerPositionLimit
        )
        p_max = self.gains * delta_q_max[self.indices]
        p_min = self.gains * delta_q_min[self.indices]
        G = np.vstack([self.projection_matrix, -self.projection_matrix])
        h = np.hstack([p_max, -p_min])
        return G, h


@dataclass
class IKState:
    robot: RobotWrapper
    configuration: pink.Configuration
    end_effector_task: FrameTask
    posture_task: PostureTask
    tasks: list
    configuration_limit: PerJointConfigurationLimit
    velocity_limit: VelocityLimit
    acceleration_limit: SafeAccelerationLimit
    limits: list
    q_ref: np.ndarray
    posture_costs: np.ndarray
    limit_gains: np.ndarray
    solver: str
    posture_motion_gate: float
    last_cart_motion_active: bool
    posture_ref_q: np.ndarray


def _qp_solver_name() -> str:
    if not qpsolvers.available_solvers:
        raise RuntimeError(
            "No QP solver is available. Install one with "
            "`pip install qpsolvers[open_source_solvers]`."
        )
    if "daqp" in qpsolvers.available_solvers:
        return "daqp"
    return qpsolvers.available_solvers[0]


def _default_limit_stack(
    robot: RobotWrapper, limit_gains: np.ndarray, default_acc: float = 10.0
) -> tuple[list, PerJointConfigurationLimit, VelocityLimit, SafeAccelerationLimit]:
    configuration_limit = PerJointConfigurationLimit(robot.model, limit_gains)
    velocity_limit = VelocityLimit(robot.model)
    acc = np.full(robot.model.nv, default_acc)
    acceleration_limit = SafeAccelerationLimit(robot.model, acc)
    limits = [configuration_limit, velocity_limit, acceleration_limit]
    return limits, configuration_limit, velocity_limit, acceleration_limit


def _replace_configuration_limit(state: IKState) -> None:
    state.configuration_limit = PerJointConfigurationLimit(
        state.robot.model, state.limit_gains
    )
    state.limits[0] = state.configuration_limit


def _replace_velocity_limit(state: IKState) -> None:
    state.velocity_limit = VelocityLimit(state.robot.model)
    state.limits[1] = state.velocity_limit


def _replace_acceleration_limit(state: IKState, acceleration_limits: np.ndarray) -> None:
    state.acceleration_limit = SafeAccelerationLimit(
        state.robot.model, acceleration_limits
    )
    for i, limit in enumerate(state.limits):
        if isinstance(limit, SafeAccelerationLimit):
            state.limits[i] = state.acceleration_limit
            return
    state.limits.append(state.acceleration_limit)


def _integrate_after_ik_step(state: IKState, velocity: np.ndarray, dt: float) -> None:
    state.configuration.integrate_inplace(velocity, dt)
    state.acceleration_limit.set_last_integration(velocity, dt)


def _clear_acceleration_prev(state: IKState) -> None:
    if state.acceleration_limit.projection_matrix is not None:
        state.acceleration_limit.Delta_q_prev.fill(0.0)


def create_solver_state(robot_type: str) -> IKState:
    urdf_path, end_effector_frame = resolve_arm_kinematics(robot_type)
    model = pin.buildModelFromUrdf(urdf_path)
    robot = RobotWrapper(model)
    end_effector_task = FrameTask(
        end_effector_frame,
        position_cost=1.0,
        orientation_cost=0.2,
        lm_damping=0.1,
        gain=PINK_FRAME_TASK_GAIN,
    )
    posture_costs = np.full(robot.model.nv, 1e-3)
    posture_task = PostureTask(cost=posture_costs)
    tasks = [end_effector_task, posture_task]

    lower = robot.model.lowerPositionLimit
    upper = robot.model.upperPositionLimit
    q_ref = 0.5 * (lower + upper)
    configuration = pink.Configuration(robot.model, robot.data, q_ref)
    for task in tasks:
        task.set_target_from_configuration(configuration)

    limit_gains = np.full(robot.model.nv, 0.6)
    limits, configuration_limit, velocity_limit, acceleration_limit = (
        _default_limit_stack(robot, limit_gains)
    )
    solver = _qp_solver_name()

    return IKState(
        robot=robot,
        configuration=configuration,
        end_effector_task=end_effector_task,
        posture_task=posture_task,
        tasks=tasks,
        configuration_limit=configuration_limit,
        velocity_limit=velocity_limit,
        acceleration_limit=acceleration_limit,
        limits=limits,
        q_ref=q_ref.copy(),
        posture_costs=posture_costs.copy(),
        limit_gains=limit_gains.copy(),
        solver=solver,
        posture_motion_gate=0.0,
        last_cart_motion_active=False,
        posture_ref_q=q_ref.copy(),
    )


def set_joint_position_limits(state: IKState, lower: np.ndarray, upper: np.ndarray):
    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    if lower.shape != state.robot.model.lowerPositionLimit.shape:
        raise ValueError("lower shape mismatch with model lowerPositionLimit.")
    if upper.shape != state.robot.model.upperPositionLimit.shape:
        raise ValueError("upper shape mismatch with model upperPositionLimit.")
    if np.any(upper <= lower):
        raise ValueError("Each upper limit must be greater than lower limit.")
    state.robot.model.lowerPositionLimit = lower
    state.robot.model.upperPositionLimit = upper
    state.q_ref = 0.5 * (lower + upper)
    _replace_configuration_limit(state)


def set_joint_velocity_limits(state: IKState, velocity_limits: np.ndarray):
    velocity_limits = np.asarray(velocity_limits, dtype=float)
    if velocity_limits.shape != state.robot.model.velocityLimit.shape:
        raise ValueError("velocity_limits shape mismatch with model velocityLimit.")
    if np.any(velocity_limits <= 0.0):
        raise ValueError("Each velocity limit must be positive.")
    state.robot.model.velocityLimit = velocity_limits
    _replace_velocity_limit(state)


def set_joint_acceleration_limits(state: IKState, acceleration_limits: np.ndarray):
    acceleration_limits = np.asarray(acceleration_limits, dtype=float)
    nv = state.robot.model.nv
    if acceleration_limits.shape != (nv,):
        raise ValueError(
            f"acceleration_limits shape must be ({nv},), got {acceleration_limits.shape}"
        )
    if np.any(acceleration_limits <= 0.0):
        raise ValueError("acceleration limits must be positive.")
    _replace_acceleration_limit(state, acceleration_limits)


def set_posture_costs(state: IKState, costs: np.ndarray):
    costs = np.asarray(costs, dtype=float)
    if costs.shape != (state.robot.model.nv,):
        raise ValueError("Posture costs must have shape (nv,).")
    if np.any(costs < 0.0):
        raise ValueError("Posture costs must be non-negative.")
    target_q = (
        state.posture_task.target_q.copy()
        if state.posture_task.target_q is not None
        else state.q_ref.copy()
    )
    state.posture_costs = costs.copy()
    state.posture_task = PostureTask(cost=state.posture_costs)
    state.posture_task.set_target(target_q)
    state.tasks[1] = state.posture_task


def set_configuration_limit_gains(state: IKState, gains: np.ndarray):
    gains = np.asarray(gains, dtype=float)
    state.limit_gains = gains.copy()
    _replace_configuration_limit(state)


def set_posture_target(state: IKState, q_target: np.ndarray):
    q_target = np.asarray(q_target, dtype=float)
    if q_target.shape != state.configuration.q.shape:
        raise ValueError("q_target shape mismatch with configuration.q.")
    state.posture_task.set_target(q_target)


def _cart_motion_score(cart_vel: np.ndarray | None) -> float:
    if cart_vel is None:
        return 0.0
    cart_vel = np.asarray(cart_vel, dtype=np.float64)
    if cart_vel.shape != (6,):
        raise ValueError(f"cart_vel must have shape (6,), got {cart_vel.shape}")
    return float(
        np.linalg.norm(cart_vel[:3])
        + PINK_POSTURE_ROT_SPEED_WEIGHT * np.linalg.norm(cart_vel[3:])
    )


def _cart_motion_active(state: IKState, cart_vel: np.ndarray | None) -> bool:
    speed = _cart_motion_score(cart_vel)
    if state.last_cart_motion_active:
        return speed > PINK_POSTURE_CART_SPEED_OFF
    return speed > PINK_POSTURE_CART_SPEED_ON


def update_dynamic_posture(
    state: IKState,
    cart_vel: np.ndarray | None,
    dt: float,
    posture_active: bool | None = None,
    posture_cost_scale: float = 1.0,
) -> None:
    q_now = state.configuration.q.copy()

    if posture_active is False:
        state.posture_motion_gate = 0.0
        state.last_cart_motion_active = False
        set_posture_costs(state, np.zeros(state.robot.model.nv, dtype=np.float64))
        set_posture_target(state, q_now)
        return

    cart_motion_active = _cart_motion_active(state, cart_vel)
    if not cart_motion_active:
        state.posture_motion_gate = 0.0
        state.last_cart_motion_active = False
    else:
        state.posture_motion_gate = 1.0
        state.last_cart_motion_active = True

    costs = np.zeros(state.robot.model.nv, dtype=np.float64)
    cost = PINK_POSTURE_COST * max(float(posture_cost_scale), 0.0)
    for joint_index in PINK_POSTURE_ACTIVE_JOINTS:
        if joint_index >= state.robot.model.nv:
            continue
        costs[joint_index] = state.posture_motion_gate * cost
    set_posture_costs(state, costs)
    set_posture_target(
        state,
        state.posture_ref_q if state.posture_motion_gate > 0.0 else q_now,
    )


def set_target_pose_wxyz(state: IKState, xyz: np.ndarray, quat_wxyz: np.ndarray):
    xyz = np.asarray(xyz, dtype=float)
    quat_wxyz = np.asarray(quat_wxyz, dtype=float)
    if xyz.shape != (3,):
        raise ValueError("xyz must have shape (3,).")
    if quat_wxyz.shape != (4,):
        raise ValueError("quat_wxyz must have shape (4,), in [w, x, y, z].")
    quat_wxyz = quat_wxyz / np.linalg.norm(quat_wxyz)
    quat = pin.Quaternion(
        quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]
    )
    state.end_effector_task.transform_target_to_world = pin.SE3(
        quat.toRotationMatrix(), xyz
    )


def step_and_get(state: IKState, dt: float):
    velocity = solve_ik(
        state.configuration,
        state.tasks,
        dt,
        solver=state.solver,
        limits=state.limits,
    )
    _integrate_after_ik_step(state, velocity, dt)
    q = state.configuration.q.copy()
    return {"q": q, "v": velocity}


def reset_configuration(state: IKState, q_now: np.ndarray):
    q_now = np.asarray(q_now, dtype=float)
    if q_now.shape != state.configuration.q.shape:
        raise ValueError("q_now shape mismatch with configuration.q.")
    state.configuration = pink.Configuration(
        state.robot.model, state.robot.data, q_now
    )
    state.posture_motion_gate = 0.0
    state.last_cart_motion_active = False
    set_posture_costs(state, np.zeros(state.robot.model.nv, dtype=np.float64))
    set_posture_target(state, q_now)
    _clear_acceleration_prev(state)


def _pose_to_rpy_xyz(pose_flan: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    target_xyz = pose_flan[:3]
    target_rpy = pose_flan[3:]
    quat_target = R.from_euler(
        "xyz", np.asarray(target_rpy, dtype=np.float64), degrees=False
    ).as_quat()
    quat_wxyz = np.array(
        [quat_target[3], quat_target[0], quat_target[1], quat_target[2]],
        dtype=np.float64,
    )
    return target_xyz, quat_wxyz


def _configure_pink_state(state: IKState, joint_num: int) -> None:
    # 关节上下限与速度上限来自 URDF；进一步按需求缩放：
    #   effective_vel_limit = urdf_vel_limit * 0.5
    #   effective_acc_limit = urdf_vel_limit * PINK_ACCELERATION_FROM_URDF_VELOCITY_SCALE
    urdf_velocity_limits = np.asarray(
        state.robot.model.velocityLimit[:joint_num], dtype=np.float64
    )
    effective_velocity_limits = urdf_velocity_limits * 0.5
    set_joint_velocity_limits(state, effective_velocity_limits)
    effective_acc_limits = (
        urdf_velocity_limits * PINK_ACCELERATION_FROM_URDF_VELOCITY_SCALE
    )
    set_joint_acceleration_limits(state, effective_acc_limits)
    set_posture_costs(state, np.zeros(state.robot.model.nv, dtype=np.float64))
    set_posture_target(state, state.configuration.q)
    set_configuration_limit_gains(
        state,
        np.array([1.0] * joint_num, dtype=np.float64),
    )


class Pink7AxisIkSolver:
    """7-axis Pink cartesian IK solver (target: flange@base)."""

    def __init__(
        self,
        robot_type: str,
        *,
        joint_num: int = 7,
        trans_max_vel: float = 0.1,
        log_prefix: str = "[Pink7AxisIkSolver]",
    ) -> None:
        del trans_max_vel
        if not str(robot_type).strip():
            raise ValueError("7-axis IK requires non-empty robot_type")
        self.joint_num = int(joint_num)
        self._log_prefix = log_prefix
        self._pending_reset = True
        self._state = create_solver_state(robot_type)
        _configure_pink_state(self._state, self.joint_num)

    def request_reset(self) -> None:
        self._pending_reset = True

    def reset(self, q_current: np.ndarray) -> None:
        reset_configuration(self._state, q_current)
        self._pending_reset = False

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
        if self._pending_reset:
            self.reset(q_current)
        try:
            pose_flan = transform_to_pose(T_flan_in_base)
            target_xyz, quat_wxyz = _pose_to_rpy_xyz(pose_flan)
            set_target_pose_wxyz(
                self._state,
                np.asarray(target_xyz, dtype=np.float64),
                quat_wxyz,
            )
            update_dynamic_posture(
                self._state,
                cart_vel,
                float(dt),
                posture_active,
                posture_cost_scale,
            )
            ik_out = step_and_get(self._state, float(dt))
            q_solution = ik_out["q"].tolist()[: self.joint_num]
            ok = bool(np.all(np.isfinite(q_solution)))
            return q_solution, ok
        except Exception as e:
            print(f"{self._log_prefix} step failed: {e}")
            return q_current.tolist(), False
