"""Pink + Pinocchio 7 轴 IK 封装（无 mesh 的 URDF 运动学模型）。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin
import qpsolvers

import pink
from pink import solve_ik
from pink.limits import AccelerationLimit, ConfigurationLimit, VelocityLimit
from pink.tasks import FrameTask, PostureTask
from pinocchio.robot_wrapper import RobotWrapper

# ---------------------------------------------------------------------------
# Limit 子类
# ---------------------------------------------------------------------------


class SafeAccelerationLimit(AccelerationLimit):
    """制动距离项 sqrt 前将裕量裁剪为非负，避免贴限位时出现 NaN / RuntimeWarning。"""

    def compute_qp_inequalities(
        self,
        configuration: pink.Configuration,
        dt: float,
    ):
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
    """支持逐关节 configuration limit gain。"""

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

    def compute_qp_inequalities(
        self, configuration: pink.Configuration, dt: float
    ):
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


# ---------------------------------------------------------------------------
# 内部：构建与替换
# ---------------------------------------------------------------------------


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
    state.limits[2] = state.acceleration_limit


def _integrate_after_ik_step(state: IKState, velocity: np.ndarray, dt: float) -> None:
    state.configuration.integrate_inplace(velocity, dt)
    state.acceleration_limit.set_last_integration(velocity, dt)


def _clear_acceleration_prev(state: IKState) -> None:
    if state.acceleration_limit.projection_matrix is not None:
        state.acceleration_limit.Delta_q_prev.fill(0.0)


# ---------------------------------------------------------------------------
# 工厂
# ---------------------------------------------------------------------------


def create_solver_state(
    urdf_path: str,
    end_effector_frame: str = "AR5-5_07L-W4C4A2_link7",
) -> IKState:
    """仅从 URDF 建运动学模型，不加载 STL。"""
    model = pin.buildModelFromUrdf(urdf_path)
    robot = RobotWrapper(model)
    end_effector_task = FrameTask(
        end_effector_frame,
        position_cost=1.0,
        orientation_cost=1.0,
        lm_damping=0.1,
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
    )


# ---------------------------------------------------------------------------
# 模型与任务参数
# ---------------------------------------------------------------------------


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
    """各关节加速度上限（rad/s²），形状 (model.nv,)。"""
    acceleration_limits = np.asarray(acceleration_limits, dtype=float)
    nv = state.robot.model.nv
    if acceleration_limits.shape != (nv,):
        raise ValueError(
            f"acceleration_limits 须为 ({nv},)，当前 {acceleration_limits.shape}。"
        )
    if np.any(acceleration_limits <= 0.0):
        raise ValueError("各关节加速度上限须为正。")
    _replace_acceleration_limit(state, acceleration_limits)


def set_posture_costs(state: IKState, costs: np.ndarray):
    costs = np.asarray(costs, dtype=float)
    if costs.shape != (state.robot.model.nv,):
        raise ValueError("Posture costs must have shape (nv,).")
    if np.any(costs < 0.0):
        raise ValueError("Posture costs must be non-negative.")
    state.posture_costs = costs.copy()
    state.posture_task = PostureTask(cost=state.posture_costs)
    state.posture_task.set_target(state.q_ref)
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


def get_target_pose_wxyz(state: IKState):
    target = state.end_effector_task.transform_target_to_world
    quat_xyzw = pin.Quaternion(target.rotation).coeffs()
    quat_wxyz = np.array(
        [quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]], dtype=float
    )
    return target.translation.copy(), quat_wxyz


# ---------------------------------------------------------------------------
# 步进与复位
# ---------------------------------------------------------------------------


def solve_step(state: IKState, dt: float):
    velocity = solve_ik(
        state.configuration,
        state.tasks,
        dt,
        solver=state.solver,
        limits=state.limits,
    )
    _integrate_after_ik_step(state, velocity, dt)
    return velocity


def compute_tracking_error(state: IKState):
    target = state.end_effector_task.transform_target_to_world
    current = state.configuration.get_transform_frame_to_world(
        state.end_effector_task.frame
    )
    position_error = np.linalg.norm(target.translation - current.translation)
    rotation_error = pin.log3(target.rotation.T @ current.rotation)
    orientation_error = np.linalg.norm(rotation_error)
    return position_error, orientation_error


def step_and_get(state: IKState, dt: float):
    v = solve_step(state, dt)
    q = state.configuration.q.copy()
    pos_err, ori_err = compute_tracking_error(state)
    return {"q": q, "v": v, "pos_err": pos_err, "ori_err": ori_err}


def reset_configuration(state: IKState, q_now: np.ndarray):
    q_now = np.asarray(q_now, dtype=float)
    if q_now.shape != state.configuration.q.shape:
        raise ValueError("q_now shape mismatch with configuration.q.")
    state.configuration = pink.Configuration(
        state.robot.model, state.robot.data, q_now
    )
    _clear_acceleration_prev(state)
