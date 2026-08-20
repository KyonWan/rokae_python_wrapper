"""Minimal fake Rokae xCore SDK for dry-run command pipeline tests.

This module intentionally implements only the API surface used by
``rokae_python_wrapper.rokae_server``. It runs the registered realtime callback
in a local 1 kHz thread and logs the final command returned by that callback.
"""

from __future__ import annotations

import csv
import os
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from enum import Enum
from pathlib import Path
from typing import Any, Callable

import numpy as np
from scipy.spatial.transform import Rotation as R


class RtControllerMode(Enum):
    cartesianImpedance = "cartesian_impedance"
    cartesianPosition = "cartesian_position"
    jointImpedance = "joint_impedance"
    jointPosition = "joint_position"


class OperateMode(Enum):
    manual = "manual"
    automatic = "automatic"


class MotionControlMode(Enum):
    Idle = "idle"
    NrtCommandMode = "nrt_command"
    RtCommandMode = "rt_command"


class OperationState(Enum):
    unknown = "unknown"
    idle = "idle"
    moving = "moving"


class CoordinateType(Enum):
    flangeInBase = "flange_in_base"


class PyTypeDouble:
    def __init__(self, value: float = 0.0):
        self._value = float(value)

    def content(self) -> float:
        return self._value

    def set(self, value: float) -> None:
        self._value = float(value)


class PyTypeVectorDouble:
    def __init__(self, values: list[float] | None = None):
        self._values = [float(v) for v in (values or [])]

    def content(self) -> list[float]:
        return list(self._values)

    def set(self, values: list[float] | np.ndarray) -> None:
        self._values = [float(v) for v in values]


class PyTypeVectorInt:
    def __init__(self, values: list[int] | None = None):
        self._values = [int(v) for v in (values or [])]

    def content(self) -> list[int]:
        return list(self._values)

    def set(self, values: list[int] | np.ndarray) -> None:
        self._values = [int(v) for v in values]


class PyTypeVectorArrayDouble2:
    def __init__(self, values: list[list[float]] | None = None):
        self._values = [[float(x) for x in row] for row in (values or [])]

    def content(self) -> list[list[float]]:
        return [list(row) for row in self._values]

    def set(self, values: list[list[float]] | np.ndarray) -> None:
        self._values = [[float(x) for x in row] for row in values]


class PyString:
    def __init__(self, value: str = ""):
        self._value = str(value)

    def content(self) -> str:
        return self._value

    def set(self, value: str) -> None:
        self._value = str(value)


@dataclass
class Load:
    mass: float = 0.0
    cog: list[float] | None = None
    inertia: list[float] | None = None

    def __post_init__(self) -> None:
        self.mass = float(self.mass)
        self.cog = [float(v) for v in (self.cog or [0.0, 0.0, 0.0])]
        self.inertia = [float(v) for v in (self.inertia or [0.0, 0.0, 0.0])]


@dataclass
class Frame:
    frame: list[float] | None = None

    def __post_init__(self) -> None:
        values = [float(v) for v in (self.frame or [0.0] * 6)]
        self.trans = values[:3]
        self.rpy = values[3:6]


@dataclass
class Toolset:
    load: Load
    end: Frame
    ref: Frame


class JointPosition:
    def __init__(self, joints: list[float] | None = None):
        self.joints = [float(v) for v in (joints or [])]
        self.finished = False

    def setFinished(self) -> None:
        self.finished = True


class CartesianPosition:
    def __init__(self, pose: list[float] | None = None):
        self.pose = [float(v) for v in (pose or [])]
        self.hasElbow = False
        self.elbow = 0.0
        self.finished = False

    def setFinished(self) -> None:
        self.finished = True


class MoveAbsJCommand:
    def __init__(self, joint_position: JointPosition, speed: float, zone: float):
        self.joint_position = joint_position
        self.speed = float(speed)
        self.zone = float(zone)


@dataclass
class _RobotInfo:
    id: str
    version: str
    type: str
    joint_num: int
    mac: str


@dataclass
class _CartPosture:
    elbow: float = 0.0


def _set_ok(ec: dict[str, int] | None) -> None:
    if ec is not None:
        ec["ec"] = 0


def _pose_from_flat_transform(values: list[float]) -> list[float]:
    if len(values) == 6:
        return [float(v) for v in values]
    if len(values) != 16:
        return [0.0] * 6
    T = np.asarray(values, dtype=np.float64).reshape(4, 4)
    xyz = T[:3, 3]
    rpy = R.from_matrix(T[:3, :3]).as_euler("xyz", degrees=False)
    return np.concatenate([xyz, rpy]).astype(float).tolist()


class _FakeFk:
    def __init__(self, robot_type: str):
        import pinocchio as pin

        from rokae_python_wrapper.rokae_kinematics.transform_utils import (
            transform_to_pose,
        )
        from rokae_python_wrapper.rokae_kinematics.urdf_presets import (
            resolve_arm_kinematics,
        )

        urdf_path, frame_name = resolve_arm_kinematics(robot_type)
        self._pin = pin
        self._transform_to_pose = transform_to_pose
        self._model = pin.buildModelFromUrdf(urdf_path)
        self._data = self._model.createData()
        self._frame_id = self._model.getFrameId(frame_name)

    def pose(self, q: np.ndarray) -> np.ndarray:
        q_model = np.asarray(q, dtype=np.float64)
        if q_model.shape[0] < self._model.nq:
            padded = np.zeros(self._model.nq, dtype=np.float64)
            padded[: q_model.shape[0]] = q_model
            q_model = padded
        else:
            q_model = q_model[: self._model.nq]
        self._pin.forwardKinematics(self._model, self._data, q_model)
        self._pin.updateFramePlacements(self._model, self._data)
        return self._transform_to_pose(self._data.oMf[self._frame_id].homogeneous)


class _CommandLogger:
    def __init__(self, robot_ip: str, joint_num: int):
        log_dir = Path(os.environ.get("ROKAE_FAKE_SDK_LOG_DIR", "/tmp/rokae_fake_sdk_logs"))
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_ip = robot_ip.replace(":", "_").replace("/", "_")
        self.path = log_dir / f"fake_rokae_{safe_ip}_{joint_num}dof_pid{os.getpid()}_{stamp}.csv"
        self.log_every_n = max(1, int(os.environ.get("ROKAE_FAKE_SDK_LOG_EVERY_N", "1")))
        self._file = self.path.open("w", newline="", encoding="utf-8")
        fieldnames = (
            ["t_monotonic", "seq", "mode", "joint_num", "psi", "elbow", "finished", "callback_dt_ms"]
            + [f"joint_pos_cmd{i}" for i in range(7)]
            + [f"cart_pos_cmd{i}" for i in range(6)]
        )
        self._writer = csv.DictWriter(self._file, fieldnames=fieldnames)
        self._writer.writeheader()
        self._rows_since_flush = 0
        self._closed = False

    def write(
        self,
        *,
        t_monotonic: float,
        seq: int,
        mode: str,
        joint_num: int,
        joint_pos: np.ndarray | None,
        cart_pos: np.ndarray | None,
        psi: float,
        elbow: float,
        finished: bool,
        callback_dt_ms: float,
    ) -> None:
        if seq % self.log_every_n != 0:
            return
        row: dict[str, Any] = {
            "t_monotonic": f"{t_monotonic:.9f}",
            "seq": seq,
            "mode": mode,
            "joint_num": joint_num,
            "psi": f"{psi:.9f}",
            "elbow": f"{elbow:.9f}",
            "finished": int(finished),
            "callback_dt_ms": f"{callback_dt_ms:.6f}",
        }
        for i in range(7):
            row[f"joint_pos_cmd{i}"] = "" if joint_pos is None or i >= len(joint_pos) else f"{joint_pos[i]:.9f}"
        for i in range(6):
            row[f"cart_pos_cmd{i}"] = "" if cart_pos is None or i >= len(cart_pos) else f"{cart_pos[i]:.9f}"
        self._writer.writerow(row)
        self._rows_since_flush += 1
        if self._rows_since_flush >= 1000:
            self.flush()

    def flush(self) -> None:
        if self._closed:
            return
        self._file.flush()
        self._rows_since_flush = 0

    def close(self) -> None:
        if self._closed:
            return
        self._file.flush()
        self._file.close()
        self._closed = True


class _FakeRtController:
    CONTROL_PERIOD = 0.001

    def __init__(self, robot: "_FakeRobot"):
        self._robot = robot
        self._callback: Callable[[], JointPosition | CartesianPosition] | None = None
        self._callback_kind = ""
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def setEndEffectorFrame(self, _frame: list[float], ec: dict[str, int]) -> None:
        _set_ok(ec)

    def setLoad(self, _load: Load, ec: dict[str, int]) -> None:
        _set_ok(ec)

    def setCartesianImpedance(self, _factors: list[float], ec: dict[str, int]) -> None:
        _set_ok(ec)

    def setJointImpedance(self, _factors: list[float], ec: dict[str, int]) -> None:
        _set_ok(ec)

    def startMove(self, _mode: RtControllerMode) -> None:
        self._robot._operation_state = OperationState.moving

    def setControlLoopJoi(self, callback: Callable[[], JointPosition]) -> None:
        self._callback = callback
        self._callback_kind = "joint_pos"

    def setControlLoopCar(self, callback: Callable[[], CartesianPosition]) -> None:
        self._callback = callback
        self._callback_kind = "cart_pos"

    def startLoop(self, blocking: bool = False) -> None:
        if self._callback is None:
            raise RuntimeError("fake RT control loop callback is not set")
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="fake-rokae-rt-loop")
        self._thread.start()
        if blocking:
            self._thread.join()

    def stopLoop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._robot._operation_state = OperationState.idle
        self._robot._flush_log()

    def disconnectNetwork(self) -> None:
        self.stopLoop()

    def _loop(self) -> None:
        next_time = time.perf_counter()
        seq = 0
        while not self._stop_event.is_set():
            callback = self._callback
            if callback is None:
                break
            t0 = time.perf_counter()
            cmd = callback()
            t1 = time.perf_counter()
            finished = bool(getattr(cmd, "finished", False))
            self._robot._apply_rt_command(
                cmd,
                seq=seq,
                mode=self._callback_kind,
                callback_dt_ms=(t1 - t0) * 1000.0,
                finished=finished,
            )
            seq += 1
            if finished:
                break
            next_time += self.CONTROL_PERIOD
            sleep_time = next_time - time.perf_counter()
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)
            else:
                next_time = time.perf_counter()
        self._robot._operation_state = OperationState.idle


class _FakeRobot:
    CONTROL_PERIOD = 0.001

    def __init__(self, robot_ip: str, host_ip: str, joint_num: int, robot_type: str):
        self.robot_ip = robot_ip
        self.host_ip = host_ip
        self.joint_num = int(joint_num)
        self.robot_type = robot_type
        self._operate_mode = OperateMode.manual
        self._motion_mode = MotionControlMode.Idle
        self._operation_state = OperationState.idle
        self._toolset = Toolset(Load(), Frame(), Frame())
        self._lock = threading.Lock()
        self._rt_controller = _FakeRtController(self)
        self._logger = _CommandLogger(robot_ip, self.joint_num)
        self._pending_move: MoveAbsJCommand | None = None
        self._fk: _FakeFk | None = None
        try:
            self._fk = _FakeFk(robot_type)
        except Exception:
            self._fk = None
        self._state: dict[str, np.ndarray | float] = {
            "q_m": np.zeros(self.joint_num, dtype=np.float64),
            "q_c": np.zeros(self.joint_num, dtype=np.float64),
            "dq_m": np.zeros(self.joint_num, dtype=np.float64),
            "pos_abc_m": np.zeros(6, dtype=np.float64),
            "pos_vel_m": np.zeros(6, dtype=np.float64),
            "tau_ext_base": np.zeros(6, dtype=np.float64),
            "psi_m": 0.0,
        }
        self._update_cart_from_joint_state_locked()
        self._last_update_time = time.perf_counter()

    def robotInfo(self, ec: dict[str, int]) -> _RobotInfo:
        _set_ok(ec)
        return _RobotInfo(
            id=f"fake-{self.robot_type}",
            version="fake-1.0",
            type=self.robot_type,
            joint_num=self.joint_num,
            mac="00:00:00:00:00:00",
        )

    def setOperateMode(self, mode: OperateMode, ec: dict[str, int]) -> None:
        self._operate_mode = mode
        _set_ok(ec)

    def operateMode(self, ec: dict[str, int]) -> OperateMode:
        _set_ok(ec)
        return self._operate_mode

    def setRtNetworkTolerance(self, _tolerance: int, ec: dict[str, int]) -> None:
        _set_ok(ec)

    def setMotionControlMode(self, mode: MotionControlMode, ec: dict[str, int], *_args: Any) -> None:
        self._motion_mode = mode
        _set_ok(ec)

    def setPowerState(self, enabled: bool, ec: dict[str, int]) -> None:
        if not enabled:
            self._flush_log()
        _set_ok(ec)

    def getRtMotionController(self) -> _FakeRtController:
        return self._rt_controller

    def setToolset(self, toolset: Toolset, ec: dict[str, int]) -> None:
        self._toolset = toolset
        _set_ok(ec)

    def calibrateForceSensor(self, all_axes: bool, axis_index: int, ec: dict[str, int]) -> None:
        _ = (all_axes, axis_index)
        _set_ok(ec)

    def setxPanelRS485(self, opt: int, if_rs485: bool, ec: dict[str, int]) -> None:
        _ = (opt, if_rs485)
        _set_ok(ec)

    def XPRWModbusRTUReg(
        self,
        slave_addr: int,
        function_code: int,
        start_addr: int,
        data_type: str,
        length: int,
        buffer: PyTypeVectorInt,
        is_read: bool,
        ec: dict[str, int],
    ) -> None:
        _ = (slave_addr, function_code, start_addr, data_type, length, buffer, is_read)
        _set_ok(ec)

    def jointPos(self, ec: dict[str, int]) -> list[float]:
        _set_ok(ec)
        with self._lock:
            return np.asarray(self._state["q_m"], dtype=np.float64).tolist()

    def getSoftLimit(self, out: PyTypeVectorArrayDouble2, ec: dict[str, int]) -> None:
        out.set([[-6.283185307179586, 6.283185307179586] for _ in range(self.joint_num)])
        _set_ok(ec)

    def posture(self, _coordinate_type: CoordinateType, ec: dict[str, int]) -> list[float]:
        _set_ok(ec)
        with self._lock:
            return np.asarray(self._state["pos_abc_m"], dtype=np.float64).tolist()

    def cartPosture(self, _coordinate_type: CoordinateType, ec: dict[str, int]) -> _CartPosture:
        _set_ok(ec)
        with self._lock:
            return _CartPosture(float(self._state["psi_m"]))

    def baseFrame(self, ec: dict[str, int]) -> list[float]:
        _set_ok(ec)
        return [0.0] * 6

    def startReceiveRobotState(self, _period: Any, _names: list[str]) -> None:
        self._operation_state = OperationState.moving

    def stopReceiveRobotState(self) -> None:
        self._operation_state = OperationState.idle

    def updateRobotState(self, _period: Any) -> None:
        pass

    def getStateData(self, name: str, out: PyTypeVectorDouble | PyTypeDouble, count: int | None = None) -> None:
        with self._lock:
            value = self._state.get(name)
            if value is None:
                raise KeyError(f"unknown fake state data: {name}")
            if isinstance(out, PyTypeDouble):
                out.set(float(value))
            else:
                arr = np.asarray(value, dtype=np.float64)
                if count is not None:
                    arr = arr[:count]
                out.set(arr)

    def operationState(self, ec: dict[str, int]) -> OperationState:
        _set_ok(ec)
        return self._operation_state

    def moveReset(self, ec: dict[str, int]) -> None:
        self._pending_move = None
        self._operation_state = OperationState.idle
        _set_ok(ec)

    def moveAppend(self, commands: list[MoveAbsJCommand], cmd_id: PyString, ec: dict[str, int]) -> None:
        self._pending_move = commands[-1] if commands else None
        cmd_id.set("fake-move-0")
        _set_ok(ec)

    def moveStart(self, ec: dict[str, int]) -> None:
        if self._pending_move is not None:
            joints = np.asarray(self._pending_move.joint_position.joints, dtype=np.float64)
            self._set_joint_state(joints, np.zeros_like(joints))
        self._operation_state = OperationState.idle
        _set_ok(ec)

    def _set_joint_state(self, joints: np.ndarray, dq: np.ndarray) -> None:
        with self._lock:
            joints = np.asarray(joints, dtype=np.float64)[: self.joint_num]
            dq = np.asarray(dq, dtype=np.float64)[: self.joint_num]
            self._state["q_m"] = joints.copy()
            self._state["q_c"] = joints.copy()
            self._state["dq_m"] = dq.copy()
            self._update_cart_from_joint_state_locked()

    def _update_cart_from_joint_state_locked(self) -> None:
        if self._fk is None:
            return
        joints = np.asarray(self._state["q_m"], dtype=np.float64)
        self._state["pos_abc_m"] = self._fk.pose(joints)

    def _apply_rt_command(
        self,
        cmd: JointPosition | CartesianPosition,
        *,
        seq: int,
        mode: str,
        callback_dt_ms: float,
        finished: bool,
    ) -> None:
        now = time.perf_counter()
        joint_pos = None
        cart_pos = None
        elbow = 0.0
        with self._lock:
            if isinstance(cmd, JointPosition):
                joints = np.asarray(cmd.joints, dtype=np.float64)[: self.joint_num]
                prev = np.asarray(self._state["q_m"], dtype=np.float64)
                dt = max(now - self._last_update_time, self.CONTROL_PERIOD)
                dq = (joints - prev) / dt
                self._state["q_m"] = joints.copy()
                self._state["q_c"] = joints.copy()
                self._state["dq_m"] = dq.copy()
                self._update_cart_from_joint_state_locked()
                joint_pos = joints.copy()
            elif isinstance(cmd, CartesianPosition):
                pose = np.asarray(_pose_from_flat_transform(cmd.pose), dtype=np.float64)
                prev = np.asarray(self._state["pos_abc_m"], dtype=np.float64)
                dt = max(now - self._last_update_time, self.CONTROL_PERIOD)
                self._state["pos_abc_m"] = pose.copy()
                self._state["pos_vel_m"] = (pose - prev) / dt
                if cmd.hasElbow:
                    self._state["psi_m"] = float(cmd.elbow)
                cart_pos = pose.copy()
                elbow = float(cmd.elbow)
            self._last_update_time = now
            psi = float(self._state["psi_m"])
        self._logger.write(
            t_monotonic=now,
            seq=seq,
            mode=mode,
            joint_num=self.joint_num,
            joint_pos=joint_pos,
            cart_pos=cart_pos,
            psi=psi,
            elbow=elbow,
            finished=finished,
            callback_dt_ms=callback_dt_ms,
        )

    def _flush_log(self) -> None:
        self._logger.flush()

    def shutdown(self) -> None:
        self._rt_controller.stopLoop()
        self._logger.close()


class xMateRobot(_FakeRobot):
    def __init__(self, robot_ip: str, host_ip: str = "127.0.0.1"):
        super().__init__(robot_ip, host_ip, joint_num=6, robot_type="xMate")


class xMateErProRobot(_FakeRobot):
    def __init__(self, robot_ip: str, host_ip: str = "127.0.0.1"):
        super().__init__(robot_ip, host_ip, joint_num=6, robot_type="xMateErPro")


class ArRobot(_FakeRobot):
    def __init__(self, robot_ip: str, host_ip: str = "127.0.0.1"):
        super().__init__(robot_ip, host_ip, joint_num=7, robot_type="AR5-5_07R-W4C1C1")
