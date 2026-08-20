"""YAML 启动 rokae：无夹爪时仅启动臂侧进程，否则先起夹爪再起臂侧。依赖 PyYAML。"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import yaml

# 与 rokae_zmq_server argparse 一致
_ARM_SERVER_CLI_KEYS = (
    "robot_ip host_ip zmq_port joint_num zmq_transport reset_joint_pos gripper_address "
    "tool_mass tool_cog tool_inertia tool_end_pos tool_ref_pos joint_coupling_vertices "
    "fake_sdk fake_sdk_log_dir fake_sdk_log_every_n"
).split()


def _fmt(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (list, tuple)):
        return ",".join(_fmt(x) for x in v)
    return str(v)


def _arm_server_argv(d: dict[str, Any]) -> list[str]:
    return [f"--{k}={_fmt(d[k])}" for k in _ARM_SERVER_CLI_KEYS if k in d and d[k] is not None]


def _end_effector_config(arm: dict[str, Any]) -> dict[str, Any]:
    """Return normalized end-effector config from the YAML object."""
    legacy_keys = ("gripper_port", "gripper_slave_addr", "open_angles", "close_angles", "gripper_cpu")
    found_legacy_keys = [k for k in legacy_keys if k in arm]
    if found_legacy_keys:
        raise ValueError(
            "Gripper fields must be nested under 'end_effector'; "
            f"move these top-level fields: {', '.join(found_legacy_keys)}"
        )

    raw = arm.get("end_effector", "none")
    if not isinstance(raw, dict):
        raise ValueError("end_effector must be a mapping, for example: end_effector: {type: 'none'}")

    cfg = dict(raw)
    cfg.setdefault("port", 5557)
    cfg.setdefault("slave_addr", "0x28")
    if "type" not in cfg:
        raise ValueError("end_effector.type is required")
    return cfg


def _grip_argv(ip: str, jn: int, ee: dict[str, Any]) -> list[str]:
    a = [
        f"--robot_ip={ip}",
        f"--joint_num={jn}",
        f"--end_effector={ee['type']}",
        f"--gripper_port={ee['port']}",
        f"--gripper_slave_addr={ee['slave_addr']}",
    ]
    if ee.get("open_angles") is not None:
        a.append(f"--open_angles={_fmt(ee['open_angles'])}")
    if ee.get("close_angles") is not None:
        a.append(f"--close_angles={_fmt(ee['close_angles'])}")
    return a


def _taskset_prefix(cpus: Any) -> list[str]:
    """将配置里的 cpu 值转成 `taskset -c <cpus>` 前缀；为空则不绑核。

    cpus 可为单核 "0"、列表 "0,1" 或区间 "0-3"（与 taskset -c 语法一致）。
    """
    if cpus is None:
        return []
    spec = str(cpus).strip()
    if not spec:
        return []
    return ["taskset", "-c", spec]


def _popen(mod: str, args: list[str], log: str | None, cpus: Any = None) -> subprocess.Popen:
    cmd = [*_taskset_prefix(cpus), sys.executable, "-m", f"rokae_python_wrapper.{mod}", *args]
    out: Any = subprocess.DEVNULL
    if log:
        out = open(log, "ab", buffering=0)
    return subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)


def _single_flat(raw: dict[str, Any]) -> dict[str, Any]:
    d = {k: v for k, v in raw.items() if k not in ("server", "kind", "schema_version")}
    srv = raw.get("server") or {}
    if "port" in srv:
        d["zmq_port"] = srv["port"]
    if "transport" in srv:
        d["zmq_transport"] = srv["transport"]
    d.setdefault("joint_num", 7)
    d.setdefault("zmq_port", 5555)
    d.setdefault("zmq_transport", "ipc")
    return d


def run_single(cfg: dict[str, Any]) -> None:
    d = _single_flat(cfg)
    ee = _end_effector_config(d)
    if ee["type"] != "none":
        _popen(
            "rokae_gripper_server",
            _grip_argv(d["robot_ip"], d["joint_num"], ee),
            f"rokae_gripper_{ee['port']}.log",
            cpus=ee.get("cpu"),
        )
        time.sleep(1)
        d["gripper_address"] = f"ipc:///tmp/rokae_gripper_{ee['port']}"
    flat = {k: d[k] for k in _ARM_SERVER_CLI_KEYS if k in d and d[k] is not None}
    arm_cmd = [sys.executable, "-m", "rokae_python_wrapper.rokae_zmq_server", *_arm_server_argv(flat)]
    cpu_prefix = _taskset_prefix(d.get("cpu"))
    if cpu_prefix:
        # 用 taskset 接管本进程，绑定臂侧主服务到指定核
        os.execvp(cpu_prefix[0], [*cpu_prefix, *arm_cmd])
    os.execv(sys.executable, arm_cmd)


def _dual_side_flat(arm: dict[str, Any]) -> dict[str, Any]:
    srv = arm["server"]
    ee = _end_effector_config(arm)
    jn = arm.get("joint_num", 7)
    out: dict[str, Any] = {
        "robot_ip": arm["robot_ip"],
        "host_ip": arm["host_ip"],
        "zmq_port": srv["port"],
        "joint_num": jn,
        "zmq_transport": srv.get("transport", "ipc"),
        "reset_joint_pos": arm["reset_joint_pos"],
    }
    if ee["type"] != "none":
        out["gripper_address"] = f"ipc:///tmp/rokae_gripper_{ee['port']}"
    for k in (
        "tool_mass",
        "tool_cog",
        "tool_inertia",
        "tool_end_pos",
        "tool_ref_pos",
        "joint_coupling_vertices",
        "fake_sdk",
        "fake_sdk_log_dir",
        "fake_sdk_log_every_n",
    ):
        if arm.get(k) is not None:
            out[k] = arm[k]
    return out


def run_dual(cfg: dict[str, Any]) -> None:
    ps: list[subprocess.Popen] = []

    def stop() -> None:
        for p in ps:
            if p.poll() is None:
                p.terminate()
        for p in ps:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()

    def onsig(*_: Any) -> None:
        print("正在停止...", flush=True)
        stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, onsig)
    signal.signal(signal.SIGTERM, onsig)

    for label, arm, glog in (("左臂", cfg["left"], "rokae_left_gripper.log"), ("右臂", cfg["right"], "rokae_right_gripper.log")):
        ee = _end_effector_config(arm)
        if ee["type"] != "none":
            print(f"启动{label}夹爪...", flush=True)
            jn = arm.get("joint_num", 7)
            ps.append(
                _popen(
                    "rokae_gripper_server",
                    _grip_argv(arm["robot_ip"], jn, ee),
                    glog,
                    cpus=ee.get("cpu"),
                )
            )
    time.sleep(1)
    left, right = _dual_side_flat(cfg["left"]), _dual_side_flat(cfg["right"])
    print("启动左臂主服务...", flush=True)
    ps.append(_popen("rokae_zmq_server", _arm_server_argv(left), "rokae_left_server.log", cpus=cfg["left"].get("cpu")))
    time.sleep(2)
    print("启动右臂主服务...", flush=True)
    ps.append(_popen("rokae_zmq_server", _arm_server_argv(right), "rokae_right_server.log", cpus=cfg["right"].get("cpu")))
    print("已启动。Ctrl+C 退出。", flush=True)
    while True:
        time.sleep(1)
        for p in ps:
            if p.poll() is not None:
                print(f"子进程退出 code={p.returncode}", flush=True)
                stop()
                sys.exit(p.returncode or 1)


def main() -> None:
    ap = argparse.ArgumentParser(description="rokae_launch")
    ap.add_argument("config", type=Path)
    args = ap.parse_args()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    k = cfg["kind"]
    if k == "single":
        run_single(cfg)
    elif k == "dual":
        run_dual(cfg)
    else:
        sys.exit(f"未知 kind: {k}，支持 single / dual")


if __name__ == "__main__":
    main()
