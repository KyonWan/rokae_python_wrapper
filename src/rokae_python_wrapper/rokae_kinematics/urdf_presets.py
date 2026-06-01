"""
URDF 路径与末端 frame：根据 ``robot.robotInfo`` 返回的机型名在 ``rokae_urdf/`` 中自动匹配。
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

_ROKA_URDF_ROOT = Path(__file__).resolve().parent / "rokae_urdf"

_EE_SUFFIX_PRIORITY = ("_tcp", "_flan_link")


def urdf_root() -> Path:
    return _ROKA_URDF_ROOT


def list_available_urdf_models() -> list[str]:
    """返回 ``rokae_urdf`` 目录下所有可用机型名（不含 .urdf 后缀）。"""
    return sorted(p.stem for p in _ROKA_URDF_ROOT.glob("*.urdf"))


def _normalize_robot_type(robot_type: str) -> str:
    # robotInfo.type 可能带点号（如 xCore 机型字符串），与 rokae_urdf 文件名 stem 对齐前先去掉
    name = str(robot_type).strip().replace(".", "")
    if not name:
        raise ValueError("robot_type 为空，无法解析 URDF")
    return name


def find_urdf_path(robot_type: str) -> str:
    """
    按机型名在 ``rokae_urdf`` 中查找 URDF 文件。

    匹配顺序：``{type}.urdf`` 精确匹配 → 文件名 stem 与 type 忽略大小写相等 →
    stem 包含 type 或 type 包含 stem（唯一匹配时）。
    """
    name = _normalize_robot_type(robot_type)
    if not _ROKA_URDF_ROOT.is_dir():
        raise FileNotFoundError(f"URDF 目录不存在: {_ROKA_URDF_ROOT}")

    exact = _ROKA_URDF_ROOT / f"{name}.urdf"
    if exact.is_file():
        return str(exact.resolve())

    available = list(_ROKA_URDF_ROOT.glob("*.urdf"))
    if not available:
        raise FileNotFoundError(f"URDF 目录为空: {_ROKA_URDF_ROOT}")

    lower = name.lower()
    ci_matches = [p for p in available if p.stem.lower() == lower]
    if len(ci_matches) == 1:
        return str(ci_matches[0].resolve())
    if len(ci_matches) > 1:
        stems = [p.stem for p in ci_matches]
        raise ValueError(
            f"机型 {name!r} 对应多个 URDF（忽略大小写）: {stems}；请精简 rokae_urdf 或修正 robotInfo.type"
        )

    partial = [
        p
        for p in available
        if lower in p.stem.lower() or p.stem.lower() in lower
    ]
    if len(partial) == 1:
        return str(partial[0].resolve())
    if len(partial) > 1:
        stems = [p.stem for p in partial]
        raise ValueError(
            f"机型 {name!r} 匹配到多个 URDF: {stems}；请保证 robotInfo.type 与文件名一一对应"
        )

    known = [p.stem for p in available]
    raise FileNotFoundError(
        f"未找到机型 {name!r} 的 URDF；请在 {_ROKA_URDF_ROOT} 下添加 "
        f"{{type}}.urdf。当前可用: {known}"
    )


def find_end_effector_frame(urdf_path: str) -> str:
    """从 URDF 中解析末端 link：优先 ``*_tcp``，其次 ``*_flan_link``。"""
    path = Path(urdf_path)
    if not path.is_file():
        raise FileNotFoundError(f"URDF 不存在: {urdf_path}")

    root = ET.parse(path).getroot()
    link_names = [
        elem.get("name")
        for elem in root.findall("link")
        if elem.get("name")
    ]
    if not link_names:
        raise ValueError(f"URDF 中无 link: {urdf_path}")

    for suffix in _EE_SUFFIX_PRIORITY:
        matches = [n for n in link_names if n.endswith(suffix)]
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            raise ValueError(
                f"URDF {path.name} 中存在多个 {suffix!r} link: {matches}；请显式指定末端 frame"
            )

    raise ValueError(
        f"URDF {path.name} 中未找到末端 link（期望后缀 {_EE_SUFFIX_PRIORITY}）；"
        f"已有 link: {link_names}"
    )


def resolve_arm_kinematics(robot_type: str) -> tuple[str, str]:
    """根据 ``robotInfo.type`` 返回 (urdf_path, end_effector_frame)。"""
    urdf_path = find_urdf_path(robot_type)
    ee_frame = find_end_effector_frame(urdf_path)
    return urdf_path, ee_frame


def resolve_dual_arm_kinematics_from_types(
    left_robot_type: str,
    right_robot_type: str,
) -> tuple[str, str, str, str]:
    """双臂：左右各按各自机型解析 URDF 与末端 frame。"""
    l_urdf, l_ee = resolve_arm_kinematics(left_robot_type)
    r_urdf, r_ee = resolve_arm_kinematics(right_robot_type)
    return l_urdf, r_urdf, l_ee, r_ee


def resolve_single_arm_kinematics_from_type(robot_type: str) -> tuple[str, str]:
    """单臂：按机型解析 URDF 与末端 frame。"""
    return resolve_arm_kinematics(robot_type)
