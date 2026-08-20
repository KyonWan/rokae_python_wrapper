"""Load the bundled Rokae xCore SDK extension from the official Release tree."""

from __future__ import annotations

import importlib.machinery
import importlib.util
import os
import platform
import sys
import sysconfig
from pathlib import Path


def _release_sdk_dir() -> Path:
    release_linux = Path(__file__).resolve().parent / "Release" / "linux"
    machine = platform.machine().lower()
    if machine in {"x86_64", "amd64"}:
        return release_linux
    if machine in {"aarch64", "arm64"}:
        return release_linux / "arm"
    raise ImportError(f"Unsupported platform architecture for Rokae SDK: {machine!r}")


def _extension_suffixes() -> list[str]:
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    suffixes = [suffix] if suffix else []
    for item in importlib.machinery.EXTENSION_SUFFIXES:
        if item not in suffixes:
            suffixes.append(item)
    return suffixes


def _find_xcore_sdk_binary() -> Path:
    sdk_dir = _release_sdk_dir()
    for suffix in _extension_suffixes():
        candidate = sdk_dir / f"xCoreSDK_python{suffix}"
        if candidate.exists():
            return candidate

    version_tag = f"cpython-{sys.version_info.major}{sys.version_info.minor}"
    matches = sorted(sdk_dir.glob(f"xCoreSDK_python.{version_tag}-*.so"))
    if matches:
        return matches[0]

    available = ", ".join(path.name for path in sorted(sdk_dir.glob("xCoreSDK_python*.so")))
    raise ImportError(
        "No matching Rokae SDK binary found under "
        f"{sdk_dir}. Python={sys.version_info.major}.{sys.version_info.minor}, "
        f"arch={platform.machine()!r}. Available: {available or 'none'}"
    )


def _load_xcore_sdk():
    module_name = f"{__name__}.xCoreSDK_python"
    if module_name in sys.modules:
        return sys.modules[module_name]

    if os.environ.get("ROKAE_FAKE_SDK", "").lower() in {"1", "true", "yes", "on"}:
        from . import fake_xCoreSDK_python as module

        sys.modules[module_name] = module
        return module

    sdk_binary = _find_xcore_sdk_binary()
    spec = importlib.util.spec_from_file_location(module_name, sdk_binary)
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load Rokae SDK binary: {sdk_binary}")

    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


xCoreSDK_python = _load_xcore_sdk()

__all__ = ["xCoreSDK_python"]
