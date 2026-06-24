#!/bin/bash
# rokae_python_wrapper 唯一 Shell 入口（与 lerobot_rokae/scripts/record/rokae_record.sh 同思路）：
#   cd 本包根目录 → 可选 ARM_CONTROL_CPUS → 透传。
#
# --- 推荐：YAML 配置（见 config/server/*.example.yaml；kind: single / dual）---
#   ./scripts/rokae_run.sh --config config/server/single.example.yaml
#   ./scripts/rokae_run.sh config/server/single.example.yaml
#   ./scripts/rokae_run.sh --config config/server/dual.example.yaml   # 双臂
#
# --- 兼容：直接调用子模块（等价 python -m rokae_python_wrapper.<模块>；夹爪建议走 YAML 内嵌 gripper）---
#   ./scripts/rokae_run.sh rokae_zmq_server --robot_ip=... ...
#   ./scripts/rokae_run.sh rokae_gripper_server ...   # 仅高级/脚本编排场景
#
# 绑核: 默认使用已隔离的 CPU 6；临时调整可在命令前覆盖 ARM_CONTROL_CPUS。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT" || exit 1

_exec_python() {
    if [[ -n "${ARM_CONTROL_CPUS:-}" ]]; then
        exec taskset -c "$ARM_CONTROL_CPUS" python "$@"
    else
        exec python "$@"
    fi
}

# YAML 入口（首参为配置文件）
if [[ $# -eq 1 && ( "${1}" == *.yaml || "${1}" == *.yml ) ]]; then
    _exec_python -m rokae_python_wrapper.rokae_launch "$1"
fi
if [[ "${1:-}" == --config || "${1:-}" == -c ]]; then
    [[ $# -ge 2 ]] || { echo "用法: $0 --config <文件.yaml>"; exit 1; }
    CFG=$2
    shift 2
    _exec_python -m rokae_python_wrapper.rokae_launch "$CFG" "$@"
fi

usage() {
    echo "用法:" >&2
    echo "  $0 --config <file.yaml>   |   $0 <file.yaml>" >&2
    echo "  $0 rokae_zmq_server [参数...]   |   $0 rokae_gripper_server [参数...]" >&2
    exit 1
}

[[ $# -lt 1 ]] && usage
sub=$1
shift

case "$sub" in
    rokae_zmq_server | rokae_gripper_server)
        _exec_python -m "rokae_python_wrapper.$sub" "$@"
        ;;
    *)
        usage
        ;;
esac
