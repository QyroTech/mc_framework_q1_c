#!/usr/bin/env bash
# 启动脚本 - 在机器人上运行 mc_framework_q1_c
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# ── 自动检测平台，选择合适的构建目录 ──
HOST_ARCH=$(uname -m)

if [[ "$HOST_ARCH" == "aarch64" || "$HOST_ARCH" == "arm64" ]]; then
  if [[ -d "${SCRIPT_DIR}/build-aarch64" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build-aarch64"
    echo "🔧 ARM platform (${HOST_ARCH}), using: build-aarch64"
  elif [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 ARM platform (${HOST_ARCH}), using native build: build"
  else
    echo "❌ No build directory found. Run ./build.sh first."
    exit 1
  fi
elif [[ "$HOST_ARCH" == "x86_64" ]]; then
  if [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 x86_64 platform, using: build"
  else
    echo "❌ No build directory found. Run ./build.sh first."
    exit 1
  fi
else
  if [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 Unknown platform '${HOST_ARCH}', using: build"
  else
    echo "❌ No build directory found."
    exit 1
  fi
fi

BINARY="${BUILD_DIR}/stand_up_mimic"

if [[ ! -x "$BINARY" ]]; then
  echo "❌ Binary not found: $BINARY"
  echo "   Run ./build.sh first."
  exit 1
fi

# ── 库路径设置 ──
LIB_PATHS=()

# 构建目录
if [[ -d "${BUILD_DIR}" ]]; then
  LIB_PATHS+=("${BUILD_DIR}")
fi

# ROS2 workspace (aimdk_msgs)
if [[ -d "${SCRIPT_DIR}/msgs/install/lib" ]]; then
  LIB_PATHS+=("${SCRIPT_DIR}/msgs/install/lib")
fi

# ROS2 系统库
if [[ -d "/opt/ros/humble/lib" ]]; then
  LIB_PATHS+=("/opt/ros/humble/lib")
fi

if [[ ${#LIB_PATHS[@]} -gt 0 ]]; then
  LIB_PATH_STR=$(IFS=:; echo "${LIB_PATHS[*]}")
  export LD_LIBRARY_PATH="${LIB_PATH_STR}:${LD_LIBRARY_PATH}"
  echo "📚 LD_LIBRARY_PATH updated with ${#LIB_PATHS[@]} paths"
fi

# ── ROS2 消息类型支持 ──
if [[ -f "${SCRIPT_DIR}/msgs/install/share/aimdk_msgs/local_setup.bash" ]]; then
  source "${SCRIPT_DIR}/msgs/install/share/aimdk_msgs/local_setup.bash"
  echo "📚 ROS2 aimdk_msgs sourced"
fi

# ── 解析参数 ──
ARGS=()
CONFIG_DIR="${SCRIPT_DIR}/config"
SEQUENCE="default"
CPU_AFFINITY="6-7"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --configs)
      CONFIG_DIR="$2"
      # 转为绝对路径
      if [[ "$CONFIG_DIR" != /* ]]; then
        CONFIG_DIR="${SCRIPT_DIR}/${CONFIG_DIR}"
      fi
      shift 2
      ;;
    --sequence)
      SEQUENCE="$2"
      shift 2
      ;;
    --cpu)
      CPU_AFFINITY="$2"
      shift 2
      ;;
    --help|-h)
      echo "Usage: $0 [--configs <dir>] [--sequence <name>] [--cpu <cores>]"
      echo ""
      echo "Options:"
      echo "  --configs <dir>     配置目录 (默认: config)"
      echo "  --sequence <name>   动作序列名 (默认: default)"
      echo "  --cpu <cores>       CPU 绑核 (默认: 6-7，大核范围 4-7，需与 mc_core_q1 分开)"
      echo ""
      echo "Examples:"
      echo "  $0                                    # 默认序列，绑定 Core 6-7"
      echo "  $0 --configs config --sequence mc_core_walk"
      echo "  $0 --sequence mc_core_blind_terrain --cpu 4-5"
      exit 0
      ;;
    *)
      ARGS+=("$1")
      shift
      ;;
  esac
done

# ── mc_core_q1 前置检查: 需要联动的序列必须确保 mc_core_q1 正在运行 ──
# pgrep 会匹配 Stopped/Zombie 进程，必须额外检查实际状态
case "$SEQUENCE" in
  mc_core_*)
    mc_core_running=false
    for pid in $(pgrep -x "mc_core_q1" 2>/dev/null); do
      state_line=$(head -3 "/proc/$pid/status" 2>/dev/null | grep "^State:" || echo "State: ? (unknown)")
      state_char=$(echo "$state_line" | awk '{print $2}')
      echo "  [check] PID $pid: $state_line"
      # 白名单: 只有 R/S/D/I 才算真正运行中
      # T=停止  t=tracing stop  Z=僵尸  X=死亡  W=换出 → 都不算
      case "$state_char" in
        R|S|D|I) mc_core_running=true; break ;;
      esac
    done
    if [[ "$mc_core_running" != "true" ]]; then
      echo "❌ Sequence '${SEQUENCE}' 需要 mc_core_q1 联动，但 mc_core_q1 未运行。"
      echo "   请先启动 mc_core_q1，例如："
      echo "     cd mc_core_q1 && ./run.sh --robot=Q --action wait"
      exit 1
    fi
    echo "✅ mc_core_q1 正在运行"
    ;;
esac

# ── 先关闭已有的 mc 进程 ──
yamo em stop-app mc 2>/dev/null || true

# 追加 --configs 和 --sequence 到参数
ARGS+=("--configs" "$CONFIG_DIR" "--sequence" "$SEQUENCE")

# ── CPU 核心数校验: 超出部分取模 ──
NUM_CORES=$(nproc)
IFS='-' read -ra CPU_PARTS <<< "${CPU_AFFINITY}"
if [[ ${#CPU_PARTS[@]} -eq 2 ]]; then
  CPU_START=${CPU_PARTS[0]}
  CPU_END=${CPU_PARTS[1]}
  NORM_START=$((CPU_START % NUM_CORES))
  NORM_END=$((CPU_END % NUM_CORES))
  if [[ $NORM_START -ne $CPU_START || $NORM_END -ne $CPU_END ]]; then
    echo "⚠️  CPU affinity ${CPU_AFFINITY} exceeds core count (${NUM_CORES}), wrapping to ${NORM_START}-${NORM_END}"
    CPU_AFFINITY="${NORM_START}-${NORM_END}"
  fi
elif [[ ${#CPU_PARTS[@]} -eq 1 && "${CPU_PARTS[0]}" =~ ^[0-9]+$ ]]; then
  SINGLE_CPU=${CPU_PARTS[0]}
  NORM_CPU=$((SINGLE_CPU % NUM_CORES))
  if [[ $NORM_CPU -ne $SINGLE_CPU ]]; then
    echo "⚠️  CPU affinity ${SINGLE_CPU} exceeds core count (${NUM_CORES}), wrapping to ${NORM_CPU}"
    CPU_AFFINITY="${NORM_CPU}"
  fi
fi

echo "🚀 Starting: taskset -c ${CPU_AFFINITY} $BINARY ${ARGS[@]}"
echo ""

# 绑定 CPU 核心运行 (默认大核 6-7，避免与 mc_core_q1 的 4-5 冲突)
taskset -c "${CPU_AFFINITY}" "$BINARY" "${ARGS[@]}"
