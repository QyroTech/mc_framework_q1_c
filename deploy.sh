#!/bin/bash
# 部署脚本 - 创建可直接部署到机器人的 mc_framework_q1_c 目录
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEPLOY_DIR="${SCRIPT_DIR}/mc_framework_q1_c"

echo "=== mc_framework_q1_c 部署打包 ==="
echo "源目录: ${SCRIPT_DIR}"
echo "目标目录: ${DEPLOY_DIR}"
echo ""

# 清理旧目录
if [[ -d "${DEPLOY_DIR}" ]]; then
    echo "清理旧部署目录..."
    rm -rf "${DEPLOY_DIR}"
fi

mkdir -p "${DEPLOY_DIR}"

# ── 1. 复制 mc_framework_q1_c 构建产物 ──
echo "[1/5] 复制 build-aarch64/ ..."
if [[ ! -d "${SCRIPT_DIR}/build-aarch64" ]]; then
    echo "❌ build-aarch64/ 不存在，请先运行 ./build.sh"
    exit 1
fi
cp -r "${SCRIPT_DIR}/build-aarch64" "${DEPLOY_DIR}/"
echo "   ✓ 已复制: stand_up_mimic + 依赖库"

# ── 2. 复制 run.sh ──
echo "[2/5] 复制 run.sh ..."
cp "${SCRIPT_DIR}/run.sh" "${DEPLOY_DIR}/"
echo "   ✓ 已复制"

# ── 3. 复制 mc_core_q1 全量目录 ──
echo "[3/5] 复制 mc_core_q1/ ..."
if [[ ! -d "${SCRIPT_DIR}/mc_core_q1" ]]; then
    echo "❌ mc_core_q1/ 不存在"
    exit 1
fi
cp -r "${SCRIPT_DIR}/mc_core_q1" "${DEPLOY_DIR}/"
echo "   ✓ 已复制: mc_core_q1 可执行文件 + 加密配置 + 库文件"

# ── 4. 复制 config 目录 ──
echo "[4/5] 复制 config/ ..."
if [[ ! -d "${SCRIPT_DIR}/config" ]]; then
    echo "⚠️  config/ 不存在，跳过"
else
    cp -r "${SCRIPT_DIR}/config" "${DEPLOY_DIR}/"
    echo "   ✓ 已复制: yaml 配置文件"
fi

# ── 5. 复制 assets (ONNX 模型 + 轨迹) ──
echo "[5/7] 复制 assets/ ..."
if [[ ! -d "${SCRIPT_DIR}/assets" ]]; then
    echo "⚠️  assets/ 不存在，跳过 (MimicRunner face_up 需要 ONNX 模型和轨迹文件)"
else
    cp -r "${SCRIPT_DIR}/assets" "${DEPLOY_DIR}/"
    echo "   ✓ 已复制: rl_models/ + trajectories/"
fi

# ── 6. 复制 scripts (平台配置脚本) ──
echo "[6/7] 复制 scripts/ ..."
if [[ ! -d "${SCRIPT_DIR}/scripts" ]]; then
    echo "⚠️  scripts/ 不存在，跳过"
else
    cp -r "${SCRIPT_DIR}/scripts" "${DEPLOY_DIR}/"
    echo "   ✓ 已复制: configure_secret_store.sh"
fi

# ── 7. 复制 msgs/install (ROS2 消息) ──
echo "[7/8] 复制 msgs/install/ ..."
if [[ ! -d "${SCRIPT_DIR}/msgs/install" ]]; then
    echo "⚠️  msgs/install/ 不存在，跳过 (运行 ./build.sh 后会自动生成)"
else
    mkdir -p "${DEPLOY_DIR}/msgs"
    cp -r "${SCRIPT_DIR}/msgs/install" "${DEPLOY_DIR}/msgs/"
    echo "   ✓ 已复制: aimdk_msgs ROS2 消息"
fi

# ── 8. 复制 tools (行走速度控制等脚本) ──
echo "[8/8] 复制 tools/ ..."
if [[ ! -d "${SCRIPT_DIR}/tools" ]]; then
    echo "⚠️  tools/ 不存在，跳过"
else
    cp -r "${SCRIPT_DIR}/tools" "${DEPLOY_DIR}/"
    echo "   ✓ 已复制: preconnect_velocity.py 等工具脚本"
fi

# ── 9. 压缩打包 ──
echo "[9/9] 压缩部署包..."
TAR_FILE="${SCRIPT_DIR}/mc_framework_q1_c.tar.gz"
tar -czvf "${TAR_FILE}" -C "${SCRIPT_DIR}" mc_framework_q1_c
echo "   ✓ 已压缩: ${TAR_FILE}"

# ── 输出摘要 ──
echo ""
echo "=== 部署包已创建 ==="
echo "📦 目录: ${DEPLOY_DIR}"
du -sh "${DEPLOY_DIR}"
echo "🗜️  压缩包: ${TAR_FILE}"
du -sh "${TAR_FILE}"
echo ""
echo "目录结构:"
ls -la "${DEPLOY_DIR}" | grep -v "^total" | awk '{print "   " $NF}'
echo ""
echo "部署到机器人:"
echo "  1. scp ${TAR_FILE} user@device:/home/run/"
echo "  2. 在机器人上: cd /home/run && tar -xzf mc_framework_q1_c.tar.gz"
echo "  3. cd mc_framework_q1_c && ./run.sh --configs config --sequence default"
