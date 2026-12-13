#!/bin/bash
set -e

cd "$(dirname "$0")"

# ── 先构建 aimdk_msgs ──
echo "=== Building aimdk_msgs ==="
cd msgs/aimdk_msgs
rm -rf build install log 2>/dev/null || sudo rm -rf build install log
mkdir -p build && cd build

TOOLCHAIN=/opt/aarch64_toolchain.cmake
if [ -f "$TOOLCHAIN" ]; then
    source /opt/aarch64-sysroot/opt/ros/humble/setup.bash
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_INSTALL_PREFIX=../../install
else
    source /opt/ros/humble/setup.bash
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=../../install
fi
make -j$(nproc)
make install

# 将 aimdk_msgs 安装路径加入 CMAKE_PREFIX_PATH 以便后续 find_package 能找到
export CMAKE_PREFIX_PATH=$CMAKE_PREFIX_PATH:$PWD/../../install

cd ../../..

# ── 构建主项目 ──
echo "=== Building mc_framework_q1_c ==="

# 根据编译模式选择构建目录，避免交叉编译和原生编译产物互相覆盖
if [ -f "$TOOLCHAIN" ]; then
    BUILD_DIR="build-aarch64"
    echo "🔧 Cross-compile mode → ${BUILD_DIR}/"
else
    BUILD_DIR="build"
    echo "🔧 Native compile mode → ${BUILD_DIR}/"
fi

rm -rf "$BUILD_DIR" log
mkdir -p "$BUILD_DIR" && cd "$BUILD_DIR"

if [ -f "$TOOLCHAIN" ]; then
    source /opt/aarch64-sysroot/opt/ros/humble/setup.bash
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DCMAKE_PREFIX_PATH="$CMAKE_PREFIX_PATH"
else
    source /opt/ros/humble/setup.bash
    cmake .. -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DCMAKE_PREFIX_PATH="$CMAKE_PREFIX_PATH"
fi

make -j$(nproc)
cd ..
ln -sf "$BUILD_DIR/compile_commands.json" .
echo ""
echo "=== Build done (${BUILD_DIR}/) ==="
echo "Deploy:"
echo "  ./deploy.sh          # 打包 + 自动压缩"
echo "  scp mc_framework_q1_c.tar.gz user@device:/home/run/"
