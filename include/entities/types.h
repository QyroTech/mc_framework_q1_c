#pragma once
// ─────────────────────────────────────────────────────────────
// types.h — 领域类型定义 (从 T1 移植)
// 纯业务语义，不依赖任何 IPC / 并发原语。
// 放在 mc:: 命名空间下，与 Q1 的 JointStateCache / IMUStateCache 共存。
//
// 后续 Phase 5 (线程模型移植) 会逐步用 mc::JointState 替换 JointStateCache。
// ─────────────────────────────────────────────────────────────

#include <cstddef>
#include <cstdint>

namespace mc {

// ── 领域常量 ──

constexpr size_t MAX_JOINTS = 32;
constexpr size_t MAX_ACTION_NAME = 32;

// ── 传感器数据 ──

struct JointState {
    uint32_t count{0};
    float    position[MAX_JOINTS]{};
    float    velocity[MAX_JOINTS]{};
    float    effort[MAX_JOINTS]{};
    char     name[MAX_JOINTS][MAX_ACTION_NAME]{};
    uint64_t timestamp_ns{0};
};

struct ImuState {
    float orientation[4]{};        // w, x, y, z (quaternion)
    float angular_velocity[3]{};   // x, y, z (rad/s)
    float linear_acceleration[3]{};// x, y, z (m/s²)
    uint64_t timestamp_ns{0};
};


// ── 单帧控制指令 ──

struct CmdData {
    uint32_t count{0};
    char     name[MAX_JOINTS][MAX_ACTION_NAME]{};
    float    position[MAX_JOINTS]{};
    float    kp[MAX_JOINTS]{};
    float    kd[MAX_JOINTS]{};
    float    effort[MAX_JOINTS]{};
};

}  // namespace mc
