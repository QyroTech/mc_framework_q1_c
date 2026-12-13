#pragma once
#include "shared_types.h"
#include <vector>
#include <functional>

// ═══════════════════════════════════════════════════════
// PolicyAdapter: 基于 std::function 的轻量类型擦除
// 统一三种策略接口差异 (RlPolicy / BoxingPolicy / MimicPolicy+FaceUpPolicy)
// 在 build_adapter() 中绑定具体策略，StrategyRunnerBase::run() 通过此接口调用
// ═══════════════════════════════════════════════════════
struct PolicyAdapter {
    // ── 核心接口 ──
    // 推理一帧 (50Hz 调用)
    std::function<void(const JointStateCache&, const IMUStateCache&)> compute;

    // 获取策略输出的目标位置 (config 顺序)
    std::function<const std::vector<float>&()> target_pos;

    // 获取策略的 stiffness/damping 增益 (config 顺序)
    std::function<const std::vector<float>&()> get_kps;
    std::function<const std::vector<float>&()> get_kds;

    // 策略是否播放完成
    std::function<bool()> is_finished;

    // 简单重置 (不跑首帧推理)
    std::function<void(const std::vector<float>&)> reset;

    // 首帧推理 reset: 用当前状态预填充历史，跑一次推理
    // 返回 true 表示首帧推理成功
    std::function<bool(const std::vector<float>&, const JointStateCache&, const IMUStateCache&)> reset_with_warmup;

    // ── 可选接口 ──
    // 策略是否已就绪 (RlPolicy._policy_ready, 首帧推理未完成时返回 false)
    // 默认返回 true (BoxingPolicy/MimicPolicy 没有此概念)
    std::function<bool()> is_ready = []() { return true; };

    // 每个 cycle 开始前的 hook (如 RlRunner 的速度命令同步)
    // 默认为空
    std::function<void()> pre_cycle_hook = []() {};

    // after_exit() 时的清理 hook
    // 默认为空
    std::function<void()> on_after_exit = []() {};

    // 是否需要检查 gravity guard (BoxingPolicy 专用)
    // 默认返回 false
    std::function<bool()> needs_gravity_guard_check = []() { return false; };

    // gravity guard 是否已触发 (BoxingPolicy 专用)
    // 默认返回 false
    std::function<bool()> gravity_guard_triggered = []() { return false; };
};
