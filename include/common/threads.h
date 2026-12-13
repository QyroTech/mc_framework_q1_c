#pragma once
// ─────────────────────────────────────────────────────────────
// threads.h — 三个主线程 (从 T1 移植)
// ─────────────────────────────────────────────────────────────
// 1. publish_thread: 500Hz SCHED_FIFO 99, 读 CachedCmd → HalInterface
// 2. control_thread: 动态周期 SCHED_FIFO 80, 读传感器 → Slot::tick → 检查调度器
// 3. comm_thread: SCHED_OTHER, rclcpp spin, 写传感器到 shm
//
// 线程函数只关心循环和定时，具体工作通过回调委托。
// 与 Q1 当前线程模型的对比:
//   - Q1: ROS2 timer + PublisherThread + TransitionTask (3 个独立机制)
//   - T1: 3 个纯函数线程，通过 ThreadContext 回调解耦
//
// 后续 Phase 6/7 会逐步将 ActionNode 的逻辑迁移到这些线程中。
// ─────────────────────────────────────────────────────────────

#include <atomic>
#include <cstdint>
#include <functional>

namespace mc {

// ── 线程上下文（纯回调，不依赖任何具体类）──

struct ThreadContext {
    std::function<void()>    publish_tick;    // 发布一帧（读缓存 + 发指令 + 心跳）
    std::function<void()>    control_tick;    // 控制一帧（读传感器 + slot tick + scheduler tick）
    std::function<uint32_t()> get_period_ms;  // 查询当前 slot 周期（用于动态调速）
    std::function<void(double)> comm_tick;    // 通信 spin（timeout_sec）
    std::atomic<bool>*       stop_flag;
};

// ── 发布线程（500Hz SCHED_FIFO 99）──

void publish_thread_func(ThreadContext* ctx);

// ── 控制线程（动态周期 SCHED_FIFO 80）──

void control_thread_func(ThreadContext* ctx);

// ── 通信线程（SCHED_OTHER rclcpp spin）──

void comm_thread_func(ThreadContext* ctx);

}  // namespace mc
