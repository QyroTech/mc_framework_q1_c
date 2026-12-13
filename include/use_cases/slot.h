#pragma once
// ─────────────────────────────────────────────────────────────
// slot.h — 动作槽 (从 T1 移植)
// 持有当前 runner，由 control 线程调用 tick()。
// swap_runner() 由 scheduler 线程调用（互斥锁保护）。
//
// 与 Q1 TransitionTask 的区别:
//   - 纯 runner 容器，不含线程逻辑 (线程在 control_thread 中)
//   - mutex 保护 runner 指针交换
//   - 使用 mc::JointState / mc::ImuState
// ─────────────────────────────────────────────────────────────

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "entities/runner_base.h"

namespace mc {

class Slot {
public:
    Slot(uint32_t slot_id, const std::string& name);
    ~Slot() = default;

    // control 线程调用（动态周期）
    void tick(const JointState& js, const ImuState& imu);

    // scheduler 线程调用（互斥锁保护）
    bool swap_runner(std::unique_ptr<RunnerBase> runner, uint32_t period_ms);

    // 查询
    bool is_current_done() const;
    std::string current_action_name() const;
    uint32_t period_ms() const { return period_ms_.load(std::memory_order_relaxed); }
    bool is_idle() const;

    // 获取当前 runner 指针（用于关闭时 graceful shutdown）
    RunnerBase* current_runner() const;

    // 中断当前 runner
    void request_interrupt();

private:
    uint32_t    slot_id_;
    std::string name_;

    // runner 和周期（mutex 保护）
    mutable std::mutex              runner_mutex_;
    std::unique_ptr<RunnerBase>     current_runner_;
    std::atomic<uint32_t>           period_ms_{1};

    // 完成标志
    std::atomic<bool> done_flag_{false};
};

}  // namespace mc
