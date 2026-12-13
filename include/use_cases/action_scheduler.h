#pragma once
// ─────────────────────────────────────────────────────────────
// action_scheduler.h — 动作调度器 (Phase 7: T1 风格入口)
// ─────────────────────────────────────────────────────────────
// 组合 TransitionValidator + ActionSequencer + RunnerFactory +
// PreloadPool + Slot，提供统一的调度入口。
//
// 与 Q1 ActionManager 的区别:
//   - 不拥有线程 (线程由 main.cpp 管理)
//   - tick() 由 control 线程调用
//   - request_action() 可由任意线程安全调用
// ─────────────────────────────────────────────────────────────

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "common/config_types.h"
#include "common/icmd_cache.h"
#include "entities/runner_base.h"
#include "use_cases/action_sequencer.h"
#include "use_cases/preload_pool.h"
#include "use_cases/runner_factory.h"
#include "use_cases/slot.h"
#include "use_cases/transition_validator.h"

namespace mc {

// Forward declaration
class HalInterface;

class ActionScheduler {
public:
    ActionScheduler(const TransitionRules& rules,
                    const SequenceMap& sequences,
                    const ActionSlotsMap& slots,
                    ICmdCache* cmd_cache,
                    HalInterface* hal,
                    const std::string& config_dir = "");

    void set_publish_enabled(std::atomic<bool>* flag) { publish_enabled_ = flag; }
    // ── 启动时调用: 预加载所有 runner ──
    void preload_runners();

    // ── 控制线程每帧调用 ──
    // 1. 处理 pending action request
    // 2. 检查序列自动推进
    // 返回 true = 发生了 transition
    bool tick();

    // ── 任意线程调用: 请求切换到目标动作 ──
    void request_action(const std::string& target);

    // ── 序列控制 ──
    std::string start_sequence(const std::string& seq_name);
    void stop_sequence();

    // ── 状态查询 ──
    std::string current_action() const;
    Slot* slot() { return slot_.get(); }
    const Slot* slot() const { return slot_.get(); }
    bool is_transitioning() const { return transitioning_.load(std::memory_order_relaxed); }

private:
    bool do_transition(const std::string& target_action);

    // 组件
    TransitionValidator validator_;
    ActionSequencer sequencer_;
    RunnerFactory factory_;
    PreloadPool preload_pool_;
    std::unique_ptr<Slot> slot_;
    HalInterface* hal_;
    ICmdCache* cmd_cache_;
    std::atomic<bool>* publish_enabled_{nullptr};
    // 配置
    const ActionSlotsMap& slots_;

    // 状态
    std::string current_action_;
    std::atomic<bool> transitioning_{false};
    std::chrono::steady_clock::time_point step_start_time_;

    // 线程安全的 pending request
    std::mutex request_mutex_;
    std::string pending_action_;
    bool has_pending_{false};
};

}  // namespace mc
