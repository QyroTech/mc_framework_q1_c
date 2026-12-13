// ─────────────────────────────────────────────────────────────
// action_scheduler.cpp — 动作调度器实现 (Phase 7)
// ─────────────────────────────────────────────────────────────

#include "use_cases/action_scheduler.h"
#include "common/hal_interface.h"

#include <chrono>
#include <thread>

#include <spdlog/spdlog.h>

namespace mc {

ActionScheduler::ActionScheduler(
    const TransitionRules& rules,
    const SequenceMap& sequences,
    const ActionSlotsMap& slots,
    ICmdCache* cmd_cache,
    HalInterface* hal,
    const std::string& config_dir)
    : validator_(rules)
    , sequencer_(sequences)
    , factory_(hal, cmd_cache, config_dir)
    , slot_(std::make_unique<Slot>(0, "main"))
    , hal_(hal)
    , cmd_cache_(cmd_cache)
    , slots_(slots)
{}

// ── 预加载 ──

void ActionScheduler::preload_runners() {
    factory_.preload_all(preload_pool_, slots_);
}

// ── 每帧 tick (control 线程调用) ──

bool ActionScheduler::tick() {
    // 1. 处理 pending action request
    std::string target;
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        if (has_pending_) {
            target = pending_action_;
            has_pending_ = false;
            pending_action_.clear();
        }
    }

    if (!target.empty()) {
        if (current_action_ == target) {
            spdlog::debug("Scheduler: already at '{}', ignoring", target);
            return false;
        }

        if (!validator_.is_transition_allowed(current_action_, target)) {
            spdlog::warn("Scheduler: transition '{}' → '{}' not allowed",
                         current_action_, target);
            return false;
        }

        return do_transition(target);
    }

    // 2. 序列自动推进 (duration_sec 作为最小停留时间)
    if (sequencer_.is_active() && slot_->is_current_done()) {
        float duration_sec = sequencer_.current_duration_sec();
        auto elapsed = std::chrono::steady_clock::now() - step_start_time_;
        float elapsed_sec = std::chrono::duration<float>(elapsed).count();

        if (elapsed_sec >= duration_sec) {
            std::string next = sequencer_.advance();
            if (!next.empty()) {
                spdlog::info("Scheduler: sequence advance → '{}' (held {:.1f}s/{:.1f}s)",
                             next, elapsed_sec, duration_sec);
                return do_transition(next);
            } else {
                spdlog::info("Scheduler: sequence finished");
            }
        }
    }

    return false;
}

// ── 请求切换动作 (任意线程安全调用) ──

void ActionScheduler::request_action(const std::string& target) {
    std::lock_guard<std::mutex> lock(request_mutex_);
    pending_action_ = target;
    has_pending_ = true;
    spdlog::info("Scheduler: action requested → '{}'", target);
}

// ── 序列控制 ──

std::string ActionScheduler::start_sequence(const std::string& seq_name) {
    std::string first_action = sequencer_.start(seq_name);
    if (!first_action.empty()) {
        spdlog::info("Scheduler: sequence '{}' started, first action: '{}'",
                     seq_name, first_action);
        request_action(first_action);
    } else {
        spdlog::warn("Scheduler: sequence '{}' not found or empty", seq_name);
    }
    return first_action;
}

void ActionScheduler::stop_sequence() {
    sequencer_.stop();
    spdlog::info("Scheduler: sequence stopped");
}

// ── 状态查询 ──

std::string ActionScheduler::current_action() const {
    return current_action_;
}

// ── 内部: 执行 transition ──

bool ActionScheduler::do_transition(const std::string& target_action) {
    transitioning_.store(true, std::memory_order_relaxed);
    spdlog::info("Scheduler: transitioning '{}' → '{}'", current_action_, target_action);

    auto runner = preload_pool_.acquire(target_action);
    if (!runner) {
        spdlog::info("Scheduler: runner not preloaded for '{}', creating dynamically",
                     target_action);

        auto it = slots_.find(target_action);
        if (it == slots_.end() || it->second.empty()) {
            spdlog::error("Scheduler: no slot config for action '{}'", target_action);
            transitioning_.store(false, std::memory_order_relaxed);
            return false;
        }

        runner = factory_.create_runner(it->second[0], target_action);
    }

    if (!runner) {
        spdlog::error("Scheduler: failed to acquire runner for '{}'", target_action);
        transitioning_.store(false, std::memory_order_relaxed);
        return false;
    }

    {
        constexpr int kMaxWaitMs = 10000;
        constexpr int kPollIntervalMs = 10;
        int waited = 0;
        JointState js{};
        while (waited < kMaxWaitMs) {
            js = hal_->joint_state_buffer().read();
            if (js.count > 0) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(kPollIntervalMs));
            waited += kPollIntervalMs;
        }
        if (js.count == 0) {
            spdlog::error("Scheduler: no JointState after {}ms, abort → '{}'",
                          kMaxWaitMs, target_action);
            transitioning_.store(false, std::memory_order_relaxed);
            return false;
        }
        auto imu = hal_->imu_state_buffer().read();
        runner->pre_run_once(js, imu);
    }

    bool is_bridge = (target_action.find("MC_CORE") == 0);

    if (is_bridge && publish_enabled_) {
        publish_enabled_->store(false, std::memory_order_relaxed);
        spdlog::info("Scheduler: HAL publishing DISABLED for mc_core_q1 handoff");
    } else if (!is_bridge && publish_enabled_) {
        publish_enabled_->store(true, std::memory_order_relaxed);
        spdlog::info("Scheduler: HAL publishing RE-ENABLED");
    }

    uint32_t period_ms = 2;
    auto it = slots_.find(target_action);
    if (it != slots_.end() && !it->second.empty()) {
        period_ms = it->second[0].period_ms;
    }

    bool ok = slot_->swap_runner(std::move(runner), period_ms);
    if (ok) {
        current_action_ = target_action;
        step_start_time_ = std::chrono::steady_clock::now();  // 重置序列计时
        spdlog::info("Scheduler: transition complete → '{}' (period={}ms)",
                     target_action, period_ms);
    } else {
        spdlog::error("Scheduler: failed to swap runner for '{}'", target_action);
        if (is_bridge && publish_enabled_) {
            publish_enabled_->store(true, std::memory_order_relaxed);
            spdlog::warn("Scheduler: swap failed, re-enabling HAL publishing");
        }
    }

    transitioning_.store(false, std::memory_order_relaxed);
    return ok;
}

}  // namespace mc
