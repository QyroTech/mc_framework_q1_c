// ─────────────────────────────────────────────────────────────
// slot.cpp — 动作槽实现 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "use_cases/slot.h"
#include "use_cases/iq1_adapter.h"
#include <spdlog/spdlog.h>

namespace mc {

Slot::Slot(uint32_t slot_id, const std::string& name)
    : slot_id_(slot_id), name_(name) {}

void Slot::tick(const JointState& js, const ImuState& imu) {
    std::lock_guard<std::mutex> lock(runner_mutex_);

    if (!current_runner_) {
        done_flag_.store(true, std::memory_order_relaxed);
        return;
    }

    current_runner_->run(js, imu);

    // 检查是否完成
    if (current_runner_->exit_check()) {
        done_flag_.store(true, std::memory_order_relaxed);
    }
}

bool Slot::is_current_done() const {
    return done_flag_.load(std::memory_order_relaxed);
}

bool Slot::swap_runner(
    std::unique_ptr<RunnerBase> new_runner,
    uint32_t new_period_ms
) {
    std::lock_guard<std::mutex> lock(runner_mutex_);

    // 停止当前 runner
    if (current_runner_) {
        spdlog::info("Slot[{}] stopping runner: {}", slot_id_, current_runner_->name());

        // 恢复发布（如果之前被 McCoreBridgeRunner 暂停）
        auto* adapter = dynamic_cast<IQ1Adapter*>(current_runner_.get());
        if (adapter && adapter->is_publish_paused()) {
            adapter->resume_publish();
            spdlog::info("Slot[{}] C++ publishing resumed", slot_id_);
        }

        current_runner_->after_exit();
        current_runner_.reset();
    }

    // 启动新 runner（调用方已完成 configure + init + pre_run_once）
    if (new_runner) {
        new_runner->clear_interrupt();

        spdlog::info("Slot[{}] starting runner: {} (period={} ms)",
                     slot_id_, new_runner->name(), new_period_ms);

        current_runner_ = std::move(new_runner);
        period_ms_.store(new_period_ms, std::memory_order_relaxed);
        done_flag_.store(false, std::memory_order_relaxed);

        return true;
    }

    done_flag_.store(true, std::memory_order_relaxed);
    return true;
}

void Slot::request_interrupt() {
    std::lock_guard<std::mutex> lock(runner_mutex_);
    if (current_runner_) {
        current_runner_->request_interrupt();
    }
}

std::string Slot::current_action_name() const {
    std::lock_guard<std::mutex> lock(runner_mutex_);
    if (current_runner_) {
        return current_runner_->name();
    }
    return "";
}

bool Slot::is_idle() const {
    std::lock_guard<std::mutex> lock(runner_mutex_);
    return current_runner_ == nullptr;
}

RunnerBase* Slot::current_runner() const {
    std::lock_guard<std::mutex> lock(runner_mutex_);
    return current_runner_.get();
}

}  // namespace mc
