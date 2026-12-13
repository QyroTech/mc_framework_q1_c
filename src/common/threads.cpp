// ─────────────────────────────────────────────────────────────
// threads.cpp — 三个主线程实现 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "common/threads.h"

#include <chrono>
#include <thread>

#include <spdlog/spdlog.h>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace mc {

namespace {

// ── 辅助：设置线程调度策略和优先级 ──

#ifdef __linux__
void set_realtime_priority(int policy, int priority) {
    struct sched_param param{};
    param.sched_priority = priority;

    int ret = pthread_setschedparam(pthread_self(), policy, &param);
    if (ret != 0) {
        spdlog::warn("Failed to set realtime priority: policy={} prio={} errno={}",
                     policy, priority, ret);
    }
}
#else
void set_realtime_priority(int policy, int priority) {
    (void)policy;
    (void)priority;
    spdlog::warn("Realtime scheduling not supported on this platform");
}
#endif

}  // anonymous namespace

// ── 发布线程（500Hz SCHED_FIFO 99）──

void publish_thread_func(ThreadContext* ctx) {
    set_realtime_priority(SCHED_FIFO, 99);

    spdlog::info("Publish thread started (500Hz SCHED_FIFO 99)");

    auto period = std::chrono::microseconds(2000);  // 500Hz = 2ms
    auto next_wakeup = std::chrono::steady_clock::now();

    while (!ctx->stop_flag->load(std::memory_order_relaxed)) {
        next_wakeup += period;
        ctx->publish_tick();
        std::this_thread::sleep_until(next_wakeup);
    }

    spdlog::info("Publish thread exiting");
}

// ── 控制线程（动态周期 SCHED_FIFO 80）──

void control_thread_func(ThreadContext* ctx) {
    set_realtime_priority(SCHED_FIFO, 80);

    spdlog::info("Control thread started (SCHED_FIFO 80)");

    auto next_wakeup = std::chrono::steady_clock::now();
    uint32_t period_ms = ctx->get_period_ms();
    auto period = std::chrono::milliseconds(period_ms);

    while (!ctx->stop_flag->load(std::memory_order_relaxed)) {
        next_wakeup += period;
        ctx->control_tick();

        // 动态调整周期（如果 slot 周期变化）
        uint32_t new_period = ctx->get_period_ms();
        if (new_period != period_ms) {
            period_ms = new_period;
            period = std::chrono::milliseconds(period_ms);
            next_wakeup = std::chrono::steady_clock::now();  // 重置
        }

        std::this_thread::sleep_until(next_wakeup);
    }

    spdlog::info("Control thread exiting");
}

// ── 通信线程（SCHED_OTHER rclcpp spin）──

void comm_thread_func(ThreadContext* ctx) {
    spdlog::info("Communication thread started (SCHED_OTHER)");

    while (!ctx->stop_flag->load(std::memory_order_relaxed)) {
        ctx->comm_tick(0.001);  // 1ms timeout
    }

    spdlog::info("Communication thread exiting");
}

}  // namespace mc
