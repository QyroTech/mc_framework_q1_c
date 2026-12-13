#pragma once
// ─────────────────────────────────────────────────────────────
// q1_registration.h — Q1 Runner 便捷注册 (adapters 层)
// ─────────────────────────────────────────────────────────────
// register_q1_runner<T>() 需要知道 SlotAdapterRunner 的完整类型，
// 因此放在 adapters 层而非 use_cases 层。
// main.cpp 在注册 runner 类型时 include 此文件。
// ─────────────────────────────────────────────────────────────

#include "use_cases/runner_factory.h"
#include "adapters/slot_adapter.h"

#include <memory>
#include <string>

namespace mc {

// ── Q1 Runner 便捷注册 ──
// 将 Q1 的 RunnerBase 子类自动包装为 SlotAdapterRunner
// 用法: register_q1_runner<DampingRunner>("DampingRunner");
template <typename T>
void register_q1_runner(const std::string& type) {
    register_runner(type, []() -> std::unique_ptr<RunnerBase> {
        auto q1 = std::make_shared<T>();
        return std::make_unique<SlotAdapterRunner>(std::move(q1));
    });
}

}  // namespace mc
