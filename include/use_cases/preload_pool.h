#pragma once
// ─────────────────────────────────────────────────────────────
// preload_pool.h — Runner 预加载池 (从 T1 移植)
// 纯存储，无工厂逻辑，无外部依赖。
//
// Q1 原来没有这个组件 — runner 由 ActionManager 在运行时按需创建。
// T1 在启动时预创建所有 runner (特别是 ONNX 模型加载耗时)，
// 避免运行时卡顿。
// ─────────────────────────────────────────────────────────────

#include <map>
#include <memory>
#include <string>

#include "entities/runner_base.h"

namespace mc {

class PreloadPool {
public:
    // 预加载 runner（启动时调用）
    void preload(const std::string& action_name, std::unique_ptr<RunnerBase> runner);

    // 获取预加载的 runner（移动语义，获取后从池中移除）
    std::unique_ptr<RunnerBase> acquire(const std::string& action_name);

    // 查询池中 runner 数量
    size_t size() const;

    // 检查池中是否有指定的 runner
    bool contains(const std::string& action_name) const;

private:
    std::map<std::string, std::unique_ptr<RunnerBase>> pool_;
};

}  // namespace mc
