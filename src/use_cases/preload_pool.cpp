// ─────────────────────────────────────────────────────────────
// preload_pool.cpp — Runner 预加载池 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "use_cases/preload_pool.h"

#include <spdlog/spdlog.h>

namespace mc {

void PreloadPool::preload(const std::string& action_name, std::unique_ptr<RunnerBase> runner) {
    pool_[action_name] = std::move(runner);
    spdlog::info("PreloadPool: preloaded runner for action={}", action_name);
}

std::unique_ptr<RunnerBase> PreloadPool::acquire(const std::string& action_name) {
    auto it = pool_.find(action_name);
    if (it == pool_.end()) {
        return nullptr;
    }
    auto runner = std::move(it->second);
    pool_.erase(it);
    spdlog::info("PreloadPool: acquired runner for action={}", action_name);
    return runner;
}

size_t PreloadPool::size() const {
    return pool_.size();
}

bool PreloadPool::contains(const std::string& action_name) const {
    return pool_.find(action_name) != pool_.end();
}

}  // namespace mc
