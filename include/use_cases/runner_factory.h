#pragma once
// ─────────────────────────────────────────────────────────────
// runner_factory.h — Runner 工厂 (Phase 6: 适配 Q1 Runner)
// ─────────────────────────────────────────────────────────────
// 负责 Runner 的完整创建流程:
//   register → create → configure → init → set_hal → post_init
//
// Q1 适配策略:
//   - Q1 Runner 通过 register_runner() 注册创建函数
//   - register_q1_runner<T>() 便捷模板在 adapters/q1_registration.h
//     (它需要 SlotAdapterRunner 完整类型，因此属于 adapters 层)
//   - create_runner() 统一入口: 查注册表 → 实例化 → 配置 → 初始化
//   - preload_all() 批量预加载所有 action 的 runner 到 PreloadPool
// ─────────────────────────────────────────────────────────────

#include <functional>
#include <memory>
#include <string>

#include "common/config_types.h"
#include "entities/runner_base.h"
#include "use_cases/preload_pool.h"

namespace mc {

// Forward declarations
class ICmdCache;
class HalInterface;

// ── Runner 注册表 (free-function API) ──

// type 字符串 → 创建函数 (只负责 new + wrap, 不负责 configure/init)
using RunnerCreator = std::function<std::unique_ptr<RunnerBase>()>;

// 注册 runner 类型 (在 main.cpp 中调用)
void register_runner(const std::string& type, RunnerCreator creator);

// 创建 runner 实例 (仅 new + wrap, 不初始化)
std::unique_ptr<RunnerBase> create_runner_instance(const std::string& type);

// ── RunnerFactory 类 ──

class RunnerFactory {
public:
    // hal: HAL 接口指针 (可为 null)
    // cmd_cache: 命令缓存指针 (preload 阶段可为 null, 使用 noop publish_fn)
    // config_dir: 配置目录路径
    RunnerFactory(HalInterface* hal, ICmdCache* cmd_cache,
                  const std::string& config_dir = "");

    // 完整创建流程: new → configure → init → set_hal → post_init
    // slot_def 包含 runner_type, cfg_path, action_name 等配置
    std::unique_ptr<RunnerBase> create_runner(
        const SlotDef& slot_def,
        const std::string& action_name);

    // 批量预加载: 遍历 ActionSlotsMap, 为每个 action 创建 runner 并放入 pool
    void preload_all(PreloadPool& pool, const ActionSlotsMap& slots);

private:
    // 通过 IQ1Adapter 接口配置 runner (依赖反转，不依赖 adapters 层)
    void configure_q1_runner(RunnerBase* runner, const SlotDef& slot_def);

    // 构建 PublishFn 回调 (写入 ICmdCache, 或 noop)
    PublishFn make_publish_fn();

    HalInterface* hal_;
    ICmdCache* cmd_cache_;
    std::string config_dir_;
};

}  // namespace mc
