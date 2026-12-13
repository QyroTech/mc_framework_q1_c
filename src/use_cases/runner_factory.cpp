// ─────────────────────────────────────────────────────────────
// runner_factory.cpp — Runner 工厂实现 (Phase 6: 适配 Q1 Runner)
// ─────────────────────────────────────────────────────────────

#include "use_cases/runner_factory.h"

#include <cstring>
#include <map>
#include <stdexcept>

#include <spdlog/spdlog.h>

#include "use_cases/iq1_adapter.h"
#include "common/icmd_cache.h"
#include "common/action_config_parser.h"

namespace mc {

// ── Runner 工厂注册表 ──
// type 字符串 → 创建函数 (只负责 new + wrap)

static std::map<std::string, RunnerCreator>& runner_registry() {
    static std::map<std::string, RunnerCreator> registry;
    return registry;
}

void register_runner(const std::string& type, RunnerCreator creator) {
    runner_registry()[type] = std::move(creator);
}

std::unique_ptr<RunnerBase> create_runner_instance(const std::string& type) {
    auto& registry = runner_registry();
    auto it = registry.find(type);
    if (it == registry.end()) {
        spdlog::error("Runner type not registered: {}", type);
        return nullptr;
    }
    return it->second();
}

// ── No-op PublishFn (preload 阶段使用, 不实际发布) ──

static PublishFn make_noop_publish_fn() {
    return [](const float*, const float*, const float*,
              const float*, uint32_t) {
        // preload 阶段 runner 可能调用 publish_fn, 忽略即可
    };
}

// ── RunnerFactory 类实现 ──

RunnerFactory::RunnerFactory(HalInterface* hal, ICmdCache* cmd_cache,
                             const std::string& config_dir)
    : hal_(hal)
    , cmd_cache_(cmd_cache)
    , config_dir_(config_dir)
{}

PublishFn RunnerFactory::make_publish_fn() {
    if (!cmd_cache_) {
        return make_noop_publish_fn();
    }
    ICmdCache* cache = cmd_cache_;
    return [cache](const float* pos, const float* kp, const float* kd,
                   const float* effort, uint32_t count) {
        CmdData d{};
        d.count = count;
        std::memcpy(d.position, pos, count * sizeof(float));
        std::memcpy(d.kp,       kp,     count * sizeof(float));
        std::memcpy(d.kd,       kd,     count * sizeof(float));
        std::memcpy(d.effort,   effort, count * sizeof(float));
        cache->write(d);
    };
}

void RunnerFactory::configure_q1_runner(RunnerBase* runner, const SlotDef& slot_def) {
    // 通过 IQ1Adapter 接口操作，不依赖 adapters 层的具体类型
    auto* adapter = dynamic_cast<IQ1Adapter*>(runner);
    if (!adapter) {
        spdlog::error("RunnerFactory: runner does not implement IQ1Adapter");
        return;
    }

    // 1. 设置 publish_fn (adapter 内部 cmd_buf → publish_fn 桥接)
    adapter->set_publish_fn(make_publish_fn());

    // 2+3. 配置 Q1 runner (setter 链 + configure)
    adapter->configure_q1_slot(slot_def);
}

std::unique_ptr<RunnerBase> RunnerFactory::create_runner(
    const SlotDef& slot_def,
    const std::string& action_name
) {
    // 1. 从注册表创建 (new + wrap 为 SlotAdapterRunner)
    auto runner = create_runner_instance(slot_def.runner_type);
    if (!runner) {
        spdlog::error("RunnerFactory: failed to create runner type={}", slot_def.runner_type);
        return nullptr;
    }

    // 2. 设置名称
    runner->set_name(action_name);

    // 3. 配置 Q1 runner (configure + setter 链)
    configure_q1_runner(runner.get(), slot_def);

    // 4. 初始化 (Q1 runner 的 init, 可能加载 ONNX 模型)
    runner->init();

    // 5. 注入 HAL
    if (hal_) {
        runner->set_hal(hal_);
    }

    // 6. Post-init (子类可覆写, 执行依赖 HAL 的初始化)
    runner->post_init();

    spdlog::info("RunnerFactory: created runner '{}' (type={})",
                 action_name, slot_def.runner_type);
    return runner;
}

// ── 批量预加载 ──

void RunnerFactory::preload_all(PreloadPool& pool, const ActionSlotsMap& slots) {
    spdlog::info("RunnerFactory: preloading {} actions...", slots.size());

    for (const auto& [action_name, slot_defs] : slots) {
        if (slot_defs.empty()) continue;

        // 每个 action 取第一个 slot_def (Q1 目前单 slot)
        const auto& slot_def = slot_defs[0];

        try {
            auto runner = create_runner(slot_def, action_name);
            if (runner) {
                pool.preload(action_name, std::move(runner));
            }
        } catch (const std::exception& e) {
            spdlog::error("RunnerFactory: failed to preload runner for action={}: {}",
                          action_name, e.what());
        }
    }

    spdlog::info("RunnerFactory: preloaded {} runners", pool.size());
}

}  // namespace mc
