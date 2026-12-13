#pragma once
// ─────────────────────────────────────────────────────────────
// iq1_adapter.h — Q1 适配器抽象接口 (依赖反转)
// ─────────────────────────────────────────────────────────────
// use_cases 层通过此接口操作 Q1 适配器，不依赖 adapters 层的具体实现。
// adapters 层的 SlotAdapterRunner 实现此接口。
// ─────────────────────────────────────────────────────────────

#include "common/config_types.h"   // mc::SlotDef, mc::PublishFn (via entities/runner_base.h)

namespace mc {

/// Q1 适配器接口 — use_cases 需要的最小方法集
class IQ1Adapter {
public:
    virtual ~IQ1Adapter() = default;

    // ── 发布控制 (Slot::swap_runner 使用) ──
    virtual void pause_publish() = 0;
    virtual void resume_publish() = 0;
    virtual bool is_publish_paused() const = 0;

    // ── 配置方法 (RunnerFactory 使用) ──
    // 封装 Q1 runner 的 setter 链 + configure
    virtual void configure_q1_slot(const SlotDef& slot_def) = 0;
    virtual void set_publish_fn(PublishFn fn) = 0;
};

}  // namespace mc
