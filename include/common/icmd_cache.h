#pragma once
// ─────────────────────────────────────────────────────────────
// icmd_cache.h — CmdCache 端口接口 (从 T1 移植)
// use_cases 层通过此接口写入控制指令，adapters 层提供实现。
// 控制线程写，发布线程读，不跨进程。
// ─────────────────────────────────────────────────────────────

#include "entities/types.h"

namespace mc {

class ICmdCache {
public:
    virtual ~ICmdCache() = default;

    // 控制线程调用：写入一帧控制指令
    virtual void write(const CmdData& data) = 0;

    // 发布线程调用：尝试读取一帧（返回 false = 写入中需重试）
    virtual bool read(CmdData& dst) const = 0;
};

}  // namespace mc
