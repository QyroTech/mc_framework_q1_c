#pragma once
// ─────────────────────────────────────────────────────────────
// cached_cmd.h — CmdCache 实现 (从 T1 移植)
// Snapshot<CmdData> 实现 ICmdCache 端口接口。
// 控制线程写，发布线程读。
// ─────────────────────────────────────────────────────────────

#include "entities/types.h"
#include "common/protocol.h"
#include "common/icmd_cache.h"

namespace mc {

// Adapter 层：Snapshot<CmdData> 包装为 ICmdCache 实现
class CmdCache : public ICmdCache {
    Snapshot<CmdData> snap_;
public:
    void write(const CmdData& data) override { snap_.write(data); }
    bool read(CmdData& dst) const override { return snap_.read(dst); }

    // Adapter 层专用（publish_thread 自旋读取）
    CmdData read_spin() const { return snap_.read_spin(); }
};

// 向后兼容别名
using CachedCmd = CmdCache;

}  // namespace mc
