#pragma once
// ─────────────────────────────────────────────────────────────
// action_sequencer.h — 动作序列编排器 (从 T1 移植)
// 管理动作序列的推进逻辑，不碰 SHM / Runner。
//
// 与 Q1 SequencePlayer 的区别:
//   - T1: 纯逻辑类，无后台线程，由 Scheduler.tick() 驱动
//   - Q1: 独立后台线程，带 duration 计时
// ─────────────────────────────────────────────────────────────

#include <string>

#include "common/config_types.h"

namespace mc {

class ActionSequencer {
public:
    explicit ActionSequencer(const SequenceMap& sequences) : sequences_(sequences) {}

    // 启动序列，返回首个动作名。空字符串 = 序列不存在或无步骤。
    std::string start(const std::string& seq_name);
    void stop();

    // 推进到下一步，返回下一个动作名。空字符串 = 序列结束。
    std::string advance();

    bool is_active() const { return !current_sequence_.empty(); }
    std::string name() const { return current_sequence_; }

    // 返回当前步骤的 duration_sec (0 = 无时间约束)
    float current_duration_sec() const;

private:
    const SequenceMap& sequences_;
    std::string current_sequence_;
    size_t step_{0};
};

}  // namespace mc
