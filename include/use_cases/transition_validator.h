#pragma once
// ─────────────────────────────────────────────────────────────
// transition_validator.h — 纯转换规则校验 (从 T1 移植)
// 只关心 "A 能不能切到 B"，不碰 SHM / Runner / 线程。
//
// 与 Q1 ActionRuler 的区别:
//   - T1: 基于规则白名单 (allow_all_switch_to / action_rules)
//   - Q1: 基于 BFS 最短路径搜索 (有向图遍历)
// ─────────────────────────────────────────────────────────────

#include <string>

#include "common/config_types.h"

namespace mc {

class TransitionValidator {
public:
    explicit TransitionValidator(const TransitionRules& rules) : rules_(rules) {}

    bool is_transition_allowed(const std::string& current, const std::string& target) const;

private:
    const TransitionRules& rules_;
};

}  // namespace mc
