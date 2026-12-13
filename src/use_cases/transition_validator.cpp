// ─────────────────────────────────────────────────────────────
// transition_validator.cpp — 纯转换规则校验 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "use_cases/transition_validator.h"

namespace mc {

bool TransitionValidator::is_transition_allowed(const std::string& current, const std::string& target) const {
    // 初始状态（current 为空）允许任何转换
    if (current.empty()) return true;

    // allow_all_switch_to: 任何动作都可以切到这些目标
    for (const auto& allowed : rules_.allow_all_switch_to) {
        if (allowed == target) return true;
    }

    // allow_switch_to_all: 这些源动作可以切到任何目标
    for (const auto& allowed : rules_.allow_switch_to_all) {
        if (allowed == current) return true;
    }

    // action_rules: 具体规则
    auto it = rules_.action_rules.find(current);
    if (it != rules_.action_rules.end()) {
        for (const auto& allowed : it->second) {
            if (allowed == target) return true;
        }
    }

    return false;
}

}  // namespace mc
