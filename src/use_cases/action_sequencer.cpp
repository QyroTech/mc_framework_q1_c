// ─────────────────────────────────────────────────────────────
// action_sequencer.cpp — 动作序列编排器 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "use_cases/action_sequencer.h"

#include <spdlog/spdlog.h>

namespace mc {

std::string ActionSequencer::start(const std::string& seq_name) {
    auto it = sequences_.find(seq_name);
    if (it == sequences_.end()) {
        spdlog::error("ActionSequencer: sequence '{}' not found", seq_name);
        return {};
    }

    const auto& seq = it->second;
    if (seq.actions.empty()) {
        spdlog::warn("ActionSequencer: sequence '{}' has no steps", seq_name);
        return {};
    }

    current_sequence_ = seq_name;
    step_ = 0;
    spdlog::info("ActionSequencer: started sequence '{}'", seq_name);

    return seq.actions[0].action;
}

void ActionSequencer::stop() {
    current_sequence_.clear();
    step_ = 0;
}

std::string ActionSequencer::advance() {
    if (current_sequence_.empty()) return {};

    const auto& seq = sequences_.at(current_sequence_);
    step_++;

    if (step_ >= seq.actions.size()) {
        // 序列完成，返回 end_action
        std::string end = seq.end_action;
        spdlog::info("ActionSequencer: sequence '{}' completed → end_action={}",
                     current_sequence_, end);
        current_sequence_.clear();
        step_ = 0;
        return end;
    }

    return seq.actions[step_].action;
}

float ActionSequencer::current_duration_sec() const {
    if (current_sequence_.empty()) return 0.0f;
    auto it = sequences_.find(current_sequence_);
    if (it == sequences_.end()) return 0.0f;
    if (step_ >= it->second.actions.size()) return 0.0f;
    return it->second.actions[step_].duration_sec;
}

}  // namespace mc
