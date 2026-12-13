#pragma once
// ─────────────────────────────────────────────────────────────
// config_types.h — 配置结构体 (从 T1 移植 + Phase 6 扩展)
//
// 包含:
//   - 调度层: TransitionRules, SequenceStep, ActionSequence, SequenceMap
//   - Runner 层 (Phase 6): SlotDef, ActionSlotsMap, Q1RunnerConfig
// ─────────────────────────────────────────────────────────────

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "entities/runner_base.h"

namespace mc {

// ── 转换规则 (对应 action_ruler.yaml) ──

struct TransitionRules {
    std::vector<std::string> allow_all_switch_to;   // 任何动作都可切到这些目标
    std::vector<std::string> allow_switch_to_all;   // 这些源动作可切到任何目标
    std::vector<std::string> skip_actions;           // 序列推进时跳过这些动作
    std::map<std::string, std::vector<std::string>> action_rules;  // 每动作允许的转换列表
};

// ── 序列步骤 (对应 action_sequence.yaml) ──

struct SequenceStep {
    std::string action;
    float       duration_sec{0.0f};
};

struct ActionSequence {
    std::vector<SequenceStep> actions;
    std::string               end_action;  // 序列结束后过渡到此动作
};

// 序列名 → 序列定义
using SequenceMap = std::map<std::string, ActionSequence>;

// ══════════════════════════════════════════════════════════
// Phase 6: Runner 配置 + Slot 定义
// ══════════════════════════════════════════════════════════

// ── Slot 定义 (一个动作对应一个 Slot) ──

struct SlotDef {
    std::string runner_type;     // "damping" | "zero_torque" | "homing" | "mimic" | ...
    std::string cfg_path;        // YAML 配置路径 (相对或绝对)
    uint32_t    period_ms{2};    // 控制周期 (ms)
    uint32_t    task_index{0};   // Q1 特有: 任务线程索引

    // 以下为 Q1 ActionManager 的 setter 链字段
    std::string action_name;
    std::string motion_name;
    std::string model_path;       // ONNX 模型路径 (已解析为绝对)
    std::string trajectory_path;  // NPZ 轨迹路径 (已解析为绝对)
};

// 一个动作名 → 一组 slot (支持多肢体控制, Q1 目前只有一组)
using ActionSlotsMap = std::map<std::string, std::vector<SlotDef>>;

// ── Q1 Runner 配置 (桥接 T1 configure 接口 → Q1 setter 链) ──
// 存储 Q1 runner 需要的所有配置参数。
// RunnerFactory 读取 SlotDef 后填充此结构, 通过 Q1RunnerAdapter 传递给 Q1 runner。

struct Q1RunnerConfig : RunnerConfigBase {
    std::string yaml_path;        // configure(yaml_path, config_dir) 的第一个参数
    std::string config_dir;       // configure(yaml_path, config_dir) 的第二个参数
    std::string runner_name;      // set_name()
    std::string action_name;      // set_action_name()
    std::string motion_name;      // set_motion_name()
    std::string model_path;       // set_model_path()
    std::string trajectory_path;  // set_trajectory_path()
    uint32_t    period_ms{2};     // set_period_ms()
};

}  // namespace mc
