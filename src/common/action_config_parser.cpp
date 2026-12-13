// ─────────────────────────────────────────────────────────────
// action_config_parser.cpp — action_setting.yaml → ActionSlotsMap
// (Phase 6 Step 6.3)
// ─────────────────────────────────────────────────────────────

#include "common/action_config_parser.h"
#include "config_parser.h"  // load_yaml_tree, yaml_str, yaml_int, get_node 等

#include <spdlog/spdlog.h>

namespace mc {

ActionSlotsMap parse_action_slots(const std::string& config_dir) {
    ActionSlotsMap slots;

    std::string yaml_path = config_dir + "/action_setting.yaml";
    ryml::Tree tree;
    try {
        tree = load_yaml_tree(yaml_path);
    } catch (const std::exception& e) {
        spdlog::error("[parse_action_slots] cannot open {}: {}", yaml_path, e.what());
        return slots;
    }

    auto root = tree.rootref();
    auto actions_node = get_node(root, "actions");
    if (!actions_node.readable() || !actions_node.is_map()) {
        spdlog::warn("[parse_action_slots] no 'actions' section in {}", yaml_path);
        return slots;
    }

    for (auto action_node : actions_node.children()) {
        if (!action_node.has_key()) continue;
        std::string action_name(action_node.key().data(), action_node.key().size());

        auto runners_node = get_node(action_node, "runners");
        if (!runners_node.readable() || !runners_node.is_seq()) continue;

        for (auto runner_node : runners_node.children()) {
            if (!runner_node.is_map()) continue;

            SlotDef def;
            def.runner_type     = yaml_str(get_node(runner_node, "type"));
            def.action_name     = action_name;
            def.motion_name     = yaml_str(get_node(runner_node, "motion_name"));
            def.period_ms       = static_cast<uint32_t>(yaml_int(get_node(runner_node, "period_ms"), 10));
            def.task_index      = static_cast<uint32_t>(yaml_int(get_node(runner_node, "task_index"), 0));

            // 解析 config 路径
            std::string config = yaml_str(get_node(runner_node, "config"));
            if (!config.empty()) {
                if (config[0] == '/') {
                    def.cfg_path = config;
                } else {
                    def.cfg_path = config_dir + "/" + config;
                }
            }

            // 解析 model_path
            std::string model_path = yaml_str(get_node(runner_node, "model_path"));
            if (!model_path.empty()) {
                if (model_path[0] == '/') {
                    def.model_path = model_path;
                } else {
                    def.model_path = config_dir + "/" + model_path;
                }
            }

            // 解析 trajectory_path
            std::string traj_path = yaml_str(get_node(runner_node, "trajectory_path"));
            if (!traj_path.empty()) {
                if (traj_path[0] == '/') {
                    def.trajectory_path = traj_path;
                } else {
                    def.trajectory_path = config_dir + "/" + traj_path;
                }
            }

            if (def.runner_type.empty()) {
                spdlog::warn("[parse_action_slots] action '{}' has runner with empty type, skipping",
                             action_name);
                continue;
            }

            slots[action_name].push_back(std::move(def));

            spdlog::debug("[parse_action_slots] {} → type={}, cfg={}, period={}ms, task={}",
                          action_name, def.runner_type, def.cfg_path,
                          def.period_ms, def.task_index);
        }
    }

    spdlog::info("[parse_action_slots] parsed {} actions from {}",
                 slots.size(), yaml_path);
    return slots;
}

}  // namespace mc
