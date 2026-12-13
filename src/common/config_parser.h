#pragma once
#include <string>
#include <vector>
#include <fstream>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <ryml.hpp>
#include <c4/std/string.hpp>

// ── Shared YAML helpers (used by all ryml-based parsers) ──

/// Read file and parse into a self-contained ryml::Tree
inline ryml::Tree load_yaml_tree(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open yaml: " + path);
    std::string buf((std::istreambuf_iterator<char>(f)),
                     std::istreambuf_iterator<char>());
    return ryml::parse_in_arena(ryml::to_csubstr(path), ryml::to_csubstr(buf));
}

/// Helper: convert c4::csubstr to std::string
inline std::string c4_to_str(c4::csubstr s) {
    return std::string(s.data(), s.size());
}

/// Read a sequence node into vector<float>
inline std::vector<float> yaml_float_list(ryml::ConstNodeRef node) {
    std::vector<float> r;
    if (!node.readable() || !node.is_seq()) return r;
    for (auto child : node.children()) {
        if (child.has_val()) {
            try { r.push_back(std::stof(c4_to_str(child.val()))); }
            catch (...) {}
        }
    }
    return r;
}

/// Read a sequence node into vector<string>
inline std::vector<std::string> yaml_string_list(ryml::ConstNodeRef node) {
    std::vector<std::string> r;
    if (!node.readable() || !node.is_seq()) return r;
    for (auto child : node.children()) {
        if (child.has_val())
            r.push_back(c4_to_str(child.val()));
    }
    return r;
}

/// Read scalar as float with default
inline float yaml_float(ryml::ConstNodeRef node, float def = 0.0f) {
    if (!node.readable() || !node.has_val()) return def;
    try { return std::stof(c4_to_str(node.val())); }
    catch (...) { return def; }
}

/// Read scalar as int with default
inline int yaml_int(ryml::ConstNodeRef node, int def = 0) {
    if (!node.readable() || !node.has_val()) return def;
    try { return std::stoi(c4_to_str(node.val())); }
    catch (...) { return def; }
}

/// Read scalar as string with default
inline std::string yaml_str(ryml::ConstNodeRef node, const std::string& def = "") {
    if (!node.readable() || !node.has_val()) return def;
    return c4_to_str(node.val());
}

/// Read scalar as bool with default
inline bool yaml_bool(ryml::ConstNodeRef node, bool def = false) {
    if (!node.readable() || !node.has_val()) return def;
    auto v = c4_to_str(node.val());
    return v == "true" || v == "1" || v == "yes";
}

/// Recursively find first occurrence of key in tree (depth-first)
inline ryml::ConstNodeRef find_first(ryml::ConstNodeRef node, const std::string& key) {
    if (!node.readable()) return {};
    if (node.is_map()) {
        for (auto child : node.children()) {
            if (child.has_key() && c4_to_str(child.key()) == key)
                return child;
        }
        for (auto child : node.children()) {
            auto found = find_first(child, key);
            if (found.readable()) return found;
        }
    } else if (node.is_seq()) {
        for (auto child : node.children()) {
            auto found = find_first(child, key);
            if (found.readable()) return found;
        }
    }
    return {};
}

// ── YamlConfig (struct unchanged — RobotConfig::from_yaml depends on it) ──

struct YamlConfig {
    // BaseConfig
    float base_dt = 0.002f;
    std::vector<std::string> joint_names;

    // StandUpConfig
    std::vector<float> default_pos;
    std::vector<float> kps;
    std::vector<float> kds;
    float duration_to_default_pos = 3.0f;
    float first_phase_duration = 2.0f;

    // mimic.face_down
    struct Mimic {
        std::string motion_name;
        std::string model_path;
        std::string trajectory_path;
        float dt = 0.02f;
        float obs_clip = 18.0f;
        float action_clip = 18.0f;
        float dof_vel_scale = 0.05f;
        float transition_window_duration = 0.4f;
        float imu_roll_offset = 0.0f;
        float imu_pitch_offset = 0.0f;
        bool  tn_clip = true;
        std::vector<float> action_scale;
        std::vector<float> default_pos;
        std::vector<float> kps;
        std::vector<float> kds;
    } mimic;

    // mimic.face_up (same structure as face_down, stored separately)
    struct FaceUp {
        std::string motion_name;
        std::string model_path;
        std::string trajectory_path;
        float dt = 0.02f;
        float obs_clip = 100.0f;
        float action_clip = 100.0f;
        float ang_vel_scale = 1.0f;
        float transition_window_duration = 0.4f;
        float imu_roll_offset = -0.04f;
        float imu_pitch_offset = 0.0f;
        std::vector<float> action_scale;
        std::vector<float> default_pos;
        std::vector<float> kps;
        std::vector<float> kds;
    } face_up;

    // ACConfig.robot (walk_run/boxing format)
    std::vector<float> robot_kps;
    std::vector<float> robot_kds;
    std::vector<float> robot_default_dof_pos;

    // BaseConfig.action_scale
    std::vector<float> base_action_scale;

    // custom transition window (WalkConfig / RL)
    float custom_transition_window = 0.0f;

    static YamlConfig from_yaml(const std::string& path);
    void dump() const;
};

// ── Implementation ──────────────────────────────────────────

namespace { // anonymous helpers for from_yaml

// Safe node accessor: returns invalid ConstNodeRef if key missing.
// Manual iteration instead of has_child()/operator[] because ryml
// mishandles keys that carry YAML anchors (e.g. &mimic).
inline ryml::ConstNodeRef get_node(ryml::ConstNodeRef parent, const std::string& key) {
    if (!parent.readable() || !parent.is_map()) return {};
    c4::csubstr k = ryml::to_csubstr(key);
    for (auto child : parent.children()) {
        if (child.has_key() && child.key() == k)
            return child;
    }
    return {};
}

// Parse a mimic subsection (face_down or face_up) into YamlConfig fields
void parse_mimic_node(ryml::ConstNodeRef node,
                       std::string& model_path,
                       std::string& trajectory_path,
                       std::string& motion_name,
                       float& dt, float& obs_clip, float& action_clip,
                       float& transition_window, float& imu_roll, float& imu_pitch,
                       std::vector<float>& action_scale,
                       std::vector<float>& def_pos,
                       std::vector<float>& kps, std::vector<float>& kds) {
    if (!node.readable()) return;
    motion_name         = yaml_str(get_node(node, "motion_name"), motion_name);
    model_path          = yaml_str(get_node(node, "model_path"), model_path);
    trajectory_path     = yaml_str(get_node(node, "trajectory_path"), trajectory_path);
    dt                  = yaml_float(get_node(node, "dt"), dt);
    obs_clip            = yaml_float(get_node(node, "obs_clip"), obs_clip);
    action_clip         = yaml_float(get_node(node, "action_clip"), action_clip);
    transition_window   = yaml_float(get_node(node, "transition_window_duration"), transition_window);
    imu_roll            = yaml_float(get_node(node, "imu_roll_offset"), imu_roll);
    imu_pitch           = yaml_float(get_node(node, "imu_pitch_offset"), imu_pitch);
    action_scale        = yaml_float_list(get_node(node, "action_scale"));
    def_pos             = yaml_float_list(get_node(node, "default_pos"));
    kps                 = yaml_float_list(get_node(node, "kps"));
    kds                 = yaml_float_list(get_node(node, "kds"));
}

} // anonymous namespace

inline YamlConfig YamlConfig::from_yaml(const std::string& path) {
    YamlConfig cfg;
    auto tree = load_yaml_tree(path);
    auto root = tree.rootref();

    // ── BaseConfig ──
    auto bc = get_node(root, "BaseConfig");
    if (bc.readable()) {
        cfg.base_dt     = yaml_float(get_node(bc, "dt"), 0.002f);
        cfg.joint_names = yaml_string_list(get_node(bc, "seq"));
        cfg.base_action_scale = yaml_float_list(get_node(bc, "action_scale"));

        // walk_run format: BaseConfig > policy > path
        auto policy = get_node(bc, "policy");
        if (policy.readable()) {
            auto pp = yaml_str(get_node(policy, "path"));
            if (!pp.empty() && cfg.mimic.model_path.empty())
                cfg.mimic.model_path = pp;
        }
    }

    // ── StandUpConfig ──
    auto su = get_node(root, "StandUpConfig");
    if (su.readable()) {
        cfg.default_pos             = yaml_float_list(get_node(su, "default_pos"));
        cfg.kps                     = yaml_float_list(get_node(su, "kps"));
        cfg.kds                     = yaml_float_list(get_node(su, "kds"));
        cfg.duration_to_default_pos = yaml_float(get_node(su, "duration_to_default_pos"), 3.0f);
        cfg.first_phase_duration    = yaml_float(get_node(su, "first_phase_duration"), 2.0f);
    }

    // ── mimic (stand_up format — nested under StandUpConfig) ──
    auto mimic_node = get_node(su, "mimic");
    if (mimic_node.readable()) {
        // face_down
        auto fd = get_node(mimic_node, "face_down");
        if (fd.readable()) {
            parse_mimic_node(fd,
                cfg.mimic.model_path, cfg.mimic.trajectory_path,
                cfg.mimic.motion_name,
                cfg.mimic.dt, cfg.mimic.obs_clip, cfg.mimic.action_clip,
                cfg.mimic.transition_window_duration,
                cfg.mimic.imu_roll_offset, cfg.mimic.imu_pitch_offset,
                cfg.mimic.action_scale, cfg.mimic.default_pos,
                cfg.mimic.kps, cfg.mimic.kds);
            cfg.mimic.dof_vel_scale = yaml_float(get_node(fd, "dof_vel_scale"), 0.05f);
            cfg.mimic.tn_clip = yaml_bool(get_node(fd, "tn_clip"), true);
        } else {
            // mimic without face_down nesting — values directly under mimic:
            parse_mimic_node(mimic_node,
                cfg.mimic.model_path, cfg.mimic.trajectory_path,
                cfg.mimic.motion_name,
                cfg.mimic.dt, cfg.mimic.obs_clip, cfg.mimic.action_clip,
                cfg.mimic.transition_window_duration,
                cfg.mimic.imu_roll_offset, cfg.mimic.imu_pitch_offset,
                cfg.mimic.action_scale, cfg.mimic.default_pos,
                cfg.mimic.kps, cfg.mimic.kds);
        }

        // face_up
        auto fu = get_node(mimic_node, "face_up");
        if (fu.readable()) {
            parse_mimic_node(fu,
                cfg.face_up.model_path, cfg.face_up.trajectory_path,
                cfg.face_up.motion_name,
                cfg.face_up.dt, cfg.face_up.obs_clip, cfg.face_up.action_clip,
                cfg.face_up.transition_window_duration,
                cfg.face_up.imu_roll_offset, cfg.face_up.imu_pitch_offset,
                cfg.face_up.action_scale, cfg.face_up.default_pos,
                cfg.face_up.kps, cfg.face_up.kds);
            cfg.face_up.ang_vel_scale = yaml_float(get_node(fu, "ang_vel_scale"), 1.0f);
        }
    }

    // ── Fallback model_path: search tree for first model_path / path (.onnx) ──
    if (cfg.mimic.model_path.empty()) {
        auto mp = find_first(root, "model_path");
        if (mp.readable()) {
            cfg.mimic.model_path = yaml_str(mp);
        } else {
            mp = find_first(root, "path");
            if (mp.readable()) {
                auto v = yaml_str(mp);
                if (v.size() > 5 && v.substr(v.size() - 5) == ".onnx")
                    cfg.mimic.model_path = v;
            }
        }
    }

    // ── Fallback trajectory_path: search for csv_path ──
    if (cfg.mimic.trajectory_path.empty()) {
        auto tp = find_first(root, "trajectory_path");
        if (tp.readable()) {
            cfg.mimic.trajectory_path = yaml_str(tp);
        } else {
            tp = find_first(root, "csv_path");
            if (tp.readable())
                cfg.mimic.trajectory_path = yaml_str(tp);
        }
    }

    // ── ACConfig.robot (kps, kds, default_dof_pos) ──
    auto robot_node = find_first(root, "robot");
    if (robot_node.readable()) {
        cfg.robot_kps             = yaml_float_list(get_node(robot_node, "kps"));
        cfg.robot_kds             = yaml_float_list(get_node(robot_node, "kds"));
        cfg.robot_default_dof_pos = yaml_float_list(get_node(robot_node, "default_dof_pos"));
    }

    // ── custom.transition_window_duration (WalkConfig / RL) ──
    auto custom_node = find_first(root, "custom");
    if (custom_node.readable()) {
        cfg.custom_transition_window =
            yaml_float(get_node(custom_node, "transition_window_duration"), 0.0f);
    }

    // ── Boxing format: top-level stiffness, damping, default_pos, action_scale ──
    // Boxing YAML has no BaseConfig/StandUpConfig/ACConfig wrapping.
    // Read these as fallbacks (only if no ACConfig.robot values were found).
    if (cfg.robot_kps.empty()) {
        auto stiffness = get_node(root, "stiffness");
        if (stiffness.readable())
            cfg.robot_kps = yaml_float_list(stiffness);
    }
    if (cfg.robot_kds.empty()) {
        auto damping = get_node(root, "damping");
        if (damping.readable())
            cfg.robot_kds = yaml_float_list(damping);
    }
    if (cfg.robot_default_dof_pos.empty()) {
        auto dp = get_node(root, "default_pos");
        if (dp.readable())
            cfg.robot_default_dof_pos = yaml_float_list(dp);
    }

    // ── Boxing format: top-level scalar fallbacks ──
    // Boxing YAML places obs_clip, action_clip, dof_vel_scale, etc. at root level.
    // mimic.* defaults are used when no mimic section exists; override from root if present.
    {
        auto oc = get_node(root, "obs_clip");
        if (oc.readable()) cfg.mimic.obs_clip = yaml_float(oc, cfg.mimic.obs_clip);

        auto ac = get_node(root, "action_clip");
        if (ac.readable()) cfg.mimic.action_clip = yaml_float(ac, cfg.mimic.action_clip);

        auto dvs = get_node(root, "dof_vel_scale");
        if (dvs.readable()) cfg.mimic.dof_vel_scale = yaml_float(dvs, cfg.mimic.dof_vel_scale);

        auto tnc = get_node(root, "tn_clip");
        if (tnc.readable()) cfg.mimic.tn_clip = yaml_bool(tnc, cfg.mimic.tn_clip);

        auto iro = get_node(root, "imu_roll_offset");
        if (iro.readable()) cfg.mimic.imu_roll_offset = yaml_float(iro, cfg.mimic.imu_roll_offset);

        auto ipo = get_node(root, "imu_pitch_offset");
        if (ipo.readable()) cfg.mimic.imu_pitch_offset = yaml_float(ipo, cfg.mimic.imu_pitch_offset);
    }

    // ── Boxing format: top-level action_scale fallback ──
    // Boxing YAML places action_scale at root (not under BaseConfig).
    if (cfg.base_action_scale.empty()) {
        auto as_node = get_node(root, "action_scale");
        if (as_node.readable() && as_node.is_seq())
            cfg.base_action_scale = yaml_float_list(as_node);
    }

    // ── Diagnostics ──
    // 仅打印数组大小 (不泄露实际配置值)
    spdlog::debug("[YAML] parsed: joint_names={} default_pos={} kps={} kds={} robot_kps={} robot_kds={} robot_default_dof_pos={} base_action_scale={}",
              cfg.joint_names.size(), cfg.default_pos.size(), cfg.kps.size(), cfg.kds.size(),
              cfg.robot_kps.size(), cfg.robot_kds.size(), cfg.robot_default_dof_pos.size(),
              cfg.base_action_scale.size());

    return cfg;
}

inline void YamlConfig::dump() const {
    spdlog::debug("[YamlConfig] joints={} kps={} kds={} base_action_scale={}",
              joint_names.size(), kps.size(), kds.size(), base_action_scale.size());
}
