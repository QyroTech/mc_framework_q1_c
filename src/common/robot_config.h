#pragma once
#include <string>
#include <vector>
#include <algorithm>
#include <spdlog/spdlog.h>
#include "config.h"           // constexpr constants: N_JOINTS, etc.
#include "config_parser.h"    // YamlConfig

// ═══════════════════════════════════════════════════════
// RobotConfig: Per-runner 运行时配置
// 替代原 config.h 中的可变全局变量
// 每个 Runner 在自己的 configure() 中从 YAML 构建, 传给 policy
// ═══════════════════════════════════════════════════════
struct RobotConfig {
    std::vector<std::string> joint_names;
    std::vector<float> default_pos;
    std::vector<float> kps;
    std::vector<float> kds;
    std::vector<float> action_scale;

    float obs_clip         = 18.0f;
    float action_clip      = 18.0f;
    float imu_roll_offset  = 0.0f;
    float imu_pitch_offset = 0.0f;
    float dof_vel_scale    = 0.05f;
    float ang_vel_scale    = 1.0f;
    bool  tn_clip          = true;

    RobotConfig() {
        joint_names.resize(N_JOINTS);
        default_pos.resize(N_JOINTS, 0.0f);
        kps.resize(N_JOINTS, 0.0f);
        kds.resize(N_JOINTS, 0.0f);
        action_scale.resize(N_JOINTS, 0.0f);
    }

    bool valid() const {
        return (int)joint_names.size() == N_JOINTS
            && (int)default_pos.size() == N_JOINTS
            && (int)kps.size() == N_JOINTS
            && (int)kds.size() == N_JOINTS
            && (int)action_scale.size() == N_JOINTS;
    }

    // 从 YamlConfig 构建 RobotConfig (复现 load_config 的级联逻辑)
    // 用法: auto cfg = RobotConfig::from_yaml(YamlConfig::from_yaml(path));
    static RobotConfig from_yaml(const YamlConfig& y) {
        RobotConfig cfg;

        // 关节名
        if (!y.joint_names.empty())
            cfg.joint_names = y.joint_names;

        // 是否有 face_down (mimic.*) 配置
        bool has_face_down = !y.mimic.default_pos.empty();

        // stand_up 格式: mimic.* (face_down)
        if (has_face_down) {
            cfg.default_pos = y.mimic.default_pos;
            cfg.kps = y.mimic.kps;
            cfg.kds = y.mimic.kds;
            cfg.action_scale = y.mimic.action_scale;
        }

        // walk_run/boxing 格式: robot.* 覆盖
        if (!y.robot_default_dof_pos.empty())
            cfg.default_pos = y.robot_default_dof_pos;
        if (!y.robot_kps.empty())
            cfg.kps = y.robot_kps;
        if (!y.robot_kds.empty())
            cfg.kds = y.robot_kds;

        // BaseConfig.action_scale 覆盖
        if (!y.base_action_scale.empty())
            cfg.action_scale = y.base_action_scale;

        // face_up fallback: 当 face_down 不存在时，使用 face_up.* 配置
        if (!has_face_down) {
            if (!y.face_up.default_pos.empty())
                cfg.default_pos = y.face_up.default_pos;
            if (!y.face_up.kps.empty())
                cfg.kps = y.face_up.kps;
            if (!y.face_up.kds.empty())
                cfg.kds = y.face_up.kds;
            if (!y.face_up.action_scale.empty())
                cfg.action_scale = y.face_up.action_scale;
        }

        // StandUpConfig top-level fallback: when neither face_down nor face_up
        // nested configs carry default_pos/kps/kds (new simplified YAML format
        // where these arrays live directly under StandUpConfig, not under mimic.*)
        if (cfg.default_pos.empty()
            || std::all_of(cfg.default_pos.begin(), cfg.default_pos.end(),
                           [](float v){ return v == 0.0f; })) {
            if (!y.default_pos.empty())
                cfg.default_pos = y.default_pos;
        }
        if (cfg.kps.empty()
            || std::all_of(cfg.kps.begin(), cfg.kps.end(),
                           [](float v){ return v == 0.0f; })) {
            if (!y.kps.empty())
                cfg.kps = y.kps;
        }
        if (cfg.kds.empty()
            || std::all_of(cfg.kds.begin(), cfg.kds.end(),
                           [](float v){ return v == 0.0f; })) {
            if (!y.kds.empty())
                cfg.kds = y.kds;
        }

        // mimic 标量参数
        if (has_face_down) {
            cfg.obs_clip        = y.mimic.obs_clip;
            cfg.action_clip     = y.mimic.action_clip;
            cfg.dof_vel_scale   = y.mimic.dof_vel_scale;
            cfg.imu_roll_offset = y.mimic.imu_roll_offset;
            cfg.imu_pitch_offset= y.mimic.imu_pitch_offset;
            cfg.tn_clip         = y.mimic.tn_clip;
        } else {
            // face_up 标量参数
            cfg.obs_clip        = y.face_up.obs_clip;
            cfg.action_clip     = y.face_up.action_clip;
            cfg.imu_roll_offset = y.face_up.imu_roll_offset;
            cfg.imu_pitch_offset= y.face_up.imu_pitch_offset;
            // dof_vel_scale / tn_clip 保持默认 (face_up 不使用)
        }

        return cfg;
    }

    void print(const std::string& label) const {
        // obs_clip / act_clip / dof_vel_scale / imu offsets 为加密配置值，不在生产日志中输出
        // 如需调试，使用 spdlog::debug 或设置 verbose 标志
        spdlog::debug("[RobotConfig:{}] obs_clip={} act_clip={} dof_vel_scale={} imu_off=[{},{}] tn_clip={}",
                  label, obs_clip, action_clip, dof_vel_scale,
                  imu_roll_offset, imu_pitch_offset, tn_clip);
    }
};
