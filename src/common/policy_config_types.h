#pragma once
// ─────────────────────────────────────────────────────────────
// policy_config_types.h — PolicyConfig 纯数据结构
// ─────────────────────────────────────────────────────────────
// 从 src/adapters/unified_policy.h 提取到 common 层，
// 切断 common(policy_config_parser) → adapters 的依赖。
// ═══════════════════════════════════════════════════════════

#include "shared_types.h"
#include "robot_config.h"
#include <vector>
#include <string>
#include <set>
#include <cstdint>

// ═══════════════════════════════════════════════════════
// PolicyConfig: 驱动 UnifiedPolicy 的全参数配置
// 由 Runner 在 configure_impl() 中构建
// 五段: 核心 / 观测布局 / 轨迹 / ONNX / 输出
// ═══════════════════════════════════════════════════════
struct PolicyConfig {
    // ── 核心参数 ──
    int obs_dim      = 72;
    int hist_len     = 10;
    int action_dim   = 22;
    float obs_clip   = 18.0f;
    float action_clip = 18.0f;

    // ── 观测布局 ──
    enum ImuMode { GRAVITY_PROJ, EULER };
    ImuMode imu_mode = GRAVITY_PROJ;
    float ang_vel_scale = 1.0f;     // Mimic=1.0, Boxing=YAML, RL=YAML
    float dof_pos_scale = 1.0f;     // RL may override
    float dof_vel_scale_override = -1.0f;  // -1 → use robot.dof_vel_scale
    bool  has_command = false;       // RL: external velocity command
    float command_lin_scale = 1.0f;
    float command_ang_scale = 1.0f;

    struct ObsIndex {
        int imu_omega  = 0;
        int imu_repr   = 3;
        int command    = -1;   // -1 = skip
        int pattern    = -1;
        int pos        = 6;
        int vel        = 28;
        int action     = 50;
        int cpg        = -1;
    } obs_index;

    std::vector<float> constant_pattern;   // RL: {0.8, 0.0}
    std::vector<float> constant_cpg;       // RL: {0.0, 1.0, 0.0, 1.0}
    std::set<int> skip_action_joints;      // RL: {15,16,19,20}

    // ── 轨迹 ──
    enum TrajMode { TRAJ_NONE, TRAJ_REFERENCE, TRAJ_LOOKAHEAD };
    TrajMode traj_mode = TRAJ_NONE;
    int traj_cols    = 32;       // columns per CSV row to use
    int traj_window  = 20;       // window width
    int traj_lookahead = 10;     // lookahead offset (frame + N)
    bool csv_skip_header = false;

    // ── ONNX ──
    enum OnnxMode { SINGLE_INPUT, DUAL_INPUT };
    OnnxMode onnx_mode = SINGLE_INPUT;

    // ── 输出 ──
    enum TransMode { TRANS_NONE, TRANS_MIMIC, TRANS_BOXING };
    TransMode trans_mode = TRANS_NONE;
    float trans_window_frames = 20.0f;
    bool  torque_clip = false;
    std::set<int> big_joints;      // 34Nm
    std::set<int> small_joints;    // 21Nm
    enum FinishMode { FINISH_CSV_END, FINISH_NEVER };
    FinishMode finish_mode = FINISH_CSV_END;

    // ── 已有 ──
    RobotConfig robot;

    // Model-specific PD gains (for RL). Empty → use robot.kps/kds.
    std::vector<float> model_kps;
    std::vector<float> model_kds;
    std::vector<float> model_default_pos;
    std::vector<float> model_action_scale;
};
