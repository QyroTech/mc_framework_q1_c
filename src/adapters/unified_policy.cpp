#include "unified_policy.h"
#include "quaternion.h"
#include "config.h"
#include <fstream>
#include <sstream>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// UnifiedPolicy implementation
// ═══════════════════════════════════════════════════════

void UnifiedPolicy::init(ONNXAsyncSession* session, const PolicyConfig& cfg) {
    session_ = session;
    cfg_ = cfg;

    // Resolve PD gains: model-specific > robot
    kps_ = cfg.model_kps.empty() ? cfg.robot.kps : cfg.model_kps;
    kds_ = cfg.model_kds.empty() ? cfg.robot.kds : cfg.model_kds;
    default_pos_ = cfg.model_default_pos.empty() ? cfg.robot.default_pos : cfg.model_default_pos;
    action_scale_ = cfg.model_action_scale.empty() ? cfg.robot.action_scale : cfg.model_action_scale;

    // Safety: ensure correct sizes
    int n = cfg_.action_dim;
    auto ensure = [n](std::vector<float>& v, float def) {
        if ((int)v.size() != n) v.assign(n, def);
    };
    ensure(kps_, 30.0f);
    ensure(kds_, 1.0f);
    ensure(default_pos_, 0.0f);
    ensure(action_scale_, 0.5f);

    // Effective dof_vel_scale
    actual_dof_vel_scale_ = (cfg_.dof_vel_scale_override >= 0.0f)
        ? cfg_.dof_vel_scale_override : cfg_.robot.dof_vel_scale;

    // Allocate buffers
    pos_buf_.resize(n, 0.0f);
    vel_buf_.resize(n, 0.0f);
    obs_buf_.resize(cfg_.obs_dim, 0.0f);
    obs_hist_.resize(cfg_.obs_dim * cfg_.hist_len, 0.0f);
    action_buf_.resize(n, 0.0f);
    last_action_.resize(n, 0.0f);
    last_joint_cmd_.resize(n, 0.0f);
    last_target_pos_.resize(n, 0.0f);
    clipped_buf_.resize(n, 0.0f);

    // Trajectory buffer
    if (cfg_.traj_mode != PolicyConfig::TRAJ_NONE) {
        traj_buf_.resize(cfg_.traj_cols * cfg_.traj_window, 0.0f);
    }

    // Policy input
    int total_input = cfg_.obs_dim * cfg_.hist_len;
    if (cfg_.traj_mode != PolicyConfig::TRAJ_NONE)
        total_input += cfg_.traj_cols * cfg_.traj_window;
    policy_input_.resize(total_input, 0.0f);

    // Override obs_dim / hist_len from ONNX for DUAL_INPUT
    if (cfg_.onnx_mode == PolicyConfig::DUAL_INPUT && session_) {
        cfg_.obs_dim = static_cast<int>(session_->input_size(0));
        obs_buf_.resize(cfg_.obs_dim, 0.0f);
        int derived_hist = static_cast<int>(session_->input_size(1)) / cfg_.obs_dim;
        if (derived_hist > 0) cfg_.hist_len = derived_hist;
        obs_hist_.resize(cfg_.obs_dim * cfg_.hist_len, 0.0f);
        policy_input_.resize(0); // not used for dual input
    }

    spdlog::info("[UnifiedPolicy] init: obs_dim={} hist_len={} action_dim={} "
                 "imu_mode={} traj_mode={} onnx_mode={} trans_mode={}",
                 cfg_.obs_dim, cfg_.hist_len, cfg_.action_dim,
                 (int)cfg_.imu_mode, (int)cfg_.traj_mode,
                 (int)cfg_.onnx_mode, (int)cfg_.trans_mode);
}

// ── CSV loading ─────────────────────────────────────
void UnifiedPolicy::load_trajectory(const std::string& csv_path) {
    if (csv_path.empty()) {
        spdlog::error("[UnifiedPolicy] csv_path is empty");
        return;
    }
    std::ifstream file(csv_path);
    if (!file.is_open()) {
        spdlog::error("[UnifiedPolicy] cannot open CSV: {}", csv_path);
        return;
    }

    cmd_data_.clear();
    std::string line;
    bool first = true;

    while (std::getline(file, line)) {
        if (line.empty()) continue;
        if (cfg_.csv_skip_header && first) { first = false; continue; }

        std::stringstream ss(line);
        std::string token;
        std::vector<float> row;
        try {
            while (std::getline(ss, token, ','))
                row.push_back(std::stof(token));
        } catch (const std::exception& e) {
            spdlog::warn("[UnifiedPolicy] CSV parse error: {}", e.what());
            continue;
        }
        if (!row.empty()) cmd_data_.push_back(std::move(row));
    }

    if (cmd_data_.empty()) {
        spdlog::error("[UnifiedPolicy] no valid rows in CSV");
        num_frames_ = 0;
        return;
    }

    num_frames_ = static_cast<int>(cmd_data_.size());

    // Subtract default_pos from last N_JOINTS columns
    int n = cfg_.action_dim;
    int cols = static_cast<int>(cmd_data_[0].size());
    for (auto& row : cmd_data_) {
        for (int i = 0; i < n; ++i) {
            int idx = cols - n + i;
            if (idx >= 0 && idx < cols)
                row[idx] -= default_pos_[i];
        }
    }

    spdlog::info("[UnifiedPolicy] loaded trajectory: {} frames, {} cols",
                 num_frames_, cols);
}

// ── Joint index mapping ─────────────────────────────
void UnifiedPolicy::build_js_idx_(const JointStateCache& js) {
    int n = cfg_.action_dim;
    js_idx_.resize(n, -1);
    const auto& joint_names = cfg_.robot.joint_names;

    for (int i = 0; i < n; ++i) {
        auto it = std::find(js.names.begin(), js.names.end(), joint_names[i]);
        if (it != js.names.end()) {
            js_idx_[i] = static_cast<int>(std::distance(js.names.begin(), it));
        } else {
            spdlog::error("[UnifiedPolicy] joint not found in JS: {}", joint_names[i]);
        }
    }
    js_idx_ready_ = true;
    spdlog::info("[UnifiedPolicy] joint mapping validated ({})", js_idx_.size());
}

// ── Observation builder ─────────────────────────────
void UnifiedPolicy::build_obs_(const JointStateCache& js, const IMUStateCache& imu) {
    if (!js_idx_ready_) build_js_idx_(js);

    int n = cfg_.action_dim;

    // Extract joint pos/vel
    for (int i = 0; i < n; ++i) {
        int idx = js_idx_[i];
        if (idx >= 0 && idx < static_cast<int>(js.positions.size())) {
            pos_buf_[i] = js.positions[idx];
            vel_buf_[i] = (idx < static_cast<int>(js.velocities.size()))
                           ? js.velocities[idx] : 0.0f;
        } else {
            pos_buf_[i] = 0.0f;
            vel_buf_[i] = 0.0f;
        }
    }

    // IMU processing
    Quat q = pitch_offset_quat(imu.quat_wxyz,
                                cfg_.robot.imu_roll_offset,
                                cfg_.robot.imu_pitch_offset);
    Vec3 imu_repr{};
    if (cfg_.imu_mode == PolicyConfig::GRAVITY_PROJ) {
        imu_repr = gravity_orientation(q);
    } else {
        auto ev = quat_to_euler_vec(q.data());
        for (int i = 0; i < 3; ++i) imu_repr[i] = ev[i];
    }

    // Fill observation buffer by field
    auto& o = obs_buf_;
    std::fill(o.begin(), o.end(), 0.0f);

    // imu_omega (always 3 elements)
    if (cfg_.obs_index.imu_omega >= 0) {
        for (int i = 0; i < 3; ++i)
            o[cfg_.obs_index.imu_omega + i] = imu.angular_vel[i] * cfg_.ang_vel_scale;
    }

    // imu_repr (gravity_proj or euler, always 3 elements)
    if (cfg_.obs_index.imu_repr >= 0) {
        for (int i = 0; i < 3; ++i)
            o[cfg_.obs_index.imu_repr + i] = imu_repr[i];
    }

    // command (RL: 3 elements)
    if (cfg_.has_command && cfg_.obs_index.command >= 0) {
        o[cfg_.obs_index.command + 0] = command_[0] * cfg_.command_lin_scale;
        o[cfg_.obs_index.command + 1] = command_[1] * cfg_.command_lin_scale;
        o[cfg_.obs_index.command + 2] = command_[2] * cfg_.command_ang_scale;
    }

    // pattern (RL: constant values)
    if (!cfg_.constant_pattern.empty() && cfg_.obs_index.pattern >= 0) {
        for (size_t i = 0; i < cfg_.constant_pattern.size(); ++i)
            o[cfg_.obs_index.pattern + (int)i] = cfg_.constant_pattern[i];
    }

    // pos: (pos - default_pos) * dof_pos_scale
    if (cfg_.obs_index.pos >= 0) {
        for (int i = 0; i < n; ++i)
            o[cfg_.obs_index.pos + i] = (pos_buf_[i] - default_pos_[i]) * cfg_.dof_pos_scale;
    }

    // vel: vel * dof_vel_scale
    if (cfg_.obs_index.vel >= 0) {
        for (int i = 0; i < n; ++i)
            o[cfg_.obs_index.vel + i] = vel_buf_[i] * actual_dof_vel_scale_;
    }

    // action: last_action, optionally skipping joints
    if (cfg_.obs_index.action >= 0) {
        if (cfg_.skip_action_joints.empty()) {
            for (int i = 0; i < n; ++i)
                o[cfg_.obs_index.action + i] = last_action_[i];
        } else {
            int k = 0;
            for (int i = 0; i < n; ++i) {
                if (cfg_.skip_action_joints.count(i)) continue;
                o[cfg_.obs_index.action + k++] = last_action_[i];
            }
        }
    }

    // cpg (RL: constant values)
    if (!cfg_.constant_cpg.empty() && cfg_.obs_index.cpg >= 0) {
        for (size_t i = 0; i < cfg_.constant_cpg.size(); ++i)
            o[cfg_.obs_index.cpg + (int)i] = cfg_.constant_cpg[i];
    }

    // Clamp observation
    for (auto& v : o)
        v = std::clamp(v, -cfg_.obs_clip, cfg_.obs_clip);

    // Slide history
    int obs_sz = cfg_.obs_dim;
    if (first_compute_) {
        first_compute_ = false;
        for (int f = 0; f < cfg_.hist_len; ++f)
            std::memcpy(obs_hist_.data() + f * obs_sz, o.data(), obs_sz * sizeof(float));
        spdlog::info("[UnifiedPolicy] first compute: filled all {} obs columns with same obs",
                     cfg_.hist_len);
    } else {
        std::memmove(obs_hist_.data(), obs_hist_.data() + obs_sz,
                     (obs_sz * cfg_.hist_len - obs_sz) * sizeof(float));
        std::memcpy(obs_hist_.data() + obs_sz * (cfg_.hist_len - 1),
                    o.data(), obs_sz * sizeof(float));
    }
}

// ── Trajectory: reference mode (MimicPolicy) ────────
void UnifiedPolicy::update_traj_reference_() {
    int cols = cfg_.traj_cols;
    int win  = cfg_.traj_window;
    int la   = cfg_.traj_lookahead;

    // Sliding window: shift left by 1 column, append new column at end
    std::memmove(traj_buf_.data(), traj_buf_.data() + cols,
                 (cols * win - cols) * sizeof(float));
    int cmd_row = std::min(frame_ + la, num_frames_ - 1);
    if (cmd_row >= 0 && cmd_row < num_frames_) {
        int copy_n = std::min(cols, static_cast<int>(cmd_data_[cmd_row].size()));
        std::memcpy(traj_buf_.data() + (win - 1) * cols,
                    cmd_data_[cmd_row].data(), copy_n * sizeof(float));
    }
}

// ── Trajectory: lookahead mode (BoxingPolicy) ───────
void UnifiedPolicy::update_traj_lookahead_() {
    int cols = cfg_.traj_cols;
    int win  = cfg_.traj_window;
    int half = win / 2;  // 10

    if (time_step == 0) {
        // First frame: cols[0:half] = frame 0, cols[half:win] = frames[1:half+1]
        for (int col = 0; col < half; ++col) {
            for (int row = 0; row < cols; ++row)
                traj_buf_[col * cols + row] = cmd_data_[0][row];
        }
        for (int col = half; col < win; ++col) {
            int fi = std::min(col - half + 1, num_frames_ - 1);
            for (int row = 0; row < cols; ++row)
                traj_buf_[col * cols + row] = cmd_data_[fi][row];
        }
    } else {
        // Sliding window
        for (int col = 0; col < win - 1; ++col) {
            std::copy(traj_buf_.begin() + (col + 1) * cols,
                      traj_buf_.begin() + (col + 1) * cols + cols,
                      traj_buf_.begin() + col * cols);
        }
        int next_idx = std::min(time_step + half, num_frames_ - 1);
        for (int row = 0; row < cols; ++row)
            traj_buf_[(win - 1) * cols + row] = cmd_data_[next_idx][row];
    }
}

// ── ONNX inference ──────────────────────────────────
std::vector<float> UnifiedPolicy::run_inference_() {
    if (!session_) return {};

    if (cfg_.onnx_mode == PolicyConfig::DUAL_INPUT) {
        NamedTensor t1{session_->input_name(0),
                        {1, (int64_t)cfg_.obs_dim}, obs_buf_};
        NamedTensor t2{session_->input_name(1),
                        {1, (int64_t)(cfg_.obs_dim * cfg_.hist_len)}, obs_hist_};
        return session_->infer_sync({t1, t2});
    }

    // SINGLE_INPUT: flatten [obs_hist | traj_buf] into policy_input_
    int idx = 0;
    int obs_sz = cfg_.obs_dim;

    // obs_hist: column-major (oldest first)
    for (int col = 0; col < cfg_.hist_len; ++col)
        for (int row = 0; row < obs_sz; ++row)
            policy_input_[idx++] = obs_hist_[col * obs_sz + row];

    // trajectory buffer (if any)
    if (cfg_.traj_mode != PolicyConfig::TRAJ_NONE) {
        for (int col = 0; col < cfg_.traj_window; ++col)
            for (int row = 0; row < cfg_.traj_cols; ++row) {
                float v = traj_buf_[col * cfg_.traj_cols + row];
                policy_input_[idx++] = std::clamp(v, -cfg_.obs_clip, cfg_.obs_clip);
            }
    }

    NamedTensor input{session_->input_name(0),
                       {1, (int64_t)idx}, policy_input_};
    return session_->infer_sync({input});
}

// ── Post-processing ─────────────────────────────────
std::vector<float> UnifiedPolicy::post_process_(const std::vector<float>& raw_action) {
    int n = cfg_.action_dim;

    // 1. Clip action
    for (int i = 0; i < n; ++i)
        action_buf_[i] = std::clamp(raw_action[i], -cfg_.action_clip, cfg_.action_clip);
    last_action_ = action_buf_;

    // 2. target = action * action_scale + default_pos
    std::vector<float> target(n);
    for (int i = 0; i < n; ++i)
        target[i] = action_buf_[i] * action_scale_[i] + default_pos_[i];

    // 3. Transition blending
    float ratio = transition_ratio_();
    if (ratio < 1.0f) {
        for (int i = 0; i < n; ++i)
            target[i] = ratio * target[i] + (1.0f - ratio) * last_joint_cmd_[i];
    }

    // 4. Torque clipping
    if (cfg_.torque_clip)
        clip_target_by_torque_(target, pos_buf_, vel_buf_);

    return target;
}

// ── Torque-based position clipping ──────────────────
void UnifiedPolicy::clip_target_by_torque_(
    std::vector<float>& target,
    const std::vector<float>& pos,
    const std::vector<float>& vel)
{
    clipped_buf_ = target;
    int n = cfg_.action_dim;

    for (int i = 0; i < n; ++i) {
        float kp = kps_[i], kd = kds_[i];
        if (kp < 1e-6f) continue;
        float v = vel[i];
        float max_tau = 0.0f, min_tau = 0.0f;

        if (cfg_.big_joints.count(i)) {
            // Big joints: 34Nm, speed > 7.5 rad/s linear derating
            max_tau = std::clamp(34.0f - 34.0f / 9.5f * (v - 7.5f), 0.0f, 34.0f);
            min_tau = std::clamp(-34.0f - 34.0f / 9.5f * (v + 7.5f), -34.0f, 0.0f);
        } else if (cfg_.small_joints.count(i)) {
            // Small joints: 21Nm, speed > 8.0 rad/s linear derating
            max_tau = std::max(0.0f, std::min(21.0f,
                               21.0f - 21.0f / 8.0f * (v - 8.0f)));
            min_tau = std::min(0.0f, std::max(-21.0f,
                               -21.0f - 21.0f / 8.0f * (v + 8.0f)));
        } else {
            continue;
        }

        float max_pos = (max_tau + v * kd) / kp + pos[i];
        float min_pos = (min_tau + v * kd) / kp + pos[i];
        clipped_buf_[i] = std::clamp(target[i], min_pos, max_pos);
    }
    target = clipped_buf_;
}

// ── Transition ratio ────────────────────────────────
float UnifiedPolicy::transition_ratio_() const {
    switch (cfg_.trans_mode) {
        case PolicyConfig::TRANS_MIMIC:
            return std::min(static_cast<float>(frame_) / cfg_.trans_window_frames, 1.0f);
        case PolicyConfig::TRANS_BOXING:
            return std::min((time_step + 1) / cfg_.trans_window_frames, 1.0f);
        case PolicyConfig::TRANS_NONE:
        default:
            return 1.0f;
    }
}

// ── Quaternion → Euler helper ───────────────────────
std::vector<float> UnifiedPolicy::quat_to_euler_vec(const float q[4]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float r = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    float p = asinf(std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
    float yw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    return {r, p, yw};
}

// ═══════════════════════════════════════════════════════
// Main compute pipeline
// ═══════════════════════════════════════════════════════
std::vector<float> UnifiedPolicy::compute(
    const JointStateCache& js, const IMUStateCache& imu)
{
    if (!session_) {
        spdlog::error("[UnifiedPolicy] session is null");
        return last_target_pos_;
    }

    // Gravity guard check
    if (gravity_guard_ && gravity_guard_->enabled()) {
        Quat q_offset = pitch_offset_quat(imu.quat_wxyz,
                                           cfg_.robot.imu_roll_offset,
                                           cfg_.robot.imu_pitch_offset);
        Vec3 gp = gravity_orientation(q_offset);
        if (gravity_guard_->detect(gp, time_step)) {
            gg_triggered_ = true;
            spdlog::warn("[UnifiedPolicy] gravity guard triggered at frame {}", time_step);
            return last_target_pos_;
        }
    }

    // Build observation + slide history
    build_obs_(js, imu);

    // Update trajectory buffer
    if (cfg_.traj_mode == PolicyConfig::TRAJ_REFERENCE)
        update_traj_reference_();
    else if (cfg_.traj_mode == PolicyConfig::TRAJ_LOOKAHEAD)
        update_traj_lookahead_();

    // ONNX inference
    auto raw_action = run_inference_();
    if (raw_action.empty() || static_cast<int>(raw_action.size()) < cfg_.action_dim) {
        spdlog::error("[UnifiedPolicy] ONNX output too small: {} < {}",
                      raw_action.size(), cfg_.action_dim);
        return last_target_pos_;
    }

    // Check for non-finite
    for (int i = 0; i < cfg_.action_dim; ++i) {
        if (!std::isfinite(raw_action[i])) {
            spdlog::error("[UnifiedPolicy] non-finite output at [{}]", i);
            return last_target_pos_;
        }
    }

    // Post-process: clip, scale, blend, torque clip
    last_target_pos_ = post_process_(raw_action);

    // Mark policy ready
    _policy_ready = true;

    // Advance frame
    if (cfg_.finish_mode == PolicyConfig::FINISH_CSV_END) {
        if (frame_ < num_frames_ - 1) frame_++;
        time_step = frame_;
    } else {
        frame_++;
        time_step = frame_;
    }

    return last_target_pos_;
}

// ═══════════════════════════════════════════════════════
// Reset (simple — no inference)
// ═══════════════════════════════════════════════════════
void UnifiedPolicy::reset(const std::vector<float>& init_cmd) {
    int n = cfg_.action_dim;
    for (int i = 0; i < n && i < static_cast<int>(init_cmd.size()); ++i) {
        last_joint_cmd_[i] = init_cmd[i];
        last_target_pos_[i] = init_cmd[i];
    }
    std::fill(last_action_.begin(), last_action_.end(), 0.0f);
    std::fill(obs_hist_.begin(), obs_hist_.end(), 0.0f);
    std::fill(traj_buf_.begin(), traj_buf_.end(), 0.0f);
    frame_ = 0;
    time_step = 0;
    first_compute_ = true;
    gg_triggered_ = false;
    _policy_ready = false;

    if (gravity_guard_) gravity_guard_->reset();
}

// ═══════════════════════════════════════════════════════
// Reset with warmup (first-frame inference)
// ═══════════════════════════════════════════════════════
bool UnifiedPolicy::reset(const std::vector<float>& init_cmd,
                           const JointStateCache& js,
                           const IMUStateCache& imu)
{
    // Basic reset first
    reset(init_cmd);
    build_js_idx_(js);

    // Clear buffers again (reset cleared them, but build_js_idx_ doesn't touch)
    std::fill(obs_hist_.begin(), obs_hist_.end(), 0.0f);
    std::fill(traj_buf_.begin(), traj_buf_.end(), 0.0f);
    std::fill(last_action_.begin(), last_action_.end(), 0.0f);
    last_target_pos_ = last_joint_cmd_;
    frame_ = 0;
    time_step = 0;
    first_compute_ = true;

    // ── TRANS_BOXING: lazy init (no warmup inference) ──
    if (cfg_.trans_mode == PolicyConfig::TRANS_BOXING) {
        spdlog::info("[UnifiedPolicy] reset: lazy init mode, "
                     "target[0]={}", last_target_pos_[0]);
        return true;
    }

    // ── TRANS_MIMIC: warmup inference but don't apply output ──
    if (cfg_.trans_mode == PolicyConfig::TRANS_MIMIC) {
        int n = cfg_.action_dim;

        // Build observation from current state
        Quat q = pitch_offset_quat(imu.quat_wxyz,
                                    cfg_.robot.imu_roll_offset,
                                    cfg_.robot.imu_pitch_offset);
        Vec3 gravity_proj = gravity_orientation(q);

        std::fill(obs_buf_.begin(), obs_buf_.end(), 0.0f);
        // ang_vel (no scaling for Mimic — ang_vel_scale=1.0 in config)
        if (cfg_.obs_index.imu_omega >= 0)
            for (int i = 0; i < 3; ++i)
                obs_buf_[cfg_.obs_index.imu_omega + i] = imu.angular_vel[i] * cfg_.ang_vel_scale;
        // gravity
        if (cfg_.obs_index.imu_repr >= 0)
            for (int i = 0; i < 3; ++i)
                obs_buf_[cfg_.obs_index.imu_repr + i] = gravity_proj[i];
        // pos
        for (int i = 0; i < n; ++i) {
            float pos = (i < static_cast<int>(js.positions.size()) && js_idx_[i] >= 0)
                         ? js.positions[js_idx_[i]] : default_pos_[i];
            obs_buf_[cfg_.obs_index.pos + i] = (pos - default_pos_[i]) * cfg_.dof_pos_scale;
        }
        // vel
        for (int i = 0; i < n; ++i) {
            float vel = (i < static_cast<int>(js.velocities.size()) && js_idx_[i] >= 0)
                         ? js.velocities[js_idx_[i]] : 0.0f;
            obs_buf_[cfg_.obs_index.vel + i] = vel * actual_dof_vel_scale_;
        }
        // last_action = 0 (already zeroed)
        // clip
        for (auto& v : obs_buf_) v = std::clamp(v, -cfg_.obs_clip, cfg_.obs_clip);

        // Fill all history with same obs
        int obs_sz = cfg_.obs_dim;
        for (int f = 0; f < cfg_.hist_len; ++f)
            std::memcpy(obs_hist_.data() + f * obs_sz, obs_buf_.data(),
                        obs_sz * sizeof(float));

        // Fill trajectory for warmup (mimic: all windows = frame+lookahead)
        if (cfg_.traj_mode == PolicyConfig::TRAJ_REFERENCE) {
            int cmd_row = std::min(cfg_.traj_lookahead, num_frames_ - 1);
            if (cmd_row >= 0 && cmd_row < num_frames_) {
                for (int w = 0; w < cfg_.traj_window; ++w) {
                    int copy_n = std::min(cfg_.traj_cols,
                                          static_cast<int>(cmd_data_[cmd_row].size()));
                    std::memcpy(traj_buf_.data() + w * cfg_.traj_cols,
                                cmd_data_[cmd_row].data(), copy_n * sizeof(float));
                }
            }
        }

        // Run inference (warmup only — don't apply output)
        auto output = run_inference_();
        if (static_cast<int>(output.size()) >= n) {
            for (int i = 0; i < n; ++i) {
                if (!std::isfinite(output[i])) {
                    spdlog::error("[UnifiedPolicy] reset: non-finite output at [{}]", i);
                    return false;
                }
            }
        }

        // Keep last_joint_cmd = init_cmd (blending anchor)
        // Keep last_action = 0
        first_compute_ = true;  // first compute() will re-fill history
        spdlog::info("[UnifiedPolicy] reset: MimicPolicy warmup done, "
                     "keeping last_joint_cmd=init_cmd (blending anchor preserved)");
        return true;
    }

    // ── TRANS_NONE: RL warmup — apply output ──
    {
        int n = cfg_.action_dim;

        // Build observation
        Quat q = pitch_offset_quat(imu.quat_wxyz,
                                    cfg_.robot.imu_roll_offset,
                                    cfg_.robot.imu_pitch_offset);
        auto ev = quat_to_euler_vec(q.data());
        Vec3 euler{ev[0], ev[1], ev[2]};

        std::fill(obs_buf_.begin(), obs_buf_.end(), 0.0f);

        if (cfg_.obs_index.imu_omega >= 0)
            for (int i = 0; i < 3; ++i)
                obs_buf_[cfg_.obs_index.imu_omega + i] = imu.angular_vel[i] * cfg_.ang_vel_scale;

        if (cfg_.obs_index.imu_repr >= 0)
            for (int i = 0; i < 3; ++i)
                obs_buf_[cfg_.obs_index.imu_repr + i] = euler[i];

        if (cfg_.has_command && cfg_.obs_index.command >= 0) {
            obs_buf_[cfg_.obs_index.command + 0] = command_[0] * cfg_.command_lin_scale;
            obs_buf_[cfg_.obs_index.command + 1] = command_[1] * cfg_.command_lin_scale;
            obs_buf_[cfg_.obs_index.command + 2] = command_[2] * cfg_.command_ang_scale;
        }

        if (!cfg_.constant_pattern.empty() && cfg_.obs_index.pattern >= 0)
            for (size_t i = 0; i < cfg_.constant_pattern.size(); ++i)
                obs_buf_[cfg_.obs_index.pattern + (int)i] = cfg_.constant_pattern[i];

        for (int i = 0; i < n; ++i) {
            float pos = (i < static_cast<int>(js.positions.size()) && js_idx_[i] >= 0)
                         ? js.positions[js_idx_[i]] : default_pos_[i];
            obs_buf_[cfg_.obs_index.pos + i] = (pos - default_pos_[i]) * cfg_.dof_pos_scale;
        }

        for (int i = 0; i < n; ++i) {
            float vel = (i < static_cast<int>(js.velocities.size()) && js_idx_[i] >= 0)
                         ? js.velocities[js_idx_[i]] : 0.0f;
            obs_buf_[cfg_.obs_index.vel + i] = vel * actual_dof_vel_scale_;
        }

        if (cfg_.obs_index.action >= 0) {
            if (cfg_.skip_action_joints.empty()) {
                for (int i = 0; i < n; ++i)
                    obs_buf_[cfg_.obs_index.action + i] = 0.0f;
            } else {
                int k = 0;
                for (int i = 0; i < n; ++i) {
                    if (cfg_.skip_action_joints.count(i)) continue;
                    obs_buf_[cfg_.obs_index.action + k++] = 0.0f;
                }
            }
        }

        if (!cfg_.constant_cpg.empty() && cfg_.obs_index.cpg >= 0)
            for (size_t i = 0; i < cfg_.constant_cpg.size(); ++i)
                obs_buf_[cfg_.obs_index.cpg + (int)i] = cfg_.constant_cpg[i];

        for (auto& v : obs_buf_) v = std::clamp(v, -cfg_.obs_clip, cfg_.obs_clip);

        // Fill all history
        int obs_sz = cfg_.obs_dim;
        for (int f = 0; f < cfg_.hist_len; ++f)
            std::memcpy(obs_hist_.data() + f * obs_sz, obs_buf_.data(),
                        obs_sz * sizeof(float));

        // Synchronous inference
        auto output = run_inference_();
        if (static_cast<int>(output.size()) >= n) {
            bool valid = true;
            for (int i = 0; i < n; ++i) {
                if (!std::isfinite(output[i])) { valid = false; break; }
            }
            if (valid) {
                for (int i = 0; i < n; ++i) {
                    float a = std::clamp(output[i], -cfg_.action_clip, cfg_.action_clip);
                    float tp = a * action_scale_[i] + default_pos_[i];
                    last_target_pos_[i] = tp;
                }
                std::fill(last_action_.begin(), last_action_.end(), 0.0f);
                _policy_ready = true;
                spdlog::info("[UnifiedPolicy] reset: RL warmup applied, target[0]={}",
                             last_target_pos_[0]);
                return true;
            }
        }
        spdlog::info("[UnifiedPolicy] reset: RL warmup missed, keeping init_cmd");
        return false;
    }
}

// ── is_finished ─────────────────────────────────────
bool UnifiedPolicy::is_finished() const {
    if (cfg_.finish_mode == PolicyConfig::FINISH_NEVER) return false;
    return num_frames_ > 0 && frame_ >= num_frames_ - 1;
}
