#pragma once
#include "policy_config_types.h"
#include "inference.h"
#include "gravity_guard.h"
#include <vector>
#include <string>

// ═══════════════════════════════════════════════════════
// UnifiedPolicy: 统一 MimicPolicy / BoxingPolicy / RlPolicy
// ═══════════════════════════════════════════════════════
class UnifiedPolicy {
public:
    UnifiedPolicy() = default;
    ~UnifiedPolicy() = default;

    // ── 生命周期 ──
    void init(ONNXAsyncSession* session, const PolicyConfig& cfg);
    void load_trajectory(const std::string& csv_path);

    // ── 主接口 ──
    std::vector<float> compute(const JointStateCache& js, const IMUStateCache& imu);
    bool is_finished() const;
    int  frame() const { return frame_; }

    void reset(const std::vector<float>& init_cmd);
    bool reset(const std::vector<float>& init_cmd,
               const JointStateCache& js, const IMUStateCache& imu);

    // ── 输出访问 ──
    const std::vector<float>& last_target_pos() const { return last_target_pos_; }
    const std::vector<float>& get_kps() const { return kps_; }
    const std::vector<float>& get_kds() const { return kds_; }

    // ── GravityGuard ──
    void set_gravity_guard(GravityGuard* gg) { gravity_guard_ = gg; }
    bool gravity_guard_triggered() const { return gg_triggered_; }

    // ── RL command (public for RlRunner compatibility) ──
    float command_[3] = {0.0f, 0.0f, 0.0f};
    bool  _policy_ready = false;

    // ── Public time_step for BoxingRunner exit_check ──
    int time_step = 0;

private:
    void build_js_idx_(const JointStateCache& js);
    void build_obs_(const JointStateCache& js, const IMUStateCache& imu);
    void update_traj_reference_();
    void update_traj_lookahead_();
    std::vector<float> run_inference_();
    std::vector<float> post_process_(const std::vector<float>& raw_action);
    void clip_target_by_torque_(std::vector<float>& target,
                                const std::vector<float>& pos,
                                const std::vector<float>& vel);
    float transition_ratio_() const;
    static std::vector<float> quat_to_euler_vec(const float q[4]);

    // ── Config ──
    PolicyConfig cfg_;
    std::vector<float> kps_;
    std::vector<float> kds_;
    std::vector<float> default_pos_;
    std::vector<float> action_scale_;
    float actual_dof_vel_scale_ = 0.05f;

    // ── ONNX ──
    ONNXAsyncSession* session_ = nullptr;

    // ── GravityGuard ──
    GravityGuard* gravity_guard_ = nullptr;
    bool gg_triggered_ = false;

    // ── Joint index mapping ──
    std::vector<int> js_idx_;
    bool js_idx_ready_ = false;

    // ── Buffers ──
    std::vector<float> pos_buf_;
    std::vector<float> vel_buf_;
    std::vector<float> obs_buf_;
    std::vector<float> obs_hist_;
    std::vector<float> traj_buf_;
    std::vector<float> policy_input_;
    std::vector<float> action_buf_;
    std::vector<float> last_action_;
    std::vector<float> last_joint_cmd_;
    std::vector<float> last_target_pos_;
    std::vector<float> clipped_buf_;

    // ── CSV trajectory ──
    std::vector<std::vector<float>> cmd_data_;
    int num_frames_ = 0;

    // ── State ──
    int frame_ = 0;
    bool first_compute_ = true;
};
