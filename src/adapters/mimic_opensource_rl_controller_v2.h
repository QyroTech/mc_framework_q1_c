#pragma once
#include "strategy_runner_base.h"
#include "posture.h"
#include "inference.h"
#include "cnpy.h"
#include <memory>
#include <spdlog/spdlog.h>
#include <cmath>
#include <fstream>
#include <sstream>
#include <algorithm>

// ═══════════════════════════════════════════════════════
// MimicOpensourceV2RLController: 对标 everyweek_build_tag 的
// mimic_opensource_rl_controller_v2.cc
// 所有推理逻辑内联在 compute lambda 中，无独立 Policy 层
// 支持 face-up 起身和躺下两个动作
// ═══════════════════════════════════════════════════════
class MimicOpensourceV2RLController : public StrategyRunnerBase {
public:
    // ── 常量 ──
    static constexpr int OBS_DIM = 119;  // 22+22+3+3+3+22+22+22 = 119
    static constexpr int N_JOINTS = 22;
    static constexpr int TRAJECTORY_COLS = 48;  // 22+22+4 = 48 (pos+vel+quat)

    MimicOpensourceV2RLController() = default;
    RUNNER_TYPE_HASH(MimicOpensourceV2RLController)

    std::string name() const override { return "MimicOpensourceV2RLController"; }

    bool exit_check() const override {
        if (!policy_ready_) return true;
        return frame_ >= total_frames_ - 1;
    }

    bool enter_check() const override {
        return true;  // 延迟到 pre_run_once 创建
    }

protected:
    // ── 从 YAML 读取公共参数, 从 RunnerBase 继承字段读取动作专属路径 ──
    void configure_impl(const std::string& /*yaml_path*/,
                        const std::string& /*yaml_dir*/) override {
        // 1. StrategyRunnerBase::configure() 已调用 RobotConfig::from_yaml
        //    将 BaseConfig.seq → joint_names, StandUpConfig.default_pos/kps/kds → cfg_
        //    StandUpConfig.mimic.face_up.* → YamlConfig.face_up (标量参数)

        spdlog::info("[MimicV2] configure_impl: action_name={}, motion_name={}, model={}, traj={}",
                     action_name_.empty() ? "<not set>" : action_name_,
                     motion_name_, model_path_, trajectory_path_);

        // 2. 验证 motion 参数 (由 ActionManager 从 action_setting.yaml 注入到 RunnerBase)
        if (model_path_.empty() || trajectory_path_.empty()) {
            spdlog::error("[MimicV2] missing model_path or trajectory_path for action '{}'",
                          action_name_);
            return;
        }

        spdlog::info("[MimicV2] motion config: motion={} model={} traj={}",
                     motion_name_, model_path_, trajectory_path_);

        // 3. 可选覆盖 transition_window_duration / trajectory_dt (从 YAML 读取)
        //    这些值在 StandUpConfig.mimic.face_up 下，已通过 YamlConfig 解析
        //    这里直接从文件再读一次，避免修改 YamlConfig 接口
        ryml::Tree tree;
        try { tree = load_yaml_tree(cfg_path_); }
        catch (const std::exception& e) {
            spdlog::error("[MimicV2] cannot open: {}", e.what());
            return;
        }
        auto root = tree.rootref();

        auto su = get_node(root, "StandUpConfig");
        if (su.readable()) {
            auto mimic_node = get_node(su, "mimic");
            if (mimic_node.readable()) {
                auto fu = get_node(mimic_node, "face_up");
                if (fu.readable()) {
                    transition_window_duration_ =
                        yaml_float(get_node(fu, "transition_window_duration"),
                                   transition_window_duration_);
                    trajectory_dt_ =
                        yaml_float(get_node(fu, "dt"), trajectory_dt_);
                }
            }
        }

        spdlog::info("[MimicV2] cfg loaded: joints={} kps={} action_scale={}",
                     cfg_.joint_names.size(), cfg_.kps.size(), cfg_.action_scale.size());
    }

    // ── 预加载 ONNX session ──
    void init_impl() override {
        if (!model_path_.empty()) {
            spdlog::info("[MimicV2] preloading ONNX...");
            session_ = std::make_unique<ONNXAsyncSession>(model_path_);
        }
    }

    // ── 构建 stub adapter (pre_run_once_impl 中替换为真实策略) ──
    PolicyAdapter build_adapter() override {
        PolicyAdapter a;
        a.compute = [](const JointStateCache&, const IMUStateCache&) {};
        a.target_pos = [this]() -> const std::vector<float>& { return cfg_.default_pos; };
        a.get_kps = [this]() -> const std::vector<float>& { return cfg_.kps; };
        a.get_kds = [this]() -> const std::vector<float>& { return cfg_.kds; };
        a.is_finished = [this]() { return frame_ >= total_frames_ - 1; };
        a.reset = [](const std::vector<float>&) {};
        a.reset_with_warmup = [](const std::vector<float>&, const JointStateCache&, const IMUStateCache&) {
            return true;
        };
        a.is_ready = [this]() { return policy_ready_; };
        return a;
    }

    // ── pre_run_once: 加载轨迹 → 首帧推理 → 替换 adapter ──
    void pre_run_once_impl(const JointStateCache& js,
                           const IMUStateCache& imu) override {
        // Debug: 输出关节序列信息
        spdlog::info("[MimicV2] === Joint Sequence Debug ===");
        spdlog::info("[MimicV2] cfg_.joint_names ({}): {}",
                     cfg_.joint_names.size(),
                     [&]() {
                         std::string s;
                         for (size_t i = 0; i < cfg_.joint_names.size(); ++i) {
                             s += cfg_.joint_names[i];
                             if (i + 1 < cfg_.joint_names.size()) s += ", ";
                         }
                         return s;
                     }());

        spdlog::info("[MimicV2] pre_target_pos_ ({}): {}",
                     pre_target_pos_.size(),
                     [&]() {
                         std::string s;
                         for (size_t i = 0; i < std::min(pre_target_pos_.size(), size_t(22)); ++i) {
                             s += fmt::format("{:.3f}", pre_target_pos_[i]);
                             if (i + 1 < std::min(pre_target_pos_.size(), size_t(22))) s += ", ";
                         }
                         return s;
                     }());

        spdlog::info("[MimicV2] cfg_.default_pos ({}): {}",
                     cfg_.default_pos.size(),
                     [&]() {
                         std::string s;
                         for (size_t i = 0; i < std::min(cfg_.default_pos.size(), size_t(22)); ++i) {
                             s += fmt::format("{:.3f}", cfg_.default_pos[i]);
                             if (i + 1 < std::min(cfg_.default_pos.size(), size_t(22))) s += ", ";
                         }
                         return s;
                     }());

        // 1. 加载轨迹 NPZ
        if (!load_trajectory(trajectory_path_)) {
            spdlog::error("[MimicV2] failed to load trajectory: {}", trajectory_path_);
            return;
        }

        // 1.5 计算 transition_frames_ = transition_window_duration / trajectory_dt
        // trajectory_dt 从 YAML 读取 (通常 0.02s = 50Hz)
        transition_frames_ = static_cast<int>(std::round(transition_window_duration_ / trajectory_dt_));
        if (transition_frames_ < 1) transition_frames_ = 1;
        spdlog::info("[MimicV2] transition_window_duration={}s trajectory_dt={}s -> transition_frames={}",
                     transition_window_duration_, trajectory_dt_, transition_frames_);

        // 2. 自动构建 NPZ→config 关节映射 (通过首帧值对比)
        build_joint_mapping();

        // Debug: 输出 NPZ vs Config 关节序列对比
        spdlog::info("[MimicV2] === NPZ vs Config Joint Sequence ===");
        if (!trajectory_.empty()) {
            auto& frame0 = trajectory_[0];
            std::string npz_pos_str;
            for (int i = 0; i < N_JOINTS; ++i) {
                npz_pos_str += fmt::format("{:.3f}", frame0[i]);
                if (i + 1 < N_JOINTS) npz_pos_str += ", ";
            }
            spdlog::info("[MimicV2] NPZ raw frame[0] pos:  [{}]", npz_pos_str);

            if (!mapping_.empty()) {
                std::string reordered_str;
                for (int i = 0; i < N_JOINTS; ++i) {
                    reordered_str += fmt::format("{:.3f}", frame0[mapping_[i]]);
                    if (i + 1 < N_JOINTS) reordered_str += ", ";
                }
                spdlog::info("[MimicV2] Reordered (mapped)  pos: [{}]", reordered_str);
                spdlog::info("[MimicV2] mapping_array_: [{}]",
                    [&]() {
                        std::string s;
                        for (size_t i = 0; i < mapping_.size(); ++i) {
                            s += std::to_string(mapping_[i]);
                            if (i + 1 < mapping_.size()) s += ", ";
                        }
                        return s;
                    }());
            } else {
                spdlog::info("[MimicV2] mapping_array_ is empty, using NPZ order directly");
            }

            std::string cfg_str;
            for (int i = 0; i < N_JOINTS; ++i) {
                cfg_str += fmt::format("{:.3f}", cfg_.default_pos[i]);
                if (i + 1 < N_JOINTS) cfg_str += ", ";
            }
            spdlog::info("[MimicV2] Config default_pos:  [{}]", cfg_str);
        }

        if (!session_) {
            spdlog::error("[MimicV2] missing ONNX session");
            return;
        }

        // 2. 初始化缓冲区
        obs_buf_.resize(OBS_DIM, 0.0f);
        action_buf_.resize(N_JOINTS, 0.0f);
        last_action_.resize(N_JOINTS, 0.0f);
        pos_buf_.resize(N_JOINTS, 0.0f);
        vel_buf_.resize(N_JOINTS, 0.0f);
        last_target_pos_ = pre_target_pos_;

        // 3. 建立关节索引
        build_js_idx(js);
        if (!js_idx_ok_) {
            spdlog::error("[MimicV2] js_idx build failed");
            return;
        }

        // 4. 提取当前关节状态
        for (int i = 0; i < N_JOINTS; ++i) {
            pos_buf_[i] = js.positions[js_idx_[i]];
            vel_buf_[i] = js.velocities[js_idx_[i]];
        }

        // 5. Bumpless transfer: 初始化 last_joint_cmd_ 为 PD 等效位置
        // 参考实现: position = (effort + velocity * kd) / kp + current_position
        // 简化版 (假设 effort ≈ 0): position = velocity * kd / kp + current_position
        // 这确保从 Damping/Homing 切换时过渡平滑
        last_joint_cmd_.resize(N_JOINTS, 0.0f);
        for (int i = 0; i < N_JOINTS; ++i) {
            float kp = cfg_.kps[i];
            float kd = cfg_.kds[i];
            if (kp > 0.0f) {
                last_joint_cmd_[i] = vel_buf_[i] * kd / kp + pos_buf_[i];
            } else {
                last_joint_cmd_[i] = pos_buf_[i];
            }
        }
        spdlog::debug("[MimicV2] bumpless transfer: last_joint_cmd_ initialized from (vel*kd/kp + pos)");

        // 5. 首帧推理 (warmup only, 保持 last_joint_cmd_ = pre_target_pos_)
        frame_ = 0;
        build_observation(pos_buf_, vel_buf_, imu, frame_);

        NamedTensor input;
        input.name = session_->input_name(0);
        input.shape = {1, (int64_t)OBS_DIM};
        input.data.assign(obs_buf_.begin(), obs_buf_.end());
        auto output = session_->infer_sync({input});

        if (output.size() >= (size_t)N_JOINTS) {
            for (int i = 0; i < N_JOINTS; ++i) {
                if (!std::isfinite(output[i])) {
                    spdlog::error("[MimicV2] reset: non-finite output at [{}]", i);
                    return;
                }
            }
            std::fill(last_action_.begin(), last_action_.end(), 0.0f);
            spdlog::info("[MimicV2] first-frame inference done (warmup)");
        } else {
            spdlog::warn("[MimicV2] first-frame inference missed, keeping init_cmd");
        }

        policy_ready_ = true;

        // 6. 替换 stub adapter 为真实策略
        adapter_ = build_real_adapter_();

        // 7. 初始化插值起点
        prev_interp_ = adapter_.target_pos();
    }

    // ── after_exit: 清理状态 (保留 session) ──
    void after_exit_impl() override {
        policy_ready_ = false;
        frame_ = 0;
    }

    // ── session 保留 ──
    bool session_lifecycle() const override { return true; }

    // ── 100Hz→500Hz 插值 ──
    bool use_interpolation() const override { return true; }

    float get_transition_duration() const override { return 0.0f; }

    // 推理频率: 50Hz (500Hz / 10)
    int get_policy_update_interval() const override { return 10; }

private:
    // ── 加载轨迹 NPZ (joint_pos, joint_vel, body_quat_w) ──
    bool load_trajectory(const std::string& path) {
        try {
            auto pos_arr = cnpy::npz_load(path, "joint_pos");
            auto quat_arr = cnpy::npz_load(path, "body_quat_w");

            size_t n_frames = pos_arr.shape[0];
            size_t n_joints = pos_arr.shape[1];

            trajectory_.clear();
            trajectory_.resize(n_frames, std::vector<float>(TRAJECTORY_COLS, 0.0f));

            float* pos_data = pos_arr.data<float>();
            float* quat_data = quat_arr.data<float>();

            // joint_vel: NPZ 中可能没有 joint_vel 数组，需要从 joint_pos 差分计算
            bool has_vel = false;
            cnpy::NpyArray vel_arr;
            float* vel_data = nullptr;
            try {
                vel_arr = cnpy::npz_load(path, "joint_vel");
                if (vel_arr.shape.size() >= 2 && vel_arr.shape[0] == n_frames) {
                    has_vel = true;
                    vel_data = vel_arr.data<float>();
                    spdlog::info("[MimicV2] NPZ joint_vel found: shape=({}, {})", vel_arr.shape[0], vel_arr.shape[1]);
                }
            } catch (...) {
                has_vel = false;
                spdlog::info("[MimicV2] NPZ joint_vel not found, will compute from joint_pos differences");
            }

            // body_quat_w: 验证 shape 并计算 stride
            // 参考实现假设 shape 为 (N, 4)，但实际 NPZ 可能为 (N, 26, 4)
            size_t quat_stride = 0;
            if (quat_arr.shape.size() == 2) {
                // shape = (N, 4)
                quat_stride = quat_arr.shape[1];  // 4
                spdlog::info("[MimicV2] NPZ body_quat_w shape=({},{}), stride={}",
                           quat_arr.shape[0], quat_arr.shape[1], quat_stride);
            } else if (quat_arr.shape.size() == 3) {
                // shape = (N, 26, 4) — 取 root body index 0
                quat_stride = quat_arr.shape[1] * quat_arr.shape[2];  // 26 * 4 = 104
                spdlog::info("[MimicV2] NPZ body_quat_w shape=({},{},{}), stride={}",
                           quat_arr.shape[0], quat_arr.shape[1], quat_arr.shape[2], quat_stride);
            } else {
                spdlog::error("[MimicV2] NPZ body_quat_w unexpected shape dimensions: {}", quat_arr.shape.size());
                return false;
            }

            // Debug: 打印前3帧的四元数原始值，验证数据是否变化
            int n_dbg = std::min((size_t)3, n_frames);
            for (size_t i = 0; i < n_dbg; ++i) {
                size_t q_off = i * quat_stride;
                spdlog::info("[MimicV2] NPZ frame[{}] raw quat (offset {}) = [{:.4f}, {:.4f}, {:.4f}, {:.4f}]",
                           i, q_off, quat_data[q_off], quat_data[q_off+1], quat_data[q_off+2], quat_data[q_off+3]);
            }

            for (size_t i = 0; i < n_frames; ++i) {
                // joint_pos[22]
                for (size_t j = 0; j < n_joints && j < N_JOINTS; ++j) {
                    trajectory_[i][j] = pos_data[i * n_joints + j];
                }
                // joint_vel[22]
                if (has_vel && vel_data != nullptr) {
                    for (size_t j = 0; j < n_joints && j < N_JOINTS; ++j) {
                        trajectory_[i][N_JOINTS + j] = vel_data[i * n_joints + j];
                    }
                } else {
                    // 从 joint_pos 差分计算速度
                    if (i == 0) {
                        // 第一帧速度为 0
                        for (size_t j = 0; j < n_joints && j < N_JOINTS; ++j) {
                            trajectory_[i][N_JOINTS + j] = 0.0f;
                        }
                    } else {
                        // 差分: (pos[i] - pos[i-1]) / dt
                        float inv_dt = 1.0f / trajectory_dt_;
                        for (size_t j = 0; j < n_joints && j < N_JOINTS; ++j) {
                            trajectory_[i][N_JOINTS + j] = (pos_data[i * n_joints + j] - pos_data[(i-1) * n_joints + j]) * inv_dt;
                        }
                    }
                }
                // body_quat_w[root, 4] = wxyz
                size_t q_off = i * quat_stride;
                trajectory_[i][44] = quat_data[q_off + 0];  // w
                trajectory_[i][45] = quat_data[q_off + 1];  // x
                trajectory_[i][46] = quat_data[q_off + 2];  // y
                trajectory_[i][47] = quat_data[q_off + 3];  // z
            }

            // Debug: 验证前3帧的 motion_vel 是否变化
            int n_vdbg = std::min(3, (int)n_frames);
            for (int i = 0; i < n_vdbg; ++i) {
                spdlog::info("[MimicV2] NPZ frame[{}] motion_vel[:5] = [{:.4f}, {:.4f}, {:.4f}, {:.4f}, {:.4f}]",
                           i, trajectory_[i][22], trajectory_[i][23], trajectory_[i][24], trajectory_[i][25], trajectory_[i][26]);
            }

            total_frames_ = (int)n_frames;
            spdlog::info("[MimicV2] loaded NPZ trajectory: {} frames, {} joints", n_frames, n_joints);
            return total_frames_ > 0;
        } catch (const std::exception& e) {
            spdlog::error("[MimicV2] NPZ load failed: {}", e.what());
            return false;
        }
    }

    // ── 构建关节索引 ──
    void build_js_idx(const JointStateCache& js) {
        js_idx_.resize(N_JOINTS);
        for (int i = 0; i < N_JOINTS; ++i) {
            auto it = std::find(js.names.begin(), js.names.end(), cfg_.joint_names[i]);
            js_idx_[i] = (it != js.names.end()) ? (int)(it - js.names.begin()) : -1;
            if (js_idx_[i] < 0) {
                spdlog::error("[MimicV2] missing joint: {}", cfg_.joint_names[i]);
                js_idx_ok_ = false;
                return;
            }
        }
        js_idx_ok_ = true;
    }

    // ── 构建 NPZ→config 关节映射 ──
    // NPZ 和 config 使用相同的关节顺序 (与旧 FaceUpPolicy CSV 一致)
    // mapping_ 保持空 → build_observation 中直接用 NPZ 原始列索引
    void build_joint_mapping() {
        mapping_.clear();  // 空 = 不重排序, 直接用 NPZ 原始顺序
        spdlog::info("[MimicV2] build_joint_mapping: NPZ and config share the same joint order "
                     "(no reordering needed, mapping_ empty → direct NPZ indexing)");
    }

    // ── 构建观测向量 (119-dim) ──
    // 与参考实现 .cc:327 完全一致的拼接顺序:
    // motion_pos(22) + motion_vel(22) + ref_gravity(3) + gravity(3)
    // + imu_omega(3) + dof_pos(22) + dof_vel(22) + actions(22) = 119
    void build_observation(const std::vector<float>& pos,
                           const std::vector<float>& vel,
                           const IMUStateCache& imu,
                           int frame) {
        // 投影重力: 用真实 IMU 四元数 + offset
        Quat q_imu = pitch_offset_quat(imu.quat_wxyz, cfg_.imu_roll_offset, cfg_.imu_pitch_offset);
        Vec3 grav_world = {0, 0, -1};
        Vec3 proj_grav = rotate(conj(q_imu), grav_world);

        // 陀螺仪: 只用 offset 四元数 (不含 IMU 姿态), 旋转原始角速度
        Quat q_off = pitch_offset_quat({1, 0, 0, 0}, cfg_.imu_roll_offset, cfg_.imu_pitch_offset);
        Vec3 gyro = rotate(q_off, imu.angular_vel);

        // 应用角速度缩放 (与参考实现一致)
        for (int i = 0; i < 3; ++i) {
            gyro[i] *= cfg_.ang_vel_scale;
        }

        // 参考轨迹重力
        // NPZ body_quat_w 存储为 wxyz (与参考实现 Eigen::Quaternionf(w,x,y,z) 一致)
        int fr = std::min(frame, total_frames_ - 1);
        auto& row = trajectory_[fr];
        Quat ref_quat = {row[44], row[45], row[46], row[47]};  // wxyz
        Vec3 ref_grav = rotate(conj(ref_quat), grav_world);

        // 坐标系对齐: NPZ 训练数据可能使用不同的 body frame 约定
        // 如果 ref_grav.x 与 proj_grav.x 符号相反，说明 X 轴方向相反
        // 这里先输出诊断信息，首次运行后可根据实际情况调整
        if (frame < 3) {
            spdlog::info("[MimicV2] frame[{}] ref_quat(wxyz)=[{:.4f},{:.4f},{:.4f},{:.4f}] ref_grav=[{:.4f},{:.4f},{:.4f}] proj_grav=[{:.4f},{:.4f},{:.4f}]",
                       frame, ref_quat[0], ref_quat[1], ref_quat[2], ref_quat[3],
                       ref_grav[0], ref_grav[1], ref_grav[2],
                       proj_grav[0], proj_grav[1], proj_grav[2]);
        }
        
        // 拼观测 (与参考实现 .cc:327 完全一致)
        auto& o = obs_buf_;
        int k = 0;
        // motion_pos(22): NPZ→config reordering if mapping_ available
        for (int i = 0; i < N_JOINTS; ++i) {
            int npz_idx = (!mapping_.empty() && i < (int)mapping_.size()) ? mapping_[i] : i;
            o[k++] = row[npz_idx];
        }
        // motion_vel(22): NPZ→config reordering
        for (int i = 0; i < N_JOINTS; ++i) {
            int npz_idx = (!mapping_.empty() && i < (int)mapping_.size()) ? mapping_[i] : i;
            o[k++] = row[22 + npz_idx];
        }
        // ref_gravity(3): 参考轨迹四元数算出的重力方向
        for (int i = 0; i < 3; ++i) o[k++] = ref_grav[i];
        // gravity(3): IMU四元数算出的投影重力
        for (int i = 0; i < 3; ++i) o[k++] = proj_grav[i];
        // imu_omega(3): 本体角速度
        for (int i = 0; i < 3; ++i) o[k++] = gyro[i];
        // dof_pos(22): 关节位置误差
        for (int i = 0; i < N_JOINTS; ++i) o[k++] = pos[i] - cfg_.default_pos[i];
        // dof_vel(22): 关节速度 (与参考实现一致，不缩放)
        for (int i = 0; i < N_JOINTS; ++i) o[k++] = vel[i];
        // actions(22): 上一拍动作
        for (int i = 0; i < N_JOINTS; ++i) o[k++] = last_action_[i];
        // 总计 = 22+22+3+3+3+22+22+22 = 119

        // Clip
        for (int i = 0; i < OBS_DIM; ++i) o[i] = std::clamp(o[i], -cfg_.obs_clip, cfg_.obs_clip);
    }

    // ── 构建真实 adapter (内联推理逻辑) ──
    PolicyAdapter build_real_adapter_() {
        PolicyAdapter a;

        // ── compute: 内联推理 ──
        a.compute = [this](const JointStateCache& js, const IMUStateCache& imu) {
            if (!js_idx_ok_) build_js_idx(js);
            if (!js_idx_ok_) return;

            // 提取关节状态
            for (int i = 0; i < N_JOINTS; ++i) {
                int idx = js_idx_[i];
                if (idx < 0 || idx >= (int)js.positions.size()) {
                    js_idx_ok_ = false;
                    return;
                }
                pos_buf_[i] = js.positions[idx];
                vel_buf_[i] = js.velocities[idx];
            }

            // 构建观测
            build_observation(pos_buf_, vel_buf_, imu, frame_);

            // ── 观测值详细打印 (调试用) ──
            // bool do_obs_log = (frame_ < 3) || (frame_ % 100 == 0) || (frame_ >= total_frames_ - 3);
            // if (do_obs_log) {
            //     auto& o = obs_buf_;
            //     int k = 0;
            //     spdlog::info("[MimicV2] === OBS frame={}/{} ===", frame_, total_frames_);

            //     // motion_pos(22)
            //     std::string s;
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", o[k++]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] motion_pos[0:22] = [{}]", s);

            //     // motion_vel(22)
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", o[k++]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] motion_vel[22:44] = [{}]", s);

            //     // ref_gravity(3)
            //     spdlog::info("[MimicV2] ref_gravity[44:47] = [{:.6f}, {:.6f}, {:.6f}]",
            //                  o[k], o[k+1], o[k+2]); k += 3;

            //     // gravity(3)
            //     spdlog::info("[MimicV2] gravity[47:50] = [{:.6f}, {:.6f}, {:.6f}]",
            //                  o[k], o[k+1], o[k+2]); k += 3;

            //     // imu_omega(3)
            //     spdlog::info("[MimicV2] imu_omega[50:53] = [{:.6f}, {:.6f}, {:.6f}]",
            //                  o[k], o[k+1], o[k+2]); k += 3;

            //     // dof_pos(22)
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", o[k++]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] dof_pos[53:75] = [{}]", s);

            //     // dof_vel(22)
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", o[k++]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] dof_vel[75:97] = [{}]", s);

            //     // actions(22)
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", o[k++]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] actions[97:119] = [{}]", s);

            //     // 打印 raw pos/vel 原始值，便于对比 dof_pos = pos - default_pos
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", pos_buf_[i]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] raw_pos = [{}]", s);

            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", vel_buf_[i]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] raw_vel = [{}]", s);

            //     // default_pos
            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f}", cfg_.default_pos[i]);
            //         if (i < N_JOINTS - 1) s += ",";
            //     }
            //     spdlog::info("[MimicV2] default_pos = [{}]", s);
            // }

            // 同步推理
            NamedTensor input;
            input.name = session_->input_name(0);
            input.shape = {1, (int64_t)OBS_DIM};
            input.data.assign(obs_buf_.begin(), obs_buf_.end());
            auto output = session_->infer_sync({input});

            if ((int)output.size() < N_JOINTS) {
                spdlog::error("[MimicV2] inference output size {} < {}", output.size(), N_JOINTS);
                return;
            }
            for (int i = 0; i < N_JOINTS; ++i) {
                if (!std::isfinite(output[i])) {
                    spdlog::error("[MimicV2] non-finite output at [{}]: {}", i, output[i]);
                    return;
                }
            }

            // Clip action
            for (int i = 0; i < N_JOINTS; ++i) {
                action_buf_[i] = std::clamp(output[i], -cfg_.action_clip, cfg_.action_clip);
            }
            last_action_ = action_buf_;

            // Transition Window 混合
            float ratio = std::min(frame_ / (float)transition_frames_, 1.0f);
            for (int i = 0; i < N_JOINTS; ++i) {
                float model_target = action_buf_[i] * cfg_.action_scale[i] + cfg_.default_pos[i];
                last_target_pos_[i] = (1.0f - ratio) * last_joint_cmd_[i] + ratio * model_target;
            }

            // Debug log: 推理输出 + 混合结果
            // if (do_obs_log) {
            //     std::string s;
            //     for (int i = 0; i < N_JOINTS; ++i) { s += fmt::format("{:.4f} ", action_buf_[i]); }
            //     spdlog::info("[MimicV2] model_output = [{}]", s);

            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) {
            //         s += fmt::format("{:.4f} ", action_buf_[i] * cfg_.action_scale[i] + cfg_.default_pos[i]);
            //     }
            //     spdlog::info("[MimicV2] model_target (act*scale+def) = [{}]", s);

            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) { s += fmt::format("{:.4f} ", last_joint_cmd_[i]); }
            //     spdlog::info("[MimicV2] last_joint_cmd = [{}]", s);

            //     s.clear();
            //     for (int i = 0; i < N_JOINTS; ++i) { s += fmt::format("{:.4f} ", last_target_pos_[i]); }
            //     spdlog::info("[MimicV2] final_target (ratio={:.3f}) = [{}]", ratio, s);
            // }

            // 推进帧: 50Hz 推理, 轨迹 dt=0.02s (50Hz), 每 tick +1 帧
            frame_ = std::min(frame_ + 1, total_frames_ - 1);
        };

        a.target_pos = [this]() -> const std::vector<float>& { return last_target_pos_; };
        a.get_kps = [this]() -> const std::vector<float>& { return cfg_.kps; };
        a.get_kds = [this]() -> const std::vector<float>& { return cfg_.kds; };
        a.is_finished = [this]() { return frame_ >= total_frames_ - 1; };
        a.reset = [this](const std::vector<float>& cmd) {
            last_joint_cmd_ = cmd;
            last_target_pos_ = cmd;
            std::fill(last_action_.begin(), last_action_.end(), 0.0f);
            std::fill(obs_buf_.begin(), obs_buf_.end(), 0.0f);
            frame_ = 0;
        };
        a.reset_with_warmup = [this](const std::vector<float>& cmd,
                                      const JointStateCache& js,
                                      const IMUStateCache& imu) {
            last_joint_cmd_ = cmd;
            last_target_pos_ = cmd;
            std::fill(last_action_.begin(), last_action_.end(), 0.0f);
            frame_ = 0;
            // 首帧推理
            for (int i = 0; i < N_JOINTS; ++i) {
                pos_buf_[i] = js.positions[js_idx_[i]];
                vel_buf_[i] = js.velocities[js_idx_[i]];
            }
            build_observation(pos_buf_, vel_buf_, imu, 0);
            NamedTensor input;
            input.name = session_->input_name(0);
            input.shape = {1, (int64_t)OBS_DIM};
            input.data.assign(obs_buf_.begin(), obs_buf_.end());
            auto output = session_->infer_sync({input});
            if ((int)output.size() >= N_JOINTS) {
                for (int i = 0; i < N_JOINTS; ++i) {
                    if (!std::isfinite(output[i])) return false;
                }
                std::fill(last_action_.begin(), last_action_.end(), 0.0f);
                return true;
            }
            return false;
        };

        return a;
    }

    // ── 从 YAML 节点解析相对路径 ──
    std::string resolve_path_(ryml::ConstNodeRef parent, const char* key) {
        auto node = get_node(parent, key);
        if (!node.readable()) return {};
        auto p = yaml_str(node);
        if (!p.empty() && p[0] != '/')
            p = yaml_dir_ + "/" + p;
        return p;
    }

    // ── 状态变量 ──
    // ONNX session (预加载，不随 after_exit 销毁)
    std::unique_ptr<ONNXAsyncSession> session_;

    // 轨迹数据
    std::vector<std::vector<float>> trajectory_;  // [N][48]
    int total_frames_ = 0;
    float frame_cursor_ = 0.0f;   // 浮点帧游标 (按轨迹 dt 推进)
    int frame_ = 0;               // 当前整数帧 (用于观测和日志)
    float trajectory_dt_ = 0.02f; // 轨迹采样间隔 (秒)

    // 缓冲区
    std::vector<float> obs_buf_;
    std::vector<float> action_buf_;
    std::vector<float> last_action_;
    std::vector<float> last_target_pos_;
    std::vector<float> last_joint_cmd_;
    std::vector<float> pos_buf_;
    std::vector<float> vel_buf_;

    // 关节索引
    std::vector<int> js_idx_;
    bool js_idx_ok_ = false;

    // NPZ → config 关节重排序映射 (mapping_[config_idx] = NPZ column)
    std::vector<int> mapping_;
    // Debug: 首帧原始 NPZ 值 (重排序前)
    std::vector<float> dbg_orig_pos_;
    std::vector<float> dbg_orig_vel_;

    bool policy_ready_ = false;

    // Transition window
    float transition_window_duration_ = 0.4f;
    int transition_frames_ = 40;  // 0.4s / 0.01s(100Hz) = 40, computed at init
};


