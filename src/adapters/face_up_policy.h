#pragma once
#include "shared_types.h"
#include "robot_config.h"
#include "inference.h"
#include <cmath>
#include <cstring>
#include <vector>
#include <fstream>
#include <sstream>
#include <chrono>
#include <thread>
#include <spdlog/spdlog.h>

// ── 面朝上起身策略 (CSV 已从 NPZ 转换, 对标 Python FaceUpOpensourceV2Policy) ──
// NPZ → CSV 列: joint_pos(22) + joint_vel(22) + body_quat_wxyz(4) = 48 列
struct FaceUpPolicy {
    ONNXAsyncSession* _session = nullptr;
    RobotConfig _cfg;
    int  _obs_dim  = 119;  // 22+22+3+3+3+22+22+22 = 119
    int  _n = N_JOINTS;
    float _imu_roll_off  = -0.04f;  // face_up YAML
    float _imu_pitch_off = 0.0f;

    std::vector<std::vector<float>> _traj;  // [N][48]
    int  _total_frames = 0;
    int  _frame = 0;

    std::vector<float> _obs_buf;
    std::vector<float> _action_buf;
    std::vector<float> _last_action;
    std::vector<float> _last_target_pos;
    std::vector<float> _last_joint_cmd;

    std::vector<float> _pos_buf;
    std::vector<float> _vel_buf;

    std::vector<int> _js_idx;
    bool _js_idx_ok = false;

    bool load_csv(const std::string& path) {
        std::ifstream f(path);
        if (!f) return false;
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            std::vector<float> row;
            std::istringstream ss(line);
            std::string v;
            while (std::getline(ss, v, ','))
                row.push_back(std::stof(v));
            if (row.size() >= 48) {
                row.resize(48);
                _traj.push_back(std::move(row));
            }
        }
        _total_frames = _traj.size();
        spdlog::info("[FACEUP] loaded csv: {} frames={}", path, _total_frames);
        return _total_frames > 0;
    }

    bool init(ONNXAsyncSession* session, const RobotConfig& cfg) {
        _session = session;
        _cfg = cfg;
        _obs_buf.resize(_obs_dim, 0);
        _action_buf.resize(_n, 0);
        _last_action.resize(_n, 0);
        _last_target_pos.resize(_n, 0);
        _last_joint_cmd.resize(_n, 0);
        _pos_buf.resize(_n, 0);
        _vel_buf.resize(_n, 0);
        for (int i = 0; i < _n; ++i)
            _last_target_pos[i] = _last_joint_cmd[i] = _cfg.default_pos[i];
        return true;
    }

    void reset(const std::vector<float>& init_cmd) {
        _last_joint_cmd = init_cmd;
        _last_target_pos = init_cmd;
        std::fill(_last_action.begin(), _last_action.end(), 0);
        std::fill(_obs_buf.begin(), _obs_buf.end(), 0);
        _frame = 0;
    }

    // 首帧推理 reset: 用当前状态构建观测，跑一次推理
    bool reset(const std::vector<float>& init_cmd,
               const JointStateCache& js, const IMUStateCache& imu) {
        // 先用 init_cmd 保底
        _last_joint_cmd = init_cmd;
        _last_target_pos = init_cmd;
        std::fill(_last_action.begin(), _last_action.end(), 0);
        std::fill(_obs_buf.begin(), _obs_buf.end(), 0);
        _frame = 0;

        // 建立 js 索引
        build_js_idx(js);
        if (!_js_idx_ok) {
            spdlog::error("[FACEUP] reset: js_idx build failed, keeping init_cmd");
            return false;
        }

        // 提取关节 pos/vel
        for (int i = 0; i < _n; ++i) {
            _pos_buf[i] = js.positions[_js_idx[i]];
            _vel_buf[i] = js.velocities[_js_idx[i]];
        }

        // 构建观测 (复用 compute() 的逻辑)
        Quat q_imu = pitch_offset_quat(imu.quat_wxyz, _imu_roll_off, _imu_pitch_off);
        Vec3 grav = {0, 0, -1};
        Vec3 proj_grav = rotate(conj(q_imu), grav);

        // 参考轨迹第一帧
        int fr = 0;  // _frame = 0
        auto& row = _traj[fr];
        Quat ref_quat = {row[44], row[45], row[46], row[47]};
        Vec3 ref_grav = rotate(conj(ref_quat), grav);

        // 陀螺偏移
        Quat q_off = pitch_offset_quat({1,0,0,0}, _imu_roll_off, _imu_pitch_off);
        Vec3 gyro = rotate(q_off, imu.angular_vel);

        // 拼观测: motion_pos(22) + motion_vel(22) + ref_grav(3) + proj_grav(3) + gyro(3) + pos(22) + vel(22) + action(22) = 119
        auto& o = _obs_buf;
        int k = 0;
        for (int i = 0; i < _n; ++i) o[k++] = row[i];           // motion_pos
        for (int i = 0; i < _n; ++i) o[k++] = row[22 + i];      // motion_vel
        for (int i = 0; i < 3; ++i) o[k++] = ref_grav[i];
        for (int i = 0; i < 3; ++i) o[k++] = proj_grav[i];
        for (int i = 0; i < 3; ++i) o[k++] = gyro[i];
        for (int i = 0; i < _n; ++i) o[k++] = _pos_buf[i] - _cfg.default_pos[i];
        for (int i = 0; i < _n; ++i) o[k++] = _vel_buf[i];
        for (int i = 0; i < _n; ++i) o[k++] = 0.0f;  // last_action = 0
        constexpr float FU_OBS_CLIP = 100.0f, FU_ACT_CLIP = 100.0f;
        for (auto& v : o) v = std::clamp(v, -FU_OBS_CLIP, FU_OBS_CLIP);

        // 同步推理 (首帧, 对标 Python session.run())
        NamedTensor input;
        input.name = _session->input_name(0);
        input.shape = {1, (int64_t)_obs_dim};
        input.data.assign(o.begin(), o.end());
        auto output = _session->infer_sync({input});

        if (output.size() >= (size_t)_n) {
            for (int i = 0; i < _n; ++i) {
                if (!std::isfinite(output[i])) {
                    spdlog::error("[FACEUP] reset: non-finite output at [{}]", i);
                    return false;
                }
            }
            // ── 关键修复: 不覆盖 _last_joint_cmd ──
            // 保持 _last_joint_cmd = init_cmd (当前传感器位置)
            // compute() 的 20 帧混合: target = (1-ratio)*_last_joint_cmd + ratio*model_output
            // frame 0: ratio=0 → target=init_cmd (安全)
            // frame 1: ratio=0.05 → target=0.95*init_cmd+0.05*model (平滑过渡)
            // 如果覆盖为 model_output, frame 1 就会跳到一个远离当前位置的值
            std::fill(_last_action.begin(), _last_action.end(), 0);

            spdlog::info("[FACEUP] reset: first-frame inference done (warmup only), "
                      "keeping _last_joint_cmd=init_cmd (blending anchor preserved)");
            return true;
        }
        spdlog::info("[FACEUP] reset: first-frame inference missed, keeping init_cmd");
        return false;
    }

    void build_js_idx(const JointStateCache& js) {
        _js_idx.resize(_n);
        for (int i = 0; i < _n; ++i) {
            auto it = std::find(js.names.begin(), js.names.end(), _cfg.joint_names[i]);
            _js_idx[i] = (it != js.names.end()) ? (int)(it - js.names.begin()) : -1;
            if (_js_idx[i] < 0) {
                spdlog::error("[FACEUP] missing joint: {}", _cfg.joint_names[i]);
                _js_idx_ok = false;
                return;
            }
        }
        _js_idx_ok = true;
    }

    std::vector<float> compute(const JointStateCache& js,
                                const IMUStateCache& imu) {
        if (!_js_idx_ok) build_js_idx(js);
        if (!_js_idx_ok) return _last_target_pos;
        for (int i = 0; i < _n; ++i) {
            int idx = _js_idx[i];
            if (idx < 0 || idx >= static_cast<int>(js.positions.size()) || idx >= static_cast<int>(js.velocities.size())) {
                _js_idx_ok = false;
                return _last_target_pos;
            }
            _pos_buf[i] = js.positions[idx];
            _vel_buf[i] = js.velocities[idx];
        }

        // 当前重力
        Quat q_imu = pitch_offset_quat(imu.quat_wxyz, _imu_roll_off, _imu_pitch_off);
        Vec3 grav = {0, 0, -1};
        Vec3 proj_grav = rotate(conj(q_imu), grav);

        // 参考轨迹 (NPZ 已转 CSV: 22+22+4=48 列)
        int fr = std::min(_frame, _total_frames - 1);
        auto& row = _traj[fr];
        // body_quat 在列 44-47 (w,x,y,z)
        Quat ref_quat = {row[44], row[45], row[46], row[47]};
        Vec3 ref_grav = rotate(conj(ref_quat), grav);

        // 陀螺偏移
        Quat q_off = pitch_offset_quat({1,0,0,0}, _imu_roll_off, _imu_pitch_off);
        Vec3 gyro = rotate(q_off, imu.angular_vel);

        // 拼观测: motion_pos(22) + motion_vel(22) + ref_grav(3) + proj_grav(3) + gyro(3) + pos(22) + vel(22) + action(22) = 119
        auto& o = _obs_buf;
        int k = 0;
        for (int i = 0; i < _n; ++i) o[k++] = row[i];           // motion_pos
        for (int i = 0; i < _n; ++i) o[k++] = row[22 + i];      // motion_vel
        for (int i = 0; i < 3; ++i) o[k++] = ref_grav[i];
        for (int i = 0; i < 3; ++i) o[k++] = proj_grav[i];
        for (int i = 0; i < 3; ++i) o[k++] = gyro[i];
        for (int i = 0; i < _n; ++i) o[k++] = _pos_buf[i] - _cfg.default_pos[i];
        for (int i = 0; i < _n; ++i) o[k++] = _vel_buf[i];  // raw, not scaled
        for (int i = 0; i < _n; ++i) o[k++] = _last_action[i];
        constexpr float FU_OBS_CLIP = 100.0f, FU_ACT_CLIP = 100.0f;
        for (auto& v : o) v = std::clamp(v, -FU_OBS_CLIP, FU_OBS_CLIP);

        // 同步推理 (对标 Python session.run(), 消除异步延迟)
        NamedTensor input;
        input.name = _session->input_name(0);
        input.shape = {1, (int64_t)_obs_dim};
        input.data.assign(o.begin(), o.end());
        auto output = _session->infer_sync({input});
        if (output.size() < static_cast<size_t>(_n)) return _last_target_pos;
        for (int i = 0; i < _n; ++i)
            if (!std::isfinite(output[i])) return _last_target_pos;

        for (int i = 0; i < _n; ++i)
            _action_buf[i] = std::clamp(output[i], -FU_ACT_CLIP, FU_ACT_CLIP);
        _last_action = _action_buf;

        float ratio = std::min(_frame / 20.0f, 1.0f);  // 20帧=400ms平滑
        for (int i = 0; i < _n; ++i) {
            float t = _action_buf[i] * _cfg.action_scale[i] + _cfg.default_pos[i];
            _last_target_pos[i] = (1.0f - ratio) * _last_joint_cmd[i] + ratio * t;
        }

        static int dbg=0;
        if(++dbg%50==0) {
            spdlog::debug("[FACEUP] frame={}/{} ratio={:.3f}", _frame, _total_frames, ratio);
            // default_pos / action_scale / model_out / target 为加密配置值或推理中间态，不在生产日志输出
        }

        if (_frame < _total_frames - 1) _frame++;
        return _last_target_pos;
    }

    void get_command(const std::vector<std::string>& cmd_names,
                     const std::vector<float>& cur_pos,
                     const std::vector<float>& cur_vel,
                     std::vector<float>& pos_out,
                     std::vector<float>& kp_out,
                     std::vector<float>& kd_out,
                     std::vector<float>& eff_out) const {
        for (size_t i = 0; i < cmd_names.size(); ++i) {
            auto it = std::find(_cfg.joint_names.begin(), _cfg.joint_names.end(), cmd_names[i]);
            if (it != _cfg.joint_names.end()) {
                int idx = it - _cfg.joint_names.begin();
                pos_out[i] = _last_target_pos[idx];
                kp_out[i]  = _cfg.kps[idx];
                kd_out[i]  = _cfg.kds[idx];
                eff_out[i] = (_last_target_pos[idx] - cur_pos[i]) * _cfg.kps[idx] - cur_vel[i] * _cfg.kds[idx];
            } else {
                pos_out[i] = 0; kp_out[i] = 0; kd_out[i] = 5; eff_out[i] = 0;
            }
        }
    }

    bool is_finished() const { return _frame >= _total_frames - 1; }
    int  frame() const { return _frame; }
    std::vector<float>& last_target_pos_ref() { return _last_target_pos; }
};
