#pragma once
#include "runner_base.h"
#include "robot_config.h"
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// HomingRunner: 立方平滑插值归零模式
// 对标 mc_framework_q1 Q1StandUpPositionRunner:
//   s = t*t*(3-2t)  立方 Hermite smoothstep (起止速度为零)
//   总时长 = first_phase_duration + duration_to_default_pos (2+3=5s)
//   增益恒定满值, 不做增益渐入, 不做力矩裁剪
//   (mc_framework_q1 的 _clip_target_by_torque 只在 mimic/RL 阶段使用)
//   按关节名匹配, 不依赖传感器顺序
// ═══════════════════════════════════════════════════════
class HomingRunner : public RunnerBase {
public:
    HomingRunner() = default;
    RUNNER_TYPE_HASH(HomingRunner)

    void configure(const std::string& yaml_path,
                   const std::string& /*config_dir*/) override {
        try {
            auto ycfg = YamlConfig::from_yaml(yaml_path);
            cfg_ = RobotConfig::from_yaml(ycfg);

            // 对标旧版: 总时长 = first_phase_duration + duration_to_default_pos
            float first_phase = ycfg.first_phase_duration > 0.0f
                              ? ycfg.first_phase_duration : 2.0f;
            float second_phase = ycfg.duration_to_default_pos > 0.0f
                               ? ycfg.duration_to_default_pos : 3.0f;
            total_duration_s_ = first_phase + second_phase;

            // Homing 使用 StandUpConfig 的强增益 (kp=80-100, kd=3.0)
            if (!ycfg.kps.empty())
                cfg_.kps = ycfg.kps;
            if (!ycfg.kds.empty())
                cfg_.kds = ycfg.kds;
            if (!ycfg.default_pos.empty())
                cfg_.default_pos = ycfg.default_pos;

            spdlog::info("[HomingRunner] configured: duration={}s ({}+{}) joints={}",
                      total_duration_s_, first_phase, second_phase,
                      cfg_.joint_names.size());
        } catch (const std::exception& e) {
            spdlog::error("[HomingRunner] YAML load failed: {}", e.what());
            total_duration_s_ = 5.0f;
        }
    }

    void init() override {}

    void pre_run_once(const JointStateCache& js,
                      const IMUStateCache& /*imu*/) override {
        // 记录起始位置和传感器关节名 (按传感器顺序)
        start_pos_ = js.positions;
        start_names_ = js.names;
        start_time_ = std::chrono::steady_clock::now();
        run_log_count_ = 0;

        spdlog::debug("[HomingRunner] pre_run_once: sensor joint count={} positions.size={}", start_names_.size(), start_pos_.size());

        // 检查所有关节位置是否为零
        bool all_zero = true;
        for (int i = 0; i < (int)start_pos_.size(); ++i) {
            if (std::abs(start_pos_[i]) > 0.001f) { all_zero = false; break; }
        }
        if (all_zero) {
            spdlog::error("[HomingRunner] ⚠ WARNING: ALL start positions are ZERO! Sensors may not be providing data.");
        }
    }

    void run(const JointStateCache& js,
             const IMUStateCache& /*imu*/,
             JointCommandBuffer& cmd_buf) override {
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - start_time_).count();
        float t = std::min(1.0f, static_cast<float>(elapsed / total_duration_s_));
        // 立方 Hermite smoothstep (对标旧版: s = t*t*(3-2t))
        // 起止速度为零, 避免突变引起抽搐
        float s = t * t * (3.0f - 2.0f * t);

        // ── 增益策略: 恒定满值 (对标 mc_framework_q1 homing) ──
        // mc_framework_q1 在 homing 阶段不做增益渐入也不做力矩裁剪。
        // 平滑性由 cubic smoothstep 位置轨迹保证 (起止速度为零)。
        // DampingRunner 已通过 seed_positions() 将传感器位置同步到 cmd_buf,
        // 消除 pos 断层, 所以 kp 直接上满值不会引起位置阶跃冲击。

        // 诊断: 前20次和每500次打印一次
        bool do_log = (run_log_count_ < 20) || (run_log_count_ % 500 == 0);
        if (do_log) {
            spdlog::info("[HomingRunner] run #{} elapsed={}s t={} s={}",
                      run_log_count_, elapsed, t, s);
        }
        ++run_log_count_;

        int matched = 0;
        for (int si = 0; si < static_cast<int>(start_names_.size()); ++si) {
            const std::string& jname = start_names_[si];

            // 在配置中查找此关节名, 获取目标位置和增益
            auto cit = std::find(cfg_.joint_names.begin(),
                                 cfg_.joint_names.end(), jname);
            if (cit == cfg_.joint_names.end()) continue;
            int ci = static_cast<int>(cit - cfg_.joint_names.begin());
            ++matched;

            float start = (si < static_cast<int>(start_pos_.size()))
                        ? start_pos_[si] : 0.0f;
            float target = cfg_.default_pos[ci];
            float kp = cfg_.kps[ci];   // 恒定满值增益
            float kd = cfg_.kds[ci];

            // smoothstep 插值: 起止速度为零
            float interp_pos = start + (target - start) * s;

            // 当前传感器数据
            float cur_pos = (si < static_cast<int>(js.positions.size()))
                          ? js.positions[si] : 0.0f;
            float cur_vel = (si < static_cast<int>(js.velocities.size()))
                          ? js.velocities[si] : 0.0f;

            // 诊断: 仅打印运行计数 (不泄露 kp/kd 增益)
            if (do_log) {
                spdlog::debug("[HomingRunner] run #{} elapsed={}s t={} s={} matched={}/{}",
                          run_log_count_, elapsed, t, s, matched, start_names_.size());
            }

            // PD 前馈力矩 (对标 mc_framework_q1: effort = (target - pos) * kp - vel * kd)
            // HAL 硬件以 effort 为主控制力矩, 不是叠加在 impedance 上的
            float effort = (interp_pos - cur_pos) * kp - cur_vel * kd;

            // 按名字写入命令缓冲区 (内部做名字→索引映射)
            cmd_buf.write(jname, interp_pos, kp, kd, 0.0f, effort);
        }

        // matched count 已在上方 do_log 块中打印
    }

    bool exit_check() const override {
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - start_time_).count();
        return elapsed >= total_duration_s_;
    }

    bool enter_check() const override { return true; }
    void after_exit() override {}

    std::string name() const override { return "HomingRunner"; }

    std::vector<std::string> owned_joints() const override {
        return cfg_.joint_names;
    }

    // period_ms() 继承自 RunnerBase: yaml_period_ms_ (由 ActionManager 设置)
    float transition_duration() const override { return 0.0f; }

private:
    float total_duration_s_ = 5.0f;  // first_phase + second_phase
    RobotConfig cfg_;
    std::vector<float> start_pos_;
    std::vector<std::string> start_names_;  // 传感器关节名 (捕获于 pre_run_once)
    std::chrono::steady_clock::time_point start_time_;
    int run_log_count_ = 0;  // 用于控制日志输出频率
};


