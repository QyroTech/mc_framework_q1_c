#pragma once
#include "runner_base.h"
#include "robot_config.h"
#include <string>
#include <vector>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// ZeroTorqueRunner: 真正零力矩模式 (kp=0, kd=0, eff=0)
// 序列播放完毕后的最终状态: 关节完全自由, 无任何主动控制
// ═══════════════════════════════════════════════════════
class ZeroTorqueRunner : public RunnerBase {
public:
    ZeroTorqueRunner() = default;
    RUNNER_TYPE_HASH(ZeroTorqueRunner)

    void configure(const std::string& yaml_path,
                   const std::string& /*config_dir*/) override {
        try {
            auto ycfg = YamlConfig::from_yaml(yaml_path);
            cfg_ = RobotConfig::from_yaml(ycfg);
        } catch (const std::exception& e) {
            spdlog::error("[ZeroTorqueRunner] YAML load failed: {}", e.what());
        }
    }

    void init() override {}

    void pre_run_once(const JointStateCache& js,
                      const IMUStateCache& /*imu*/) override {
        spdlog::info("[ZeroTorqueRunner] entering zero-torque mode");
    }

    void run(const JointStateCache& js,
             const IMUStateCache& /*imu*/,
             JointCommandBuffer& cmd_buf) override {
        // 全部关节设为零力矩: kp=0, kd=0, vel=0, eff=0
        cmd_buf.set_all_zero_torque();

        // 种入当前传感器位置 (安全网):
        // 防止 cmd_buf.pos_ 保持旧值, 万一被切换回有刚度的 runner 时
        // 引起位置断层
        if (js.names.size() > 0 && js.positions.size() >= js.names.size()) {
            cmd_buf.seed_positions(js.names, js.positions);
        }
    }

    bool exit_check() const override { return true; }
    bool enter_check() const override { return true; }
    void after_exit() override {}

    std::string name() const override { return "ZeroTorqueRunner"; }

    std::vector<std::string> owned_joints() const override {
        return cfg_.joint_names;
    }

    float transition_duration() const override { return 0.0f; }

private:
    RobotConfig cfg_;
};


