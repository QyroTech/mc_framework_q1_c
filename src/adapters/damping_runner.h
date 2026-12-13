#pragma once
#include "runner_base.h"
#include "robot_config.h"
#include <string>
#include <vector>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// DampingRunner: 零刚度阻尼模式 (安全/空闲)
// 对标 action_node.cpp DAMPING 模式
// 控制全部 22 关节, period = 2ms
// ═══════════════════════════════════════════════════════
class DampingRunner : public RunnerBase {
public:
    DampingRunner() = default;
    RUNNER_TYPE_HASH(DampingRunner)

    void configure(const std::string& yaml_path,
                   const std::string& /*config_dir*/) override {
        // 加载 joint_names (其余参数 DampingRunner 不需要)
        try {
            auto ycfg = YamlConfig::from_yaml(yaml_path);
            cfg_ = RobotConfig::from_yaml(ycfg);
        } catch (const std::exception& e) {
            spdlog::error("[DampingRunner] YAML load failed: {}", e.what());
        }
    }

    void init() override {
        // 无需初始化
    }

    void pre_run_once(const JointStateCache& js,
                      const IMUStateCache& /*imu*/) override {
        // 无需首帧准备
    }

    void run(const JointStateCache& js,
             const IMUStateCache& /*imu*/,
             JointCommandBuffer& cmd_buf) override {
        // 全部关节设为阻尼模式
        cmd_buf.set_all_damping(damping_);

        // 种入当前传感器位置 (安全网):
        // 防止 cmd_buf.pos_ 保持 0.0f (init 值), 在切换到 HomingRunner 时
        // 引起位置断层 (pos=0 → actual_pos, HAL 看到巨大误差 → 力矩冲击)
        if (js.names.size() > 0 && js.positions.size() >= js.names.size()) {
            cmd_buf.seed_positions(js.names, js.positions);
        }
    }

    bool exit_check() const override { return true; }
    bool enter_check() const override { return true; }
    void after_exit() override {}

    std::string name() const override { return "DampingRunner"; }

    std::vector<std::string> owned_joints() const override {
        // 控制全部关节
        return cfg_.joint_names;
    }

    // period_ms() 继承自 RunnerBase: yaml_period_ms_ (由 ActionManager 设置)
    float transition_duration() const override { return 0.0f; }

private:
    float damping_ = 5.0f;
    RobotConfig cfg_;
};


