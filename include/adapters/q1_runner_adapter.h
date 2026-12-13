#pragma once
// ─────────────────────────────────────────────────────────────
// q1_runner_adapter.h — Q1 Runner → T1 RunnerBase 适配器
// ─────────────────────────────────────────────────────────────
// 将 Q1 的 RunnerBase (基于 JointStateCache + JointCommandBuffer)
// 适配为 T1 的 mc::RunnerBase (基于 mc::JointState + PublishFn)
//
// 这是渐进式迁移的核心桥梁:
//   - T1 的 Slot/Scheduler/线程 使用 mc::RunnerBase
//   - Q1 的具体 Runner (DampingRunner 等) 仍然使用旧接口
//   - 本适配器在两者之间做转换
//
// 数据流:
//   mc::JointState → 转换为 → JointStateCache
//   Q1 Runner → 写入 → JointCommandBuffer → 提取为 → PublishFn 调用
// ─────────────────────────────────────────────────────────────

#include "entities/runner_base.h"  // mc::RunnerBase
#include "runner_base.h"           // Q1 RunnerBase
#include "joint_command_buffer.h"
#include "shared_types.h"

#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace mc {

class Q1RunnerAdapter : public RunnerBase {
public:
    explicit Q1RunnerAdapter(std::shared_ptr<::RunnerBase> q1_runner)
        : q1_runner_(std::move(q1_runner)) {}

    // ── mc::RunnerBase 接口实现 ──

    void configure(const RunnerConfigBase& /*cfg*/) override {
        // Q1 runner 通过 configure(yaml_path, config_dir) 配置
        // 此方法不用于 Q1 adapter; 配置在构造前完成
    }

    void init() override {
        q1_runner_->init();
    }

    void pre_run_once(const JointState& js, const ImuState& imu) override {
        auto [js_cache, imu_cache] = convert_sensor_data(js, imu);

        // 初始化内部 cmd_buf (首次调用时)
        if (cmd_buf_.size() == 0 && !js_cache.names.empty()) {
            cmd_buf_.init(js_cache.names);
        }

        q1_runner_->pre_run_once(js_cache, imu_cache);
    }

    void run(const JointState& js, const ImuState& imu) override {
        auto [js_cache, imu_cache] = convert_sensor_data(js, imu);

        // Q1 runner 写入内部 cmd_buf
        q1_runner_->run(js_cache, imu_cache, cmd_buf_);

        // 从 cmd_buf 提取命令, 通过 publish_fn_ 发布
        if (publish_fn_) {
            auto snapshot = cmd_buf_.snapshot();
            uint32_t count = static_cast<uint32_t>(snapshot.joints.size());

            pos_buf_.resize(count, 0.0f);
            kp_buf_.resize(count, 0.0f);
            kd_buf_.resize(count, 0.0f);
            eff_buf_.resize(count, 0.0f);

            for (uint32_t i = 0; i < count; ++i) {
                pos_buf_[i] = static_cast<float>(snapshot.joints[i].position);
                kp_buf_[i]  = static_cast<float>(snapshot.joints[i].stiffness);
                kd_buf_[i]  = static_cast<float>(snapshot.joints[i].damping);
                eff_buf_[i] = static_cast<float>(snapshot.joints[i].effort);
            }

            publish_fn_(pos_buf_.data(), kp_buf_.data(),
                        kd_buf_.data(), eff_buf_.data(), count);
        }
    }

    bool exit_check() override {
        return q1_runner_->exit_check();
    }

    void after_exit() override {
        q1_runner_->after_exit();
    }

    // ── 配置方法 (在 Scheduler 创建时调用) ──

    void configure_q1(const std::string& yaml_path, const std::string& config_dir) {
        q1_runner_->configure(yaml_path, config_dir);
    }

    void set_publish_fn(PublishFn fn) {
        publish_fn_ = std::move(fn);
    }

    // ── 访问内部 Q1 runner (高级用法) ──

    ::RunnerBase* q1_runner() { return q1_runner_.get(); }
    const ::RunnerBase* q1_runner() const { return q1_runner_.get(); }

    JointCommandBuffer& cmd_buf() { return cmd_buf_; }

private:
    std::shared_ptr<::RunnerBase> q1_runner_;
    JointCommandBuffer cmd_buf_;
    PublishFn publish_fn_;

    // 预分配缓冲区 (避免每次 run 分配)
    std::vector<float> pos_buf_;
    std::vector<float> kp_buf_;
    std::vector<float> kd_buf_;
    std::vector<float> eff_buf_;

    // ── 类型转换: mc::JointState → JointStateCache ──
    struct SensorPair {
        JointStateCache js;
        IMUStateCache imu;
    };

    SensorPair convert_sensor_data(const JointState& js, const ImuState& imu) const {
        JointStateCache js_cache;
        uint32_t count = js.count;
        js_cache.names.resize(count);
        js_cache.positions.resize(count);
        js_cache.velocities.resize(count);

        for (uint32_t i = 0; i < count; ++i) {
            js_cache.names[i] = std::string(js.name[i]);
            js_cache.positions[i] = js.position[i];
            js_cache.velocities[i] = js.velocity[i];
        }

        IMUStateCache imu_cache;
        imu_cache.quat_wxyz = {
            imu.orientation[0], imu.orientation[1],
            imu.orientation[2], imu.orientation[3]
        };
        imu_cache.angular_vel = {
            imu.angular_velocity[0], imu.angular_velocity[1],
            imu.angular_velocity[2]
        };

        return {std::move(js_cache), std::move(imu_cache)};
    }
};

}  // namespace mc
