#pragma once
// ─────────────────────────────────────────────────────────────
// slot_adapter.h — Q1 TransitionTask → T1 Slot 桥接
// ─────────────────────────────────────────────────────────────
// 将 Q1 的 TransitionTask (基于 shared_ptr<RunnerBase> + JointStateCache)
// 适配为 T1 的 Slot 模式 (unique_ptr<mc::RunnerBase> + mc::JointState)
//
// 这是渐进式迁移的核心桥梁:
//   - T1 的 Slot 使用 mc::RunnerBase (固定大小数组)
//   - Q1 的 Runner 使用 RunnerBase (vector + JointCommandBuffer)
//   - 本适配器在两者之间做自动转换
//
// 使用方式:
//   1. 创建 Q1 Runner (如 DampingRunner)
//   2. 用 SlotAdapter 包装为 SlotAdapterRunner
//   3. 放入 mc::Slot 中运行
// ─────────────────────────────────────────────────────────────

#include "entities/runner_base.h"  // mc::RunnerBase
#include "use_cases/iq1_adapter.h" // mc::IQ1Adapter
#include "entities/types.h"        // mc::JointState, mc::ImuState
#include "runner_base.h"           // Q1 RunnerBase (global namespace, from src/entities/)
#include "joint_command_buffer.h"
#include "shared_types.h"

#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace mc {

// ── SlotAdapterRunner: 将 Q1 Runner 适配为 T1 RunnerBase ──
// 内部持有 Q1 Runner 指针，外部表现为 mc::RunnerBase

class SlotAdapterRunner : public RunnerBase, public IQ1Adapter {
public:
    explicit SlotAdapterRunner(std::shared_ptr<::RunnerBase> q1_runner,
                               const std::string& config_dir = "")
        : q1_runner_(std::move(q1_runner))
        , config_dir_(config_dir)
    {}

    // ── mc::RunnerBase 接口实现 ──

    void configure(const RunnerConfigBase& /*cfg*/) override {
        // Q1 runner 通过 configure(yaml_path, config_dir) 配置
        // 此方法不用于 SlotAdapter; 配置在构造前完成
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
        if (publish_fn_ && !publish_paused_.load(std::memory_order_relaxed)) {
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


    // ── IQ1Adapter 接口实现 ──
    // McCoreBridgeRunner 激活时暂停 C++ 发布，让 mc_core_q1 接管
    void pause_publish() override { publish_paused_.store(true, std::memory_order_relaxed); }
    void resume_publish() override { publish_paused_.store(false, std::memory_order_relaxed); }
    bool is_publish_paused() const override { return publish_paused_.load(std::memory_order_relaxed); }

    void set_publish_fn(PublishFn fn) override {
        publish_fn_ = std::move(fn);
    }

    // 封装 Q1 runner 的 setter 链 + configure (由 RunnerFactory 通过 IQ1Adapter 调用)
    void configure_q1_slot(const SlotDef& slot_def) override {
        if (q1_runner_) {
            q1_runner_->set_name(slot_def.runner_type);
            if (!slot_def.action_name.empty())
                q1_runner_->set_action_name(slot_def.action_name);
            if (!slot_def.motion_name.empty())
                q1_runner_->set_motion_name(slot_def.motion_name);
            if (!slot_def.model_path.empty())
                q1_runner_->set_model_path(slot_def.model_path);
            if (!slot_def.trajectory_path.empty())
                q1_runner_->set_trajectory_path(slot_def.trajectory_path);
            if (slot_def.period_ms > 0)
                q1_runner_->set_period_ms(slot_def.period_ms);
        }
        if (!slot_def.cfg_path.empty()) {
            q1_runner_->configure(slot_def.cfg_path, config_dir_);
        }
    }

    // ── 访问内部 Q1 runner (高级用法) ──

    ::RunnerBase* q1_runner() { return q1_runner_.get(); }
    const ::RunnerBase* q1_runner() const { return q1_runner_.get(); }

    JointCommandBuffer& cmd_buf() { return cmd_buf_; }

private:
    std::shared_ptr<::RunnerBase> q1_runner_;
    std::string config_dir_;
    JointCommandBuffer cmd_buf_;
    PublishFn publish_fn_;
    std::atomic<bool> publish_paused_{false};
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
