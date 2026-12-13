#pragma once
#include "runner_base.h"
#include "shared_memory.h"
#include "shared_types.h"
#include "joint_command_buffer.h"

#include <memory>
#include <string>
#include <vector>
#include <atomic>

// ═══════════════════════════════════════════════════════
// McCoreBridgeRunner: 通过共享内存委托 mc_core_q1 执行动作
// 对标 Python mc_framework_q1 的 McCoreRunner
//
// 生命周期:
//   pre_run_once: 写入手交姿态 + 设置 ready_for_walk
//   run: 轮询 walk_active 标志
//   exit_check: 检测 C++ 是否已接管或已退出
// ═══════════════════════════════════════════════════════
class McCoreBridgeRunner : public RunnerBase {
public:
    McCoreBridgeRunner();
    ~McCoreBridgeRunner() override;

    // ── RunnerBase 接口 ──
    void configure(const std::string& yaml_path,
                   const std::string& config_dir) override;
    void init() override;
    void pre_run_once(const JointStateCache& js,
                      const IMUStateCache& imu) override;
    void run(const JointStateCache& js,
             const IMUStateCache& imu,
             JointCommandBuffer& cmd_buf) override;
    bool exit_check() const override;
    void after_exit() override;

    std::string name() const override { return "McCoreBridgeRunner"; }
    std::vector<std::string> owned_joints() const override;
    RUNNER_TYPE_HASH(McCoreBridgeRunner);

    // ── 配置参数 ──
    void set_action_name(const std::string& action) { action_name_ = action; }
    void set_duration_sec(float sec) { duration_sec_ = sec; }

private:
    // ── 手交姿态收集 ──
    bool collect_handoff_pose(const JointStateCache& js);
    void write_handoff_to_shm(const std::vector<std::string>& names,
                               const std::vector<float>& positions);

    // ── Python-only 动作检测 + 接管请求 ──
    bool request_takeover() const;

    // ── 配置 ──
    std::string action_name_ = "walk_run";  // 默认动作
    float duration_sec_ = 0.0f;              // 0 = 无时限

    // ── 共享内存 ──
    std::unique_ptr<mc_framework::SharedMemoryManager> shm_mgr_;
    bool shm_attached_ = false;

    // ── 状态跟踪 ──
    std::atomic<bool> ready_signaled_{false};
    std::atomic<bool> walk_active_detected_{false};
    mutable std::atomic<bool> cpp_was_active_{false};
    std::atomic<bool> after_exit_done_{false};  // guard: 只执行一次 after_exit
    mutable std::atomic<bool> takeover_requested_{false};
    mutable std::atomic<bool> takeover_granted_{false};

    float action_start_time_ = -1.0f;  // 动作开始时间 (秒)

    // ── 手交数据 ──
    std::vector<std::string> handoff_names_;
    std::vector<float> handoff_positions_;
};
