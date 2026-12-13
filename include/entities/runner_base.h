#pragma once
// ─────────────────────────────────────────────────────────────
// runner_base.h — Runner 抽象接口 (从 T1 移植)
// 所有动作（RL / Classic / Damping）必须实现此接口。
// 控制线程持有 Runner 指针，按 slot 周期调用。
//
// 与 Q1 RunnerBase 的区别:
//   - 放在 mc:: 命名空间
//   - 使用 mc::JointState / mc::ImuState (固定大小数组)
//   - 生命周期方法签名不同 (configure 接收 RunnerConfigBase)
//   - 增加 HAL 注入机制 (set_hal / post_init)
// ─────────────────────────────────────────────────────────────

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>

#include "entities/types.h"

namespace mc {

// Forward declaration
class HalInterface;

// ── 发布回调（Runner 调用，控制线程提供实现）──
// Runner 不关心底层是 ROS、shm 还是 mock，只管发 pos + kp + kd + effort。
using PublishFn = std::function<void(
    const float* pos,
    const float* kp,
    const float* kd,
    const float* effort,
    uint32_t count
)>;

// ── Runner 配置基类（entities 层定义，具体配置在 adapters 层继承）──
// 切断 entities → common 的依赖：runner_base 不知道具体配置类型。
struct RunnerConfigBase {
    virtual ~RunnerConfigBase() = default;
};

// ── RunnerBase 抽象类 ──

class RunnerBase {
public:
    virtual ~RunnerBase() = default;

    // ── 生命周期（按调用顺序）──

    // 1. 接收配置。由框架在 Runner 注册时调用。
    virtual void configure(const RunnerConfigBase& cfg) = 0;

    // 2. 初始化资源（加载 ONNX、分配缓冲区等）。configure 之后调用。
    virtual void init() = 0;

    // 3. 切换进入时调用一次。捕获当前传感器状态（如 initial_pos）。
    //    可在此发布第一条指令，让关节立刻进入位控模式。
    virtual void pre_run_once(const JointState& js, const ImuState& imu) = 0;

    // 4. 周期控制循环。由控制线程按 slot 周期调用。
    virtual void run(const JointState& js, const ImuState& imu) = 0;

    // 5. 退出条件检查。返回 true 表示可以切走。
    virtual bool exit_check() = 0;

    // 6. 退出后清理。切换完成后调用一次。
    virtual void after_exit() = 0;

    // ── 中断机制 ──

    // 调度层请求中断（安全停机、新 request 到达等）
    void request_interrupt() { interrupt_requested_ = true; }

    // Runner 重新进入时清除中断标记
    void clear_interrupt()   { interrupt_requested_ = false; }

    bool is_interrupt_requested() const { return interrupt_requested_; }

    // ── 元信息 ──

    const std::string& name() const { return name_; }
    void set_name(const std::string& n) { name_ = n; }

    // ── HAL 访问（可选，由 scheduler 注入）──

    virtual void set_hal(HalInterface* hal) { hal_ = hal; }
    HalInterface* hal() const { return hal_; }
    virtual void post_init() {}  // 子类可覆写，执行依赖 HAL 的初始化

protected:
    std::string     name_;
    std::atomic<bool> interrupt_requested_{false};
    HalInterface* hal_{nullptr};  // 可选指针，用于 ROS2 订阅等
};

}  // namespace mc
