#pragma once
// ─────────────────────────────────────────────────────────────
// hal_interface.h — 硬件抽象层接口 (从 T1 移植)
// ─────────────────────────────────────────────────────────────
// ActionNode 不再直接依赖 rclcpp，而是通过此接口操作 ROS2。
// 好处:
//   - ActionNode 可单元测试 (注入 MockHal)
//   - 未来可替换为 shm/mock HAL 而不改上层代码
// ─────────────────────────────────────────────────────────────

#include <functional>
#include <memory>
#include <string>

#include "entities/types.h"
#include "common/sensor_buffer.h"

namespace mc {

class HalInterface {
public:
    virtual ~HalInterface() = default;

    // ── 生命周期 ──
    virtual void init() = 0;
    virtual void shutdown() = 0;

    // ── 发布 ──
    virtual void publish_joint_command(const CmdData& cmd) = 0;

    // ── 订阅回调注册 ──
    using JointStateCallback = std::function<void(const JointState&)>;
    using ImuStateCallback = std::function<void(const ImuState&)>;

    virtual void set_joint_state_callback(JointStateCallback cb) = 0;
    virtual void set_imu_state_callback(ImuStateCallback cb) = 0;

    // ── 传感器 buffer 访问 ──
    virtual SensorBuffer<JointState>& joint_state_buffer() = 0;
    virtual SensorBuffer<ImuState>& imu_state_buffer() = 0;

    // ── Spin (供 comm_thread 调用) ──
    virtual void spin_once(double timeout_sec) = 0;
};

}  // namespace mc
