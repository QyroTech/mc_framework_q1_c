#pragma once
// ─────────────────────────────────────────────────────────────
// ros2_hal.h — ROS2 HAL 实现 (从 T1 移植)
// ─────────────────────────────────────────────────────────────
// 封装 rclcpp Node，提供 HalInterface 的具体实现。
// ActionNode 持有 Ros2Hal，通过 HalInterface 指针访问。
// ─────────────────────────────────────────────────────────────

#include "common/hal_interface.h"
#include "common/sensor_buffer.h"

#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>
#include <aimdk_msgs/msg/joint_command_array.hpp>

namespace mc {

class Ros2Hal : public HalInterface {
public:
    Ros2Hal(const std::string& node_name,
            const std::string& joint_state_topic,
            const std::string& imu_state_topic,
            const std::string& joint_cmd_topic);

    ~Ros2Hal() override;

    // ── HalInterface 实现 ──
    void init() override;
    void shutdown() override;

    void publish_joint_command(const CmdData& cmd) override;

    void set_joint_state_callback(JointStateCallback cb) override;
    void set_imu_state_callback(ImuStateCallback cb) override;

    SensorBuffer<JointState>& joint_state_buffer() override;
    SensorBuffer<ImuState>& imu_state_buffer() override;

    void spin_once(double timeout_sec) override;

    // ── ROS2 Node 访问 (高级用法) ──
    rclcpp::Node::SharedPtr node() { return node_; }

private:
    // ROS2 基础设施
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<aimdk_msgs::msg::JointCommandArray>::SharedPtr cmd_pub_;
    rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr joint_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

    // 传感器 buffer
    std::unique_ptr<SensorBuffer<JointState>> js_buf_;
    std::unique_ptr<SensorBuffer<ImuState>> imu_buf_;

    // 回调
    JointStateCallback js_callback_;
    ImuStateCallback imu_callback_;

    // 配置
    std::string joint_state_topic_;
    std::string imu_state_topic_;
    std::string joint_cmd_topic_;

    // 内部方法
    void joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
    void imu_state_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
};

}  // namespace mc
