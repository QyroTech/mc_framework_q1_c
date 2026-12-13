// ─────────────────────────────────────────────────────────────
// ros2_hal.cpp — ROS2 HAL 实现 (从 T1 移植)
// ─────────────────────────────────────────────────────────────

#include "adapters/ros2_hal.h"
#include "common/sensor_buffer.h"

#include <cstring>

namespace mc {

Ros2Hal::Ros2Hal(const std::string& node_name,
                 const std::string& joint_state_topic,
                 const std::string& imu_state_topic,
                 const std::string& joint_cmd_topic)
    : joint_state_topic_(joint_state_topic)
    , imu_state_topic_(imu_state_topic)
    , joint_cmd_topic_(joint_cmd_topic)
{
    node_ = std::make_shared<rclcpp::Node>(node_name);
    js_buf_ = std::make_unique<SensorBuffer<JointState>>();
    imu_buf_ = std::make_unique<SensorBuffer<ImuState>>();
}

Ros2Hal::~Ros2Hal() {
    shutdown();
}

void Ros2Hal::init() {
    // 发布器
    cmd_pub_ = node_->create_publisher<aimdk_msgs::msg::JointCommandArray>(
        joint_cmd_topic_,
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());

    // 订阅器
    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    joint_sub_ = node_->create_subscription<aimdk_msgs::msg::JointStateArray>(
        joint_state_topic_,
        sensor_qos,
        std::bind(&Ros2Hal::joint_state_callback, this, std::placeholders::_1));

    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_state_topic_,
        sensor_qos,
        std::bind(&Ros2Hal::imu_state_callback, this, std::placeholders::_1));
}

void Ros2Hal::shutdown() {
    // ROS2 node 会随 shared_ptr 自动清理
}

void Ros2Hal::publish_joint_command(const CmdData& cmd) {
    auto msg = aimdk_msgs::msg::JointCommandArray();

    for (uint32_t i = 0; i < cmd.count; ++i) {
        auto jc = aimdk_msgs::msg::JointCommand();
        jc.name = std::string(cmd.name[i]);
        jc.position = cmd.position[i];
        jc.stiffness = cmd.kp[i];
        jc.damping = cmd.kd[i];
        jc.effort = cmd.effort[i];
        msg.joints.push_back(jc);
    }

    cmd_pub_->publish(msg);
}

void Ros2Hal::set_joint_state_callback(JointStateCallback cb) {
    js_callback_ = cb;
}

void Ros2Hal::set_imu_state_callback(ImuStateCallback cb) {
    imu_callback_ = cb;
}

SensorBuffer<JointState>& Ros2Hal::joint_state_buffer() {
    return *js_buf_;
}

SensorBuffer<ImuState>& Ros2Hal::imu_state_buffer() {
    return *imu_buf_;
}

void Ros2Hal::spin_once(double timeout_sec) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(timeout_sec * 1000)));
}

void Ros2Hal::joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg) {
    // 转换到 JointState
    JointState js;
    js.count = static_cast<uint32_t>(msg->joints.size());
    js.timestamp_ns = msg->header.stamp.sec * 1000000000ULL + msg->header.stamp.nanosec;

    for (uint32_t i = 0; i < js.count && i < mc::MAX_JOINTS; ++i) {
        std::strncpy(js.name[i], msg->joints[i].name.c_str(), mc::MAX_ACTION_NAME - 1);
        js.name[i][mc::MAX_ACTION_NAME - 1] = '\0';
        js.position[i] = static_cast<float>(msg->joints[i].position);
        js.velocity[i] = static_cast<float>(msg->joints[i].velocity);
        js.effort[i] = static_cast<float>(msg->joints[i].effort);
    }

    // 写入 buffer
    auto& buf = js_buf_->write_buffer();
    buf = js;
    js_buf_->publish();

    // 调用用户回调
    if (js_callback_) {
        js_callback_(js);
    }
}

void Ros2Hal::imu_state_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // 转换到 ImuState
    ImuState imu;
    imu.orientation[0] = static_cast<float>(msg->orientation.w);
    imu.orientation[1] = static_cast<float>(msg->orientation.x);
    imu.orientation[2] = static_cast<float>(msg->orientation.y);
    imu.orientation[3] = static_cast<float>(msg->orientation.z);

    imu.angular_velocity[0] = static_cast<float>(msg->angular_velocity.x);
    imu.angular_velocity[1] = static_cast<float>(msg->angular_velocity.y);
    imu.angular_velocity[2] = static_cast<float>(msg->angular_velocity.z);

    imu.linear_acceleration[0] = static_cast<float>(msg->linear_acceleration.x);
    imu.linear_acceleration[1] = static_cast<float>(msg->linear_acceleration.y);
    imu.linear_acceleration[2] = static_cast<float>(msg->linear_acceleration.z);

    imu.timestamp_ns = msg->header.stamp.sec * 1000000000ULL + msg->header.stamp.nanosec;

    // 写入 buffer
    auto& buf = imu_buf_->write_buffer();
    buf = imu;
    imu_buf_->publish();

    // 调用用户回调
    if (imu_callback_) {
        imu_callback_(imu);
    }
}

}  // namespace mc
