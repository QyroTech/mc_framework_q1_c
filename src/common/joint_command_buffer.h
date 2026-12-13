#pragma once
#include <string>
#include <vector>
#include <mutex>
#include <unordered_map>
#include <cstring>
#include <iostream>
#include <aimdk_msgs/msg/joint_command_array.hpp>
#include <aimdk_msgs/msg/joint_command.hpp>

using JointCommandArray = aimdk_msgs::msg::JointCommandArray;
using JointCommand = aimdk_msgs::msg::JointCommand;

// ── 线程安全关节命令缓冲区 ──
// 多个 Runner 各写自己控制的关节, publisher 线程 snapshot() 读取
class JointCommandBuffer {
public:
    void init(const std::vector<std::string>& joint_names) {
        std::lock_guard<std::mutex> lock(mtx_);
        names_ = joint_names;
        n_ = (int)joint_names.size();
        pos_.resize(n_, 0.0f);
        kp_.resize(n_, 0.0f);
        kd_.resize(n_, 0.0f);
        vel_.resize(n_, 0.0f);
        eff_.resize(n_, 0.0f);
        // 建名字→索引映射
        for (int i = 0; i < n_; ++i) {
            name_to_idx_[joint_names[i]] = i;
        }
    }

    // 按名字写单个关节
    void write(const std::string& name, float pos, float kp, float kd,
               float vel = 0.0f, float eff = 0.0f) {
        std::lock_guard<std::mutex> lock(mtx_);
        auto it = name_to_idx_.find(name);
        if (it == name_to_idx_.end()) return;
        int i = it->second;
        pos_[i] = pos;
        kp_[i]  = kp;
        kd_[i]  = kd;
        vel_[i] = vel;
        eff_[i] = eff;
    }

    // 按索引写单个关节
    void write_idx(int idx, float pos, float kp, float kd,
                   float vel = 0.0f, float eff = 0.0f) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (idx < 0 || idx >= n_) return;
        pos_[idx] = pos;
        kp_[idx]  = kp;
        kd_[idx]  = kd;
        vel_[idx] = vel;
        eff_[idx] = eff;
    }

    // 按索引批量写 (RL/WBC 等一次写多个关节)
    void write_batch(const std::vector<int>& indices,
                     const std::vector<float>& pos,
                     const std::vector<float>& kp,
                     const std::vector<float>& kd,
                     const std::vector<float>& vel,
                     const std::vector<float>& eff) {
        std::lock_guard<std::mutex> lock(mtx_);
        for (size_t k = 0; k < indices.size(); ++k) {
            int i = indices[k];
            if (i < 0 || i >= n_) continue;
            if (k < pos.size()) pos_[i] = pos[k];
            if (k < kp.size())  kp_[i]  = kp[k];
            if (k < kd.size())  kd_[i]  = kd[k];
            if (k < vel.size()) vel_[i] = vel[k];
            if (k < eff.size()) eff_[i] = eff[k];
        }
    }

    // 全关节写 (DampingRunner/HomingRunner 等独占全部关节)
    void write_all(const std::vector<float>& pos,
                   const std::vector<float>& kp,
                   const std::vector<float>& kd,
                   const std::vector<float>& vel,
                   const std::vector<float>& eff) {
        std::lock_guard<std::mutex> lock(mtx_);
        int sz = std::min(n_, (int)pos.size());
        for (int i = 0; i < sz; ++i) {
            pos_[i] = pos[i];
            if (i < (int)kp.size())  kp_[i]  = kp[i];
            if (i < (int)kd.size())  kd_[i]  = kd[i];
            if (i < (int)vel.size()) vel_[i] = vel[i];
            if (i < (int)eff.size()) eff_[i] = eff[i];
        }
    }

    // 全部关节设为阻尼 (SIGINT 安全模式)
    void set_all_damping(float damping = 5.0f) {
        std::lock_guard<std::mutex> lock(mtx_);
        for (int i = 0; i < n_; ++i) {
            kp_[i]  = 0.0f;
            kd_[i]  = damping;
            vel_[i] = 0.0f;
            eff_[i] = 0.0f;
            // pos 保持不变 (damping 模式下 pos 不影响)
        }
    }

    // 全部关节设为零力矩 (序列结束后的最终状态)
    // kp=0, kd=0, vel=0, eff=0: 关节完全自由, 无任何主动控制
    void set_all_zero_torque() {
        std::lock_guard<std::mutex> lock(mtx_);
        for (int i = 0; i < n_; ++i) {
            kp_[i]  = 0.0f;
            kd_[i]  = 0.0f;
            vel_[i] = 0.0f;
            eff_[i] = 0.0f;
            // pos 保持不变
        }
    }

    // 从传感器数据种入当前位置 (过渡安全: 防止 pos 断层)
    // 按 cmd_buf 内部关节名顺序查找传感器数据, 确保所有 pos_ 都被覆盖
    void seed_positions(const std::vector<std::string>& sensor_names,
                        const std::vector<float>& sensor_positions) {
        std::lock_guard<std::mutex> lock(mtx_);
        for (int i = 0; i < n_; ++i) {
            for (int j = 0; j < (int)sensor_names.size(); ++j) {
                if (sensor_names[j] == names_[i] && j < (int)sensor_positions.size()) {
                    pos_[i] = sensor_positions[j];
                    break;
                }
            }
        }
    }

    // 记录 HAL 关节状态消息的顺序 (由 _joint_cb 调用)
    // snapshot() 按此顺序发布 ROS2 消息, 对标 Python mc_framework_q1:
    //   publish_names = [joint.name for joint in joint_state.joints if ...]
    void set_sensor_order(const std::vector<std::string>& sensor_names) {
        std::lock_guard<std::mutex> lock(mtx_);
        sensor_order_ = sensor_names;
    }

    // 快照: publisher 线程调用, 生成 ROS 消息
    // 按 HAL 关节状态顺序发布 (对标 Python: 动态跟随 HAL 反馈顺序)
    // 若 set_sensor_order() 未调用, 回退到 init() 的 names_ 顺序
    JointCommandArray snapshot() const {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto& order = sensor_order_.empty() ? names_ : sensor_order_;
        JointCommandArray msg;
        msg.joints.reserve(order.size());
        for (size_t k = 0; k < order.size(); ++k) {
            auto it = name_to_idx_.find(order[k]);
            if (it == name_to_idx_.end()) continue;
            int i = it->second;
            JointCommand cmd;
            cmd.name      = names_[i];
            cmd.position  = pos_[i];
            cmd.stiffness = kp_[i];
            cmd.damping   = kd_[i];
            cmd.velocity  = vel_[i];
            cmd.effort    = eff_[i];
            msg.joints.push_back(cmd);
        }
        return msg;
    }

    // 读取当前位置 (用于过渡混合起始点)
    std::vector<float> snapshot_positions() const {
        std::lock_guard<std::mutex> lock(mtx_);
        return pos_;
    }

    // 读取当前 kp/kd (用于过渡混合)
    std::vector<float> snapshot_kps() const {
        std::lock_guard<std::mutex> lock(mtx_);
        return kp_;
    }
    std::vector<float> snapshot_kds() const {
        std::lock_guard<std::mutex> lock(mtx_);
        return kd_;
    }

    int size() const { return n_; }

private:
    mutable std::mutex mtx_;
    int n_ = 0;
    std::vector<std::string> names_;
    std::unordered_map<std::string, int> name_to_idx_;
    std::vector<float> pos_, kp_, kd_, vel_, eff_;
    std::vector<std::string> sensor_order_;  // HAL 关节状态顺序 (由 set_sensor_order 设置)
};
