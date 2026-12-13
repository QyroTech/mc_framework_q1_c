#pragma once
#include "joint_command_buffer.h"
#include "common/sensor_buffer.h"
#include "index_map.h"
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>

// ═══════════════════════════════════════════════════════
// pipeline: 纯函数命名空间
// 每个函数做一件事，输入输出明确，无副作用
// ═══════════════════════════════════════════════════════
namespace pipeline {

// 平滑步进: 6t^5 - 15t^4 + 10t^3
// 对标 Python 加减速曲线
inline float smoothstep(float t) {
    return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

// PD 前馈力矩: effort = (target - pos) * kp - vel * kd
inline float pd_effort(float target, float pos, float vel, float kp, float kd) {
    return (target - pos) * kp - vel * kd;
}

// 从传感器缓存提取当前位置/速度（按传感器顺序）
inline void extract_joint_state(const JointStateCache& js,
                                std::vector<float>& cur_pos,
                                std::vector<float>& cur_vel) {
    int n = static_cast<int>(js.names.size());
    cur_pos.resize(n, 0.0f);
    cur_vel.resize(n, 0.0f);
    for (int i = 0; i < n; ++i) {
        cur_pos[i] = (i < (int)js.positions.size()) ? js.positions[i] : 0.0f;
        cur_vel[i] = (i < (int)js.velocities.size()) ? js.velocities[i] : 0.0f;
    }
}

// 策略目标 → 传感器顺序的 PD 命令（使用 IndexMap，无 std::find）
inline void map_to_pd_commands(const IndexMap& idx_map,
                               const std::vector<std::string>& sensor_names,
                               const std::vector<float>& cur_pos,
                               const std::vector<float>& cur_vel,
                               const std::vector<float>& targets,
                               const std::vector<float>& kps,
                               const std::vector<float>& kds,
                               const std::vector<float>& default_pos,
                               const std::vector<float>& default_kds,
                               JointCommandBuffer& cmd_buf) {
    int n = static_cast<int>(sensor_names.size());
    for (int i = 0; i < n; ++i) {
        int pi = idx_map.config_for_sensor[i];
        if (pi >= 0 && pi < (int)targets.size()) {
            float kp = (pi < (int)kps.size()) ? kps[pi] : kps[0];
            float kd = (pi < (int)kds.size()) ? kds[pi] : kds[0];
            cmd_buf.write(sensor_names[i], targets[pi], kp, kd, 0.0f,
                          pd_effort(targets[pi], cur_pos[i], cur_vel[i], kp, kd));
        } else {
            // 不在策略控制范围的关节: 保持当前位置
            float kp = (pi >= 0 && pi < (int)default_kds.size()) ? default_kds[pi] : default_kds[0];
            cmd_buf.write(sensor_names[i], cur_pos[i], kp, 0.0f, 0.0f,
                          -cur_vel[i] * kp);
        }
    }
}

// 过渡混合 + 写入（linear 或 smoothstep）
// blend_ratio: 0.0 = pre_targets, 1.0 = policy_targets
inline void blend_and_write(const IndexMap& idx_map,
                            const std::vector<std::string>& sensor_names,
                            const std::vector<float>& cur_pos,
                            const std::vector<float>& cur_vel,
                            const std::vector<float>& pre_targets,
                            const std::vector<float>& pre_kps,
                            const std::vector<float>& pre_kds,
                            const std::vector<float>& policy_targets,
                            const std::vector<float>& policy_kps,
                            const std::vector<float>& policy_kds,
                            float blend_ratio,
                            JointCommandBuffer& cmd_buf) {
    int n = static_cast<int>(sensor_names.size());
    float inv_ratio = 1.0f - blend_ratio;
    for (int i = 0; i < n; ++i) {
        int pi = idx_map.config_for_sensor[i];
        if (pi >= 0 && pi < (int)policy_targets.size()) {
            float blend_pos = inv_ratio * pre_targets[pi] + blend_ratio * policy_targets[pi];
            float blend_kp = inv_ratio * pre_kps[pi] + blend_ratio * policy_kps[pi];
            float blend_kd = inv_ratio * pre_kds[pi] + blend_ratio * policy_kds[pi];
            cmd_buf.write(sensor_names[i], blend_pos, blend_kp, blend_kd, 0.0f,
                          pd_effort(blend_pos, cur_pos[i], cur_vel[i], blend_kp, blend_kd));
        } else {
            // 不在策略控制范围的关节: 保持当前位置
            float kp = (pi >= 0 && pi < (int)pre_kps.size()) ? pre_kps[pi] : pre_kps[0];
            float kd = (pi >= 0 && pi < (int)pre_kds.size()) ? pre_kds[pi] : pre_kds[0];
            cmd_buf.write(sensor_names[i], cur_pos[i], kp, kd, 0.0f,
                          -cur_vel[i] * kd);
        }
    }
}

// 50Hz→500Hz 线性插值（MimicRunner 专用）
// interp_ratio: 0.0 = prev_targets, 1.0 = next_targets
inline void interpolate_and_write(const IndexMap& idx_map,
                                  const std::vector<std::string>& sensor_names,
                                  const std::vector<float>& cur_pos,
                                  const std::vector<float>& cur_vel,
                                  const std::vector<float>& prev_targets,
                                  const std::vector<float>& next_targets,
                                  const std::vector<float>& kps,
                                  const std::vector<float>& kds,
                                  float interp_ratio,
                                  JointCommandBuffer& cmd_buf) {
    int n = static_cast<int>(sensor_names.size());
    float inv_ratio = 1.0f - interp_ratio;
    for (int i = 0; i < n; ++i) {
        int pi = idx_map.config_for_sensor[i];
        if (pi >= 0 && pi < (int)next_targets.size()) {
            float interp_pos = inv_ratio * prev_targets[pi] + interp_ratio * next_targets[pi];
            float kp = (pi < (int)kps.size()) ? kps[pi] : kps[0];
            float kd = (pi < (int)kds.size()) ? kds[pi] : kds[0];
            cmd_buf.write(sensor_names[i], interp_pos, kp, kd, 0.0f,
                          pd_effort(interp_pos, cur_pos[i], cur_vel[i], kp, kd));
        } else {
            // 不在策略控制范围的关节: 保持当前位置
            float kp = (pi >= 0 && pi < (int)kps.size()) ? kps[pi] : kps[0];
            float kd = (pi >= 0 && pi < (int)kds.size()) ? kds[pi] : kds[0];
            cmd_buf.write(sensor_names[i], cur_pos[i], kp, kd, 0.0f,
                          -cur_vel[i] * kd);
        }
    }
}

// 保持当前位置（首帧未完成时）
inline void write_hold(const IndexMap& idx_map,
                       const std::vector<std::string>& sensor_names,
                       const std::vector<float>& cur_pos,
                       const std::vector<float>& cur_vel,
                       const std::vector<float>& hold_targets,
                       const std::vector<float>& hold_kps,
                       const std::vector<float>& hold_kds,
                       JointCommandBuffer& cmd_buf) {
    int n = static_cast<int>(sensor_names.size());
    for (int i = 0; i < n; ++i) {
        int pi = idx_map.config_for_sensor[i];
        if (pi >= 0 && pi < (int)hold_targets.size()) {
            float kp = (pi < (int)hold_kps.size()) ? hold_kps[pi] : hold_kps[0];
            float kd = (pi < (int)hold_kds.size()) ? hold_kds[pi] : hold_kds[0];
            cmd_buf.write(sensor_names[i], hold_targets[pi], kp, kd, 0.0f,
                          pd_effort(hold_targets[pi], cur_pos[i], cur_vel[i], kp, kd));
        } else {
            cmd_buf.write(sensor_names[i], cur_pos[i], 0.0f, 5.0f, 0.0f, 0.0f);
        }
    }
}

// 全部关节设为阻尼（安全模式）
inline void write_damping_all(const std::vector<std::string>& sensor_names,
                              const std::vector<float>& cur_pos,
                              const std::vector<float>& cur_vel,
                              float kd, JointCommandBuffer& cmd_buf) {
    int n = static_cast<int>(sensor_names.size());
    for (int i = 0; i < n; ++i) {
        cmd_buf.write(sensor_names[i], cur_pos[i], 0.0f, kd, 0.0f,
                      -cur_vel[i] * kd);
    }
}

} // namespace pipeline
