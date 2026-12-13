#pragma once
#include "quaternion.h"
#include <string>
#include <vector>

// ── GravityGuard: 重力参考轨迹偏差检测 ──
// 对标 Python: examples/runners/common/gravity_guard.py
// 加载参考 CSV (gx, gy, gz), 比较当前重力向量角度, 连续超阈值则触发
class GravityGuard {
public:
    GravityGuard() = default;

    // 加载参考 CSV 并设置阈值
    void load(const std::string& csv_path, float threshold_deg, int count_threshold);

    // 重置偏差计数器
    void reset();

    // 检测当前帧是否偏差过大
    // current_gravity: 从 gravity_orientation() 得到的体坐标系重力向量
    // frame: 当前策略帧索引
    // 返回 true = 偏差触发, false = 正常
    bool detect(const Vec3& current_gravity, int frame);

    // 是否启用
    bool enabled() const { return enabled_; }

private:
    bool enabled_ = false;
    float threshold_cos_ = 0.0f;  // cos(threshold_deg)
    int count_threshold_ = 1;
    int deviation_count_ = 0;
    bool skip_first_col_ = false;  // 4-column CSV format (frame_id,gx,gy,gz)
    std::vector<Vec3> reference_;  // 参考轨迹 (N_frames × 3)

    // 检查向量是否有效 (非零, 非 NaN)
    bool valid_vec(const Vec3& v) const;

    // 获取参考帧 (带边界钳位)
    Vec3 reference_at(int frame) const;
};
