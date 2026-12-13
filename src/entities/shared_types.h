#pragma once
#include "quaternion.h"
#include <string>
#include <vector>

// ── 关节状态缓存 (从 mimic_policy.h 提取, 全局共享) ──
struct JointStateCache {
    std::vector<std::string> names;
    std::vector<float>       positions;   // N_JOINTS 关节
    std::vector<float>       velocities;
};

struct IMUStateCache {
    Quat  quat_wxyz;
    Vec3  angular_vel;
};
