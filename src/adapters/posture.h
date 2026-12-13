#pragma once
#include "quaternion.h"
#include "shared_types.h"
#include <string>
#include <spdlog/spdlog.h>

// ── 对标 Python detect_q1_posture / gravity_from_quaternion ──
// Python: gravity_from_quaternion(x, y, z, w)
// The message callback stores the same values as [w,x,y,z], so the formula
// below receives the identical normalized quaternion; no component is flipped.
enum Posture { LYING_FACE_DOWN, LYING_FACE_UP, STANDING, UNKNOWN };

inline Posture detect_posture(const IMUStateCache& imu, float threshold = 0.7f) {
    // Python detect_q1_posture passes (orientation.x, y, z, w)
    // directly into gravity_from_quaternion; IMUStateCache is already wxyz.
    // Do not negate z here: that changes the coordinate frame and can select
    // the wrong stand-up policy for the same physical posture.
    const Quat q = normalize(imu.quat_wxyz);
    Vec3 g = gravity_orientation(q);
    spdlog::info("[POSTURE] gx={} gy={} gz={}", g[0], g[1], g[2]);

    if (g[2] < -threshold)  return STANDING;
    if (g[0] < -threshold)  return LYING_FACE_UP;
    if (g[0] >  threshold)  return LYING_FACE_DOWN;
    return UNKNOWN;
}
