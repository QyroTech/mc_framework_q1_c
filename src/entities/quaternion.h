#pragma once
#include <cmath>
#include <array>
#include <algorithm>

using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;  // w,x,y,z

inline float norm(const Quat& q) {
    return std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
}

inline Quat normalize(const Quat& q) {
    float n = norm(q);
    if (n <= 0.0f) return {1,0,0,0};
    return {q[0]/n, q[1]/n, q[2]/n, q[3]/n};
}

inline Quat mul(const Quat& a, const Quat& b) {
    // a * b
    return {
        a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
        a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
        a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
        a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0],
    };
}

inline Quat conj(const Quat& q) {
    return {q[0], -q[1], -q[2], -q[3]};
}

inline Vec3 rotate(const Quat& q, const Vec3& v) {
    Quat qn = normalize(q);
    Quat vq = {0, v[0], v[1], v[2]};
    Quat r  = mul(mul(qn, vq), conj(qn));
    return {r[1], r[2], r[3]};
}

inline Quat pitch_offset_quat(const Quat& q_wxyz, float roll_off, float pitch_off) {
    float hr = roll_off * 0.5f;
    Quat q_roll = {std::cos(hr), std::sin(hr), 0, 0};
    float hp = pitch_off * 0.5f;
    Quat q_pitch = {std::cos(hp), 0, std::sin(hp), 0};
    return normalize(mul(q_wxyz, mul(q_roll, q_pitch)));
}

inline Vec3 gravity_orientation(const Quat& q_wxyz) {
    Quat qn = normalize(q_wxyz);
    float qw = qn[0], qx = qn[1], qy = qn[2], qz = qn[3];
    return {
         2.0f * (-qz*qx + qw*qy),
        -2.0f * ( qz*qy + qw*qx),
         1.0f - 2.0f * (qw*qw + qz*qz),
    };
}
