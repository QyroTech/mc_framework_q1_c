#pragma once
// ─────────────────────────────────────────────────────────────
// math_utils.h — 插值数学函数 (从 T1 移植)
// smoothstep / cubic_spline_pos / lowpass_alpha
//
// 注意: 与 Q1 pipeline::smoothstep() 的区别:
//   pipeline::smoothstep = 6t⁵−15t⁴+10t³ (五次多项式, 加速度连续)
//   mc::smoothstep       = 3t²−2t³       (三次多项式, 速度连续)
// 两者不冲突, mc:: 命名空间供 T1 经典 Runner 使用。
// ─────────────────────────────────────────────────────────────

#include <algorithm>
#include <cmath>

namespace mc {

// ── smoothstep ──
// t ∈ [0,1]，返回 3t²−2t³（S 曲线）
inline float smoothstep(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// ── cubic_spline_pos ──
// 三次样条插值：给定起止位置和速度，返回 t 时刻的位置。
// 移植自 t1_utils.py。
//   x0, xf : 起止位置
//   v0, vf : 起止速度
//   t      : 当前时间 (0 ≤ t ≤ T)
//   T      : 总时间
inline float cubic_spline_pos(float x0, float v0, float xf, float vf, float t, float T) {
    if (T <= 1e-9f) return xf;
    if (t >= T)     return xf;

    float T2 = T * T;
    float T3 = T2 * T;
    float a  = (vf * T - 2.0f * xf + v0 * T + 2.0f * x0) / T3;
    float b  = (3.0f * xf - vf * T - 2.0f * v0 * T - 3.0f * x0) / T2;
    return a * t * t * t + b * t * t + v0 * t + x0;
}

// ── 一阶低通滤波 ──
// y[n] = α·x[n] + (1−α)·y[n−1]
// cutoff_freq: 截止频率 (Hz), dt: 采样周期 (s)
inline float lowpass_alpha(float cutoff_freq, float dt) {
    float rc = 1.0f / (2.0f * 3.14159265f * cutoff_freq);
    return dt / (rc + dt);
}

}  // namespace mc
