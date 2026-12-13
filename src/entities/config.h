#pragma once
#include <cstdint>

// ── 关节数量 ─────────────────────────────────────
inline constexpr int N_JOINTS          = 22;
inline constexpr int OBS_DIM           = 3 + 3 + N_JOINTS * 3;    // 72
inline constexpr int OBS_HISTORY_LEN   = 10;
inline constexpr int CMD_OBS_SIZE      = 640;                       // 32*20
inline constexpr int POLICY_INPUT_SIZE = OBS_DIM * OBS_HISTORY_LEN + CMD_OBS_SIZE; // 1360

// ── 扭矩限幅索引 ───────────────────────────────────
inline constexpr int BIG_JOINTS[]   = {0,1,2,3, 6,7,8,9, 12,13};
inline constexpr int SMALL_JOINTS[] = {4,5, 10,11, 14,15,16,17, 18,19,20,21};
inline constexpr int N_BIG   = 10;
inline constexpr int N_SMALL = 12;

// ── 控制参数 (编译期常量) ───────────────────────────
inline constexpr float  CONTROL_PERIOD_S         = 0.002f;  // 2ms, 500Hz
inline constexpr float  MIMIC_DT                 = 0.02f;
inline constexpr int    MIMIC_UPDATE_INTERVAL    = 10;       // 10 ticks × 0.002s = 0.02s → 50Hz
inline constexpr float  DOF_VEL_SCALE            = 0.05f;
inline constexpr float  TRANSITION_WINDOW_DURATION = 0.4f;
inline constexpr float  IMU_ROLL_OFFSET          = 0.0f;
inline constexpr float  IMU_PITCH_OFFSET         = 0.0f;
inline constexpr bool   TN_CLIP                  = true;
inline constexpr float  MAX_TARGET_DELTA         = 0.0f;
