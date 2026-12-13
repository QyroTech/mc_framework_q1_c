#pragma once

#include <atomic>
#include <string>

namespace mc_framework {

/// 共享内存状态结构 - 与 mc_core_q1 完全兼容
/// Handoff pose layout:
///   handoff_pose_ready (flag) → Python 已写入手交姿态
///   handoff_joint_count       → 关节数量
///   handoff_names[N*32]       → 关节名称 (每个固定 32 字节)
///   handoff_positions[N]      → Python 最后的目标关节位置
struct SharedState {
  std::atomic<bool> ready_for_walk{false};
  std::atomic<bool> python_running{false};
  std::atomic<int> python_state{0};  // 0=idle, 1=running, 2=done
  std::atomic<bool> walk_active{false};  // C++ walk_run 已开始发指令
  std::atomic<bool> python_takeover{false};  // Python 请求接管控制权

  // ── Handoff pose from Python ──
  static constexpr int kMaxJoints = 22;
  static constexpr int kMaxJointNameLen = 32;

  std::atomic<bool> handoff_pose_ready{false};
  std::atomic<int> handoff_joint_count{0};
  char handoff_names[kMaxJoints * kMaxJointNameLen];  // 22 × 32 = 704 bytes
  float handoff_positions[kMaxJoints];                 // 22 × 4 = 88 bytes

  // ── Target action from Python ──
  // Python writes the action name (e.g. "wbc", "blind_terrain", "walk_run")
  // C++ reads this instead of hardcoding "walk_run"
  char target_action[32];  // null-terminated action name

  char reserved[3280];  // padding to keep total struct ≤ 4096 bytes
};

/// SharedMemoryManager — 管理跨进程状态同步
/// 使用 POSIX shm + mmap 实现低延迟原子标记检测
class SharedMemoryManager {
public:
  SharedMemoryManager();
  ~SharedMemoryManager();

  /// 初始化共享内存段
  /// @param name 共享内存名称 (e.g. "/mc_state")
  /// @param create 是否创建新段 (true=创建, false=打开已有)
  bool Init(const std::string& name, bool create = true);

  /// 关闭并清理共享内存
  void Shutdown();

  /// 检查是否就绪切换到 walk_run
  bool IsReadyForWalk() const;

  /// 检查 Python 进程是否在运行
  bool IsPythonRunning() const;

  /// 获取 Python 状态码
  int GetPythonState() const;

  /// 检查 C++ walk_run 是否已开始发布指令
  bool IsWalkActive() const;

  /// 设置 walk_active 标志（C++ 开始发布指令后调用）
  void SetWalkActive(bool active);

  /// 检查 Python 是否请求接管控制权
  bool IsPythonTakeover() const;

  /// 重置 Python 接管标志
  void ResetPythonTakeover();

  /// 重置就绪标记 (切换后调用)
  void ResetReadyForWalk();

  // ── Handoff pose API ──────────────────────────────────────────

  /// 检查 Python 是否已写入手交姿态
  bool IsHandoffPoseReady() const;

  /// 获取手交关节数量
  int GetHandoffJointCount() const;

  /// 获取手交关节位置 (返回 nullptr 如果未就绪)
  const float* GetHandoffPositions() const;

  /// 获取第 i 个关节的名称 (返回空字符串如果越界)
  std::string GetHandoffJointName(int index) const;

  /// 消费手交姿态 (读取后重置 ready 标记)
  void ConsumeHandoffPose();

  // ── Target action API ─────────────────────────────────────────

  /// 设置目标 action 名称 (C++ 写入，Python 读取)
  void SetTargetAction(const std::string& action);

  /// 获取目标 action 名称 (Python 写入，C++ 读取)
  std::string GetTargetAction() const;

  /// 获取共享状态指针 (直接访问原子标记)
  SharedState* GetState() { return state_; }
  const SharedState* GetState() const { return state_; }

private:
  std::string name_;
  int shm_fd_ = -1;
  SharedState* state_ = nullptr;
  bool creator_ = false;
};

}  // namespace mc_framework
