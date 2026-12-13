#include "shared_memory.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstring>
#include <spdlog/spdlog.h>

namespace mc_framework {

SharedMemoryManager::SharedMemoryManager() = default;

SharedMemoryManager::~SharedMemoryManager() {
  Shutdown();
}

bool SharedMemoryManager::Init(const std::string& name, bool create) {
  name_ = name;
  creator_ = create;

  int flags = O_RDWR;
  if (create) {
    flags |= O_CREAT;
  }

  shm_fd_ = shm_open(name_.c_str(), flags, 0666);
  if (shm_fd_ < 0) {
    spdlog::error("[SHM] Failed to open shared memory '{}': {}", name_, strerror(errno));
    return false;
  }

  if (create) {
    if (ftruncate(shm_fd_, sizeof(SharedState)) < 0) {
      spdlog::error("[SHM] Failed to resize shared memory: {}", strerror(errno));
      close(shm_fd_);
      shm_unlink(name_.c_str());
      return false;
    }
  }

  state_ = static_cast<SharedState*>(
      mmap(nullptr, sizeof(SharedState), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0));

  if (state_ == MAP_FAILED) {
    spdlog::error("[SHM] mmap failed: {}", strerror(errno));
    close(shm_fd_);
    if (create) shm_unlink(name_.c_str());
    state_ = nullptr;
    return false;
  }

  if (create) {
    // Zero-initialize shared memory atomics individually
    state_->ready_for_walk.store(false, std::memory_order_relaxed);
    state_->python_running.store(false, std::memory_order_relaxed);
    state_->python_state.store(0, std::memory_order_relaxed);
    state_->walk_active.store(false, std::memory_order_relaxed);
    state_->python_takeover.store(false, std::memory_order_relaxed);
    state_->handoff_pose_ready.store(false, std::memory_order_relaxed);
    state_->handoff_joint_count.store(0, std::memory_order_relaxed);
    std::memset(state_->handoff_names, 0, sizeof(state_->handoff_names));
    std::memset(state_->handoff_positions, 0, sizeof(state_->handoff_positions));
    std::memset(state_->target_action, 0, sizeof(state_->target_action));
    std::memset(state_->reserved, 0, sizeof(state_->reserved));
    spdlog::info("[SHM] Created and initialized shared memory '{}'", name_);
  } else {
    spdlog::info("[SHM] Attached to existing shared memory '{}'", name_);
  }

  return true;
}

void SharedMemoryManager::Shutdown() {
  if (state_ != nullptr) {
    munmap(state_, sizeof(SharedState));
    state_ = nullptr;
  }
  if (shm_fd_ >= 0) {
    close(shm_fd_);
    shm_fd_ = -1;
  }
  if (creator_ && !name_.empty()) {
    shm_unlink(name_.c_str());
    creator_ = false;
    spdlog::info("[SHM] Unlinked shared memory '{}'", name_);
  }
  name_.clear();
}

bool SharedMemoryManager::IsReadyForWalk() const {
  return state_ && state_->ready_for_walk.load(std::memory_order_acquire);
}

bool SharedMemoryManager::IsPythonRunning() const {
  return state_ && state_->python_running.load(std::memory_order_acquire);
}

int SharedMemoryManager::GetPythonState() const {
  return state_ ? state_->python_state.load(std::memory_order_acquire) : 0;
}

bool SharedMemoryManager::IsWalkActive() const {
  return state_ && state_->walk_active.load(std::memory_order_acquire);
}

void SharedMemoryManager::SetWalkActive(bool active) {
  if (state_) {
    state_->walk_active.store(active, std::memory_order_release);
  }
}

bool SharedMemoryManager::IsPythonTakeover() const {
  return state_ && state_->python_takeover.load(std::memory_order_acquire);
}

void SharedMemoryManager::ResetPythonTakeover() {
  if (state_) {
    state_->python_takeover.store(false, std::memory_order_release);
  }
}

void SharedMemoryManager::ResetReadyForWalk() {
  if (state_) {
    state_->ready_for_walk.store(false, std::memory_order_release);
  }
}

bool SharedMemoryManager::IsHandoffPoseReady() const {
  return state_ && state_->handoff_pose_ready.load(std::memory_order_acquire);
}

int SharedMemoryManager::GetHandoffJointCount() const {
  return state_ ? state_->handoff_joint_count.load(std::memory_order_acquire) : 0;
}

const float* SharedMemoryManager::GetHandoffPositions() const {
  return state_ ? state_->handoff_positions : nullptr;
}

std::string SharedMemoryManager::GetHandoffJointName(int index) const {
  if (!state_ || index < 0 || index >= SharedState::kMaxJoints) {
    return "";
  }
  const char* name_start = state_->handoff_names + index * SharedState::kMaxJointNameLen;
  // Safe copy up to max length, ensure null-terminated
  char buf[SharedState::kMaxJointNameLen + 1] = {};
  std::memcpy(buf, name_start, SharedState::kMaxJointNameLen);
  return std::string(buf);
}

void SharedMemoryManager::ConsumeHandoffPose() {
  if (state_) {
    state_->handoff_pose_ready.store(false, std::memory_order_release);
  }
}

void SharedMemoryManager::SetTargetAction(const std::string& action) {
  if (state_) {
    std::memset(state_->target_action, 0, sizeof(state_->target_action));
    std::strncpy(state_->target_action, action.c_str(), sizeof(state_->target_action) - 1);
  }
}

std::string SharedMemoryManager::GetTargetAction() const {
  if (!state_) {
    return "";
  }
  char buf[sizeof(state_->target_action) + 1] = {};
  std::memcpy(buf, state_->target_action, sizeof(state_->target_action));
  return std::string(buf);
}

}  // namespace mc_framework
