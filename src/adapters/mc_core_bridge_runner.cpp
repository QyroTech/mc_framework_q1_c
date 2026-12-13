#include "mc_core_bridge_runner.h"
#include "config_parser.h"

#include <spdlog/spdlog.h>
#include <chrono>
#include <thread>
#include <cstring>

// ═══════════════════════════════════════════════════════
// McCoreBridgeRunner 实现
// ═══════════════════════════════════════════════════════

McCoreBridgeRunner::McCoreBridgeRunner() {
    shm_mgr_ = std::make_unique<mc_framework::SharedMemoryManager>();
}

McCoreBridgeRunner::~McCoreBridgeRunner() {
    after_exit();
}

void McCoreBridgeRunner::configure(const std::string& yaml_path,
                                    const std::string& config_dir) {
    if (yaml_path.empty()) {
        spdlog::info("[McCoreBridgeRunner] No config, using defaults");
        return;
    }

    try {
        auto tree = load_yaml_tree(yaml_path);
        auto root = tree.rootref();

        // mc_framework_q1 format: params are under `params:` key
        // mc_framework_q1_c format: params at root level
        auto params = get_node(root, "params");
        auto search_root = params.readable() ? params : root;

        auto action_node = get_node(search_root, "action_name");
        if (action_node.readable()) {
            action_name_ = yaml_str(action_node);
        }

        auto duration_node = get_node(search_root, "duration_sec");
        if (duration_node.readable()) {
            duration_sec_ = yaml_float(duration_node, 0.0f);
        }

        spdlog::info("[McCoreBridgeRunner] Configured: action={}, duration={}s",
                    action_name_, duration_sec_);
    } catch (const std::exception& e) {
        spdlog::error("[McCoreBridgeRunner] Failed to load config: {}", e.what());
    }
}

void McCoreBridgeRunner::init() {
    // 连接到共享内存 (创建者是 mc_core_q1)
    if (!shm_mgr_->Init("/mc_state", false)) {
        spdlog::error("[McCoreBridgeRunner] Failed to attach to /dev/shm/mc_state");
        spdlog::error("[McCoreBridgeRunner] Is mc_core_q1 running?");
        return;
    }

    // 标记 Python 侧正在运行
    auto* state = shm_mgr_->GetState();
    if (state) {
        state->python_running.store(true, std::memory_order_release);
        shm_attached_ = true;
        spdlog::info("[McCoreBridgeRunner] Attached to shared memory");
    }
}

void McCoreBridgeRunner::pre_run_once(const JointStateCache& js,
                                        const IMUStateCache& imu) {
    // ── 重置状态标志 (为复用做准备) ──
    ready_signaled_.store(false);
    walk_active_detected_.store(false);
    cpp_was_active_.store(false);
    takeover_requested_.store(false);
    takeover_granted_.store(false);

    if (!shm_attached_) {
        spdlog::error("[McCoreBridgeRunner] Cannot signal — shared memory not attached");
        return;
    }

    auto t0 = std::chrono::steady_clock::now();

    // ── 1. 收集并写入手交姿态 ──
    if (collect_handoff_pose(js)) {
        write_handoff_to_shm(handoff_names_, handoff_positions_);
        spdlog::warn("[McCoreBridgeRunner] Wrote handoff pose: {} joints",
                    handoff_names_.size());
    } else {
        spdlog::warn("[McCoreBridgeRunner] No handoff pose — C++ will use current positions");
    }

    auto t_handoff = std::chrono::steady_clock::now();

    // ── 2. 写入目标动作名称 ──
    shm_mgr_->SetTargetAction(action_name_);
    spdlog::warn("[McCoreBridgeRunner] Target action: {}", action_name_);

    // ── 3. 信号 C++ 开始执行 ──
    auto* state = shm_mgr_->GetState();
    state->ready_for_walk.store(true, std::memory_order_release);
    state->python_state.store(2, std::memory_order_release);  // 2 = done

    auto t1 = std::chrono::steady_clock::now();

    // ── 4. 轮询等待 walk_active 确认 ──
    constexpr float timeout_sec = 5.0f;
    auto start_wait = std::chrono::steady_clock::now();
    bool walk_active_confirmed = false;

    while (std::chrono::steady_clock::now() - start_wait <
           std::chrono::duration<float>(timeout_sec)) {
        if (shm_mgr_->IsWalkActive()) {
            walk_active_confirmed = true;
            walk_active_detected_.store(true);
            auto walk_active_time = std::chrono::steady_clock::now();
            float wait_ms = std::chrono::duration<float, std::milli>(
                walk_active_time - start_wait).count();
            spdlog::info("[McCoreBridgeRunner] C++ walk_active detected, wait={}ms", wait_ms);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (!walk_active_confirmed) {
        spdlog::error("[McCoreBridgeRunner] Timeout waiting for walk_active");
        ready_signaled_.store(true);
        return;
    }

    // ── 5. 保持 10ms 重叠以确保平滑切换 ──
    constexpr float overlap_ms = 10.0f;
    auto overlap_end = std::chrono::steady_clock::now() +
                       std::chrono::duration<float, std::milli>(overlap_ms);
    while (std::chrono::steady_clock::now() < overlap_end) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    auto t_pause = std::chrono::steady_clock::now();
    float actual_overlap_ms = std::chrono::duration<float, std::milli>(
        t_pause - (std::chrono::steady_clock::now() -
                   std::chrono::duration<float, std::milli>(overlap_ms))).count();

    spdlog::warn("[McCoreBridgeRunner] Publisher overlap completed: {}ms", actual_overlap_ms);

    ready_signaled_.store(true);
    action_start_time_ = std::chrono::duration<float>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    auto t3 = std::chrono::steady_clock::now();

    // ── 时序统计 ──
    float handoff_ms = std::chrono::duration<float, std::milli>(t_handoff - t0).count();
    float shm_write_ms = std::chrono::duration<float, std::milli>(t1 - t_handoff).count();
    float total_ms = std::chrono::duration<float, std::milli>(t3 - t0).count();

    spdlog::warn("[McCoreBridgeRunner] HANDOFF TIMING: handoff_pose={}ms, shm_write={}ms, total={}ms",
                handoff_ms, shm_write_ms, total_ms);
}

void McCoreBridgeRunner::run(const JointStateCache& js,
                               const IMUStateCache& imu,
                               JointCommandBuffer& cmd_buf) {
    // C++ mc_core_q1 独立执行控制, 这里只需监控状态
    if (shm_mgr_->IsWalkActive()) {
        cpp_was_active_.store(true);
    }
}

bool McCoreBridgeRunner::exit_check() const {
    if (!ready_signaled_.load() || !shm_attached_) {
        return false;
    }

    // 检查是否已到达配置的持续时间
    bool duration_elapsed = true;
    if (duration_sec_ > 0 && action_start_time_ > 0) {
        float current_time = std::chrono::duration<float>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        float elapsed = current_time - action_start_time_;
        if (elapsed < duration_sec_) {
            duration_elapsed = false;
        }
    }

    // ── 检查目标动作是否为 Python-only ──
    // (已迁移至 SlotAdapterRunner 的 pause/resume_publish 机制)
    (void)duration_elapsed;  // 保留用于未来扩展

    // 检查 C++ 是否已退出 (walk_active 从 1 变为 0)
    bool walk_active = shm_mgr_->IsWalkActive();

    if (walk_active) {
        cpp_was_active_.store(true);
        return false;
    }

    // walk_active == 0
    if (cpp_was_active_.load()) {
        spdlog::warn("[McCoreBridgeRunner] exit_check: C++ yielded control (walk_active=0)");
        return true;
    }

    return false;
}

bool McCoreBridgeRunner::request_takeover() const {
    if (!shm_attached_ || !shm_mgr_) {
        spdlog::error("[McCoreBridgeRunner] request_takeover: shared memory not attached");
        return false;
    }

    auto* state = shm_mgr_->GetState();
    if (!state) {
        spdlog::error("[McCoreBridgeRunner] request_takeover: no shared state");
        return false;
    }

    // 1. 设置 python_takeover 标志
    state->python_takeover.store(true, std::memory_order_release);
    spdlog::warn("[McCoreBridgeRunner] request_takeover: python_takeover flag set");

    // 2. 轮询等待 walk_active 变为 0 (最多 2 秒)
    constexpr int max_poll_ms = 2000;
    constexpr int poll_interval_ms = 10;
    int waited_ms = 0;

    while (waited_ms < max_poll_ms) {
        if (!state->walk_active.load(std::memory_order_acquire)) {
            spdlog::info("[McCoreBridgeRunner] request_takeover: walk_active=0 after {}ms", waited_ms);
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(poll_interval_ms));
        waited_ms += poll_interval_ms;
    }

    spdlog::error("[McCoreBridgeRunner] request_takeover: timeout waiting for walk_active=0");
    return false;
}

void McCoreBridgeRunner::after_exit() {
    // 防止多次调用 (所有逻辑必须在 guard 内)
    if (after_exit_done_.exchange(true)) {
        return;
    }

    spdlog::info("[McCoreBridgeRunner] after_exit — requesting C++ to yield");

    ready_signaled_.store(false);
    action_start_time_ = -1.0f;

    if (shm_attached_ && shm_mgr_) {
        // 设置 python_takeover 标志, 通知 C++ 停止发布
        auto* state = shm_mgr_->GetState();
        if (state) {
            state->python_takeover.store(true, std::memory_order_release);
            spdlog::warn("[McCoreBridgeRunner] Set python_takeover flag");
        }
    }
}

std::vector<std::string> McCoreBridgeRunner::owned_joints() const {
    // McCoreBridgeRunner 不直接控制关节, 返回空列表
    return {};
}

bool McCoreBridgeRunner::collect_handoff_pose(const JointStateCache& js) {
    if (js.positions.empty() || js.names.empty()) {
        return false;
    }

    handoff_names_ = js.names;
    handoff_positions_ = js.positions;
    return true;
}

void McCoreBridgeRunner::write_handoff_to_shm(
    const std::vector<std::string>& names,
    const std::vector<float>& positions) {

    auto* state = shm_mgr_->GetState();
    if (!state) return;

    int n_joints = std::min(static_cast<int>(positions.size()),
                            mc_framework::SharedState::kMaxJoints);

    // 写入关节名称 (固定 32 字节, 空填充)
    for (int i = 0; i < n_joints; ++i) {
        char name_buf[mc_framework::SharedState::kMaxJointNameLen] = {};
        std::strncpy(name_buf, names[i].c_str(),
                    mc_framework::SharedState::kMaxJointNameLen - 1);
        std::memcpy(state->handoff_names + i * mc_framework::SharedState::kMaxJointNameLen,
                   name_buf, mc_framework::SharedState::kMaxJointNameLen);
    }

    // 写入关节位置
    std::memcpy(state->handoff_positions, positions.data(),
               n_joints * sizeof(float));

    // 写入关节数量
    state->handoff_joint_count.store(n_joints, std::memory_order_release);

    // 设置 handoff_pose_ready 标志 (必须最后, 作为内存屏障)
    state->handoff_pose_ready.store(true, std::memory_order_release);
}


