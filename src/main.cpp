// ─────────────────────────────────────────────────────────────
// main.cpp — T1 风格入口 (Phase 7: 三线程模型)
// ─────────────────────────────────────────────────────────────
// 架构:
//   - Ros2Hal 封装 ROS2 (替代 ActionNode 内嵌 pub/sub)
//   - ActionScheduler 统一调度 (替代 ActionManager BFS)
//   - 三线程: Comm + Control + Publish (替代 ROS2 timer + TransitionTask)
//   - register_q1_runner<T>() 显式注册 (替代 REGISTER_RUNNER 宏)
//   - CmdCache seqlock 无锁缓存 (替代 JointCommandBuffer mutex)
// ─────────────────────────────────────────────────────────────

#include <rclcpp/rclcpp.hpp>
#include <cstring>
#include <csignal>
#include <string>
#include <thread>
#include <filesystem>
#include <spdlog/spdlog.h>
#include <spdlog/async.h>
#include <spdlog/sinks/stdout_color_sinks.h>

// ── T1 新架构 ──
#include "common/action_config_parser.h"
#include "common/hal_interface.h"
#include "common/threads.h"
#include "adapters/cached_cmd.h"
#include "adapters/ros2_hal.h"
#include "adapters/q1_registration.h"
#include "use_cases/action_scheduler.h"

// ── Q1 Runner 头文件 (用于 register_q1_runner<T>) ──
#include "damping_runner.h"
#include "zero_torque_runner.h"
#include "homing_runner.h"
#include "mimic_runner.h"
#include "mimic_opensource_rl_controller_v2.h"
#include "mc_core_bridge_runner.h"

// ── YAML 解析辅助 (config_parser.h 提供 load_yaml_tree, get_node 等) ──
#include "config_parser.h"

#include <sys/mman.h>
#include <sys/resource.h>
#include <dirent.h>
#include <fstream>
#include <set>
#include <ryml.hpp>
#include <c4/std/string.hpp>

// ══════════════════════════════════════════════════════════
// spdlog 初始化 (异步模式)
// ══════════════════════════════════════════════════════════
static void init_spdlog() {
    spdlog::init_thread_pool(8192, 1);

    auto stdout_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    auto async_logger = std::make_shared<spdlog::async_logger>(
        "async", stdout_sink, spdlog::thread_pool(),
        spdlog::async_overflow_policy::overrun_oldest);

    async_logger->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%t] %v");
    async_logger->set_level(spdlog::level::info);
    async_logger->flush_on(spdlog::level::warn);

    spdlog::set_default_logger(async_logger);
}

// ══════════════════════════════════════════════════════════
// 全局信号处理
// ══════════════════════════════════════════════════════════
static std::atomic<bool> g_stop{false};
static std::atomic<bool> g_shutdown_in_progress{false};
static std::atomic<bool> g_publish_enabled{true};
static void signal_handler(int sig) {
    spdlog::info("Received signal {}, stopping...", sig);
    g_shutdown_in_progress.store(true);
}

// ══════════════════════════════════════════════════════════
// 辅助: 解析 action_ruler.yaml → TransitionRules
// ══════════════════════════════════════════════════════════
static mc::TransitionRules parse_transition_rules(const std::string& config_dir) {
    mc::TransitionRules rules;
    std::string yaml_path = config_dir + "/action_ruler.yaml";

    ryml::Tree tree;
    try {
        tree = load_yaml_tree(yaml_path);
    } catch (const std::exception& e) {
        spdlog::error("Cannot open {}: {}", yaml_path, e.what());
        return rules;
    }

    auto root = tree.rootref();

    // common_rules
    auto common = get_node(root, "common_rules");
    if (common.readable()) {
        auto aast = get_node(common, "allow_all_switch_to");
        if (aast.readable() && aast.is_seq()) {
            for (auto child : aast.children()) {
                if (child.has_val())
                    rules.allow_all_switch_to.push_back(c4_to_str(child.val()));
            }
        }
        auto asta = get_node(common, "allow_switch_to_all");
        if (asta.readable() && asta.is_seq()) {
            for (auto child : asta.children()) {
                if (child.has_val())
                    rules.allow_switch_to_all.push_back(c4_to_str(child.val()));
            }
        }
        auto sa = get_node(common, "skip_actions");
        if (sa.readable() && sa.is_seq()) {
            for (auto child : sa.children()) {
                if (child.has_val())
                    rules.skip_actions.push_back(c4_to_str(child.val()));
            }
        }
    }

    // action_rules
    auto ar = get_node(root, "action_rules");
    if (ar.readable() && ar.is_map()) {
        for (auto action_node : ar.children()) {
            if (!action_node.has_key()) continue;
            std::string action_name(action_node.key().data(), action_node.key().size());
            auto next_actions = get_node(action_node, "next_actions");
            if (next_actions.readable() && next_actions.is_seq()) {
                for (auto target : next_actions.children()) {
                    if (target.has_val())
                        rules.action_rules[action_name].push_back(c4_to_str(target.val()));
                }
            }
        }
    }

    spdlog::info("Parsed transition rules: {} action rules", rules.action_rules.size());
    return rules;
}

// ══════════════════════════════════════════════════════════
// 辅助: 解析 action_sequence.yaml → SequenceMap
// ══════════════════════════════════════════════════════════
static mc::SequenceMap parse_sequences(const std::string& config_dir) {
    mc::SequenceMap sequences;
    std::string yaml_path = config_dir + "/action_sequence.yaml";

    ryml::Tree tree;
    try {
        tree = load_yaml_tree(yaml_path);
    } catch (const std::exception& e) {
        spdlog::warn("Cannot open {}: {} (sequences disabled)", yaml_path, e.what());
        return sequences;
    }

    auto root = tree.rootref();
    for (auto seq_node : root.children()) {
        if (!seq_node.has_key() || !seq_node.is_map()) continue;
        std::string seq_name(seq_node.key().data(), seq_node.key().size());

        mc::ActionSequence seq;
        auto actions = get_node(seq_node, "actions");
        if (actions.readable() && actions.is_seq()) {
            for (auto step_node : actions.children()) {
                if (!step_node.is_map()) continue;
                mc::SequenceStep step;
                step.action = yaml_str(get_node(step_node, "action"));
                step.duration_sec = yaml_float(get_node(step_node, "duration_sec"), 0.0f);
                if (!step.action.empty()) {
                    seq.actions.push_back(std::move(step));
                }
            }
        }
        seq.end_action = yaml_str(get_node(seq_node, "end_action"));
        sequences[seq_name] = std::move(seq);
    }

    spdlog::info("Parsed {} sequences", sequences.size());
    return sequences;
}

// ══════════════════════════════════════════════════════════
// main
// ══════════════════════════════════════════════════════════
int main(int argc, char** argv) {
    init_spdlog();

    // ── mlockall (非 WSL 环境) ──
    {
        bool is_wsl = false;
        std::ifstream pv("/proc/version");
        if (pv.is_open()) {
            std::string ver;
            std::getline(pv, ver);
            is_wsl = (ver.find("microsoft") != std::string::npos ||
                      ver.find("Microsoft") != std::string::npos);
        }
        if (is_wsl) {
            spdlog::info("mlockall skipped: WSL2 detected");
        } else {
            if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
                spdlog::warn("mlockall failed: {} (continuing without it)", strerror(errno));
            } else {
                spdlog::info("mlockall(MCL_CURRENT | MCL_FUTURE) enabled");
            }
        }
    }

    // ── 解析命令行参数 ──
    std::string config_dir;
    std::string sequence_name = "default";
    std::vector<char*> ros_argv;

    for (int i = 0; i < argc; i++) {
        if (std::strcmp(argv[i], "--configs") == 0 && i + 1 < argc) {
            config_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--sequence") == 0 && i + 1 < argc) {
            sequence_name = argv[++i];
        } else {
            ros_argv.push_back(argv[i]);
        }
    }

    // ── ROS2 初始化 ──
    int ros_argc = static_cast<int>(ros_argv.size());
    rclcpp::init(ros_argc, ros_argv.data());

    spdlog::info("=== Action Mimic C++ (Phase 7: T1 Architecture) ===");
    if (!config_dir.empty()) {
        spdlog::info("Config:     {}", config_dir);
    }
    spdlog::info("Sequence:   {}", sequence_name);

    // ── 安装信号处理 ──
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // ═══ Step 1: 创建 HAL ═══
    spdlog::info("[Step 1] Creating Ros2Hal...");
    auto hal = std::make_unique<mc::Ros2Hal>(
        "action_node_v2",
        "/aima/hal/joint/state",
        "/aima/hal/imu/state",
        "/aima/hal/joint/command"
    );
    hal->init();

    // ═══ Step 2: 注册 Runner 类型 ═══
    // 使用 register_q1_runner<T>() 将 Q1 Runner 包装为 SlotAdapterRunner
    // type 字符串必须与 action_setting.yaml 中的 type 字段一致
    spdlog::info("[Step 2] Registering runner types...");
    mc::register_q1_runner<DampingRunner>("DampingRunner");
    mc::register_q1_runner<ZeroTorqueRunner>("ZeroTorqueRunner");
    mc::register_q1_runner<HomingRunner>("HomingRunner");
    mc::register_q1_runner<MimicRunner>("MimicRunner");
    mc::register_q1_runner<MimicOpensourceV2RLController>("MimicOpensourceV2RLController");
    mc::register_q1_runner<McCoreBridgeRunner>("McCoreBridgeRunner");
    spdlog::info("Registered 6 Q1 runner types");

    // ═══ Step 3: 创建 CmdCache ═══
    spdlog::info("[Step 3] Creating CmdCache...");
    mc::CmdCache cmd_cache;

    // ═══ Step 4: 加载配置 ═══
    spdlog::info("[Step 4] Loading configuration...");
    auto slots = mc::parse_action_slots(config_dir);
    auto rules = parse_transition_rules(config_dir);
    auto sequences = parse_sequences(config_dir);

    // ═══ Step 5: 创建 ActionScheduler ═══
    spdlog::info("[Step 5] Creating ActionScheduler...");
    auto scheduler = std::make_unique<mc::ActionScheduler>(
        rules, sequences, slots, &cmd_cache, hal.get(), config_dir);
    scheduler->set_publish_enabled(&g_publish_enabled);
    // ═══ Step 6: 预加载 Runners ═══
    spdlog::info("[Step 6] Preloading runners...");
    scheduler->preload_runners();

    // ═══ Step 7: 接线三线程回调 ═══
    spdlog::info("[Step 7] Wiring thread callbacks...");
    mc::ThreadContext ctx;
    ctx.stop_flag = &g_stop;

    // Publish 回调: 读 CmdCache → HAL 发布 (500Hz)
    ctx.publish_tick = [&cmd_cache, &hal]() {
        if (!g_publish_enabled.load(std::memory_order_relaxed)) return;
        mc::CmdData cmd;
        if (cmd_cache.read(cmd)) {
            if (cmd.count > 0 && cmd.count <= mc::MAX_JOINTS) {
                hal->publish_joint_command(cmd);
            }
        }
    };

    // Control 回调: 读传感器 → Slot tick → Scheduler tick
    ctx.control_tick = [&hal, &scheduler]() {
        auto js = hal->joint_state_buffer().read();
        auto imu = hal->imu_state_buffer().read();
        scheduler->slot()->tick(js, imu);
        scheduler->tick();
    };

    // 周期查询: 返回当前 Slot 的控制周期
    ctx.get_period_ms = [&scheduler]() -> uint32_t {
        return scheduler->slot()->period_ms();
    };

    // Comm 回调: ROS2 spin (接收传感器消息)
    ctx.comm_tick = [&hal](double timeout) {
        hal->spin_once(timeout);
    };

    // ═══ Step 8: 启动线程 ═══
    spdlog::info("[Step 8] Starting threads...");

    // Comm 线程必须最先启动 (接收传感器数据)
    std::thread comm_thread(mc::comm_thread_func, &ctx);

    // 等待首帧传感器数据 (最多 120s)
    spdlog::info("Waiting for first sensor data...");
    int wait_ms = 0;
    while (wait_ms < 120000) {
        auto js = hal->joint_state_buffer().read();
        if (js.count > 0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wait_ms += 100;
    }
    if (wait_ms >= 120000) {
        spdlog::error("Timeout waiting for sensor data (120s)");
        g_stop.store(true);
        comm_thread.join();
        rclcpp::shutdown();
        return 1;
    }
    spdlog::info("Sensor data received after {}ms", wait_ms);

    // 启动 Publish + Control 线程
    std::thread pub_thread(mc::publish_thread_func, &ctx);
    std::thread ctrl_thread(mc::control_thread_func, &ctx);


    // ── 关节归位阶段 ──
    spdlog::info("[Step 10] 请求关节归位 (HOMING_DEFAULT)...");
    scheduler->request_action("HOMING_DEFAULT");
    
    // 等待归位完成 (最多 10 秒)
    {
        int homing_wait = 0;
        while (homing_wait < 10000) {
            if (scheduler->current_action() == "HOMING_DEFAULT" &&
                scheduler->slot()->is_current_done()) {
                spdlog::info("[Step 10] 关节归位完成，耗时 {}ms", homing_wait);
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            homing_wait += 100;
        }
        if (homing_wait >= 10000) {
            spdlog::warn("[Step 10] 关节归位超时 (10s)，继续启动序列");
        }
    }

    // ═══ Step 9: 自动启动序列 ═══
    spdlog::info("[Step 9] Starting sequence '{}'...", sequence_name);
    scheduler->start_sequence(sequence_name);

    // ═══ Step 10: 等待关闭信号 ═══
    spdlog::info("[Step 10] Running... (Ctrl+C to stop)");
    while (!g_shutdown_in_progress.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // ═══ 优雅关闭 ═══
    spdlog::info("Shutdown in progress...");

    // 停止序列自动推进
    scheduler->stop_sequence();

// 2. 获取当前动作
    std::string current_action = scheduler->current_action();
    spdlog::info("Current action: {}", current_action);

    // 3. 如果当前是站立状态，先执行躺下动作
    bool need_lie_down = (current_action != "ZERO_TORQUE" && 
                          current_action != "DAMPING_DEFAULT" &&
                          current_action != "LIE_FACE_UP");

    if (need_lie_down) {
        spdlog::info("Robot is standing, requesting LIE_FACE_UP...");
        scheduler->request_action("LIE_FACE_UP");

        // 等待 LIE_FACE_UP 完成 (最多 15 秒)
        int lie_wait = 0;
        while (lie_wait < 15000) {
            if (scheduler->current_action() == "LIE_FACE_UP" && 
                scheduler->slot()->is_current_done()) {
                spdlog::info("LIE_FACE_UP completed after {}ms", lie_wait);
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            lie_wait += 100;
        }

        if (lie_wait >= 15000) {
            spdlog::warn("LIE_FACE_UP timeout (15s), forcing DAMPING_DEFAULT");
        }
    }

    // 4. 切换到阻尼模式
    spdlog::info("Requesting DAMPING_DEFAULT...");
    scheduler->request_action("DAMPING_DEFAULT");

    int damping_wait = 0;
    while (damping_wait < 5000) {
        if (scheduler->current_action() == "DAMPING_DEFAULT") {
            spdlog::info("DAMPING_DEFAULT active after {}ms", damping_wait);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        damping_wait += 50;
    }

    // 5. 切换到零力矩模式
    spdlog::info("Requesting ZERO_TORQUE...");
    scheduler->request_action("ZERO_TORQUE");

    int zt_wait = 0;
    while (zt_wait < 5000) {
        if (scheduler->current_action() == "ZERO_TORQUE") {
            spdlog::info("ZERO_TORQUE active after {}ms", zt_wait);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        zt_wait += 50;
    }

    // 6. 发布零力矩命令 200ms 确保发送成功
    {
        mc::CmdData zero_torque{};
        zero_torque.count = mc::MAX_JOINTS;
        for (uint32_t i = 0; i < mc::MAX_JOINTS; ++i) {
            zero_torque.position[i] = 0.0f;
            zero_torque.effort[i] = 0.0f;
            zero_torque.kp[i] = 0.0f;
            zero_torque.kd[i] = 0.0f;
        }
        cmd_cache.write(zero_torque);
        spdlog::info("Published zero torque for 200ms");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    // 停止所有线程
    spdlog::info("Stopping threads...");
    g_stop.store(true);
    pub_thread.join();
    ctrl_thread.join();
    comm_thread.join();

    // ROS2 清理
    spdlog::info("Shutting down ROS2...");
    rclcpp::shutdown();

    spdlog::info("=== Action Mimic C++ (Phase 7) shutdown complete ===");
    return 0;
}
