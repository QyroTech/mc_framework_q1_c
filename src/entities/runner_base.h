#pragma once
#include "shared_types.h"
#include "joint_command_buffer.h"
#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <unordered_map>
#include <cstddef>
#include <spdlog/spdlog.h>

// ── RunnerBase: 所有 Runner 的虚基类 ──
// 对标 Python robot_mc_fw/runner.py RunnerBase
// 生命周期: configure → init → pre_run_once → run(循环) → after_exit
class RunnerBase {
public:
    virtual ~RunnerBase() = default;

    // ── 生命周期 ─────────────────────────────────
    // 加载 YAML 配置, 初始化内部状态 (不依赖传感器数据)
    virtual void configure(const std::string& yaml_path,
                           const std::string& config_dir) = 0;

    // 初始化策略/模型 (创建 ONNX session 等)
    virtual void init() = 0;

    // 过渡后首次 run() 前调用一次: 记录起始位置, 首帧推理等
    virtual void pre_run_once(const JointStateCache& js,
                              const IMUStateCache& imu) = 0;

    // 周期控制循环: 读取传感器, 计算命令, 写入 cmd_buf
    virtual void run(const JointStateCache& js,
                     const IMUStateCache& imu,
                     JointCommandBuffer& cmd_buf) = 0;

    // ── 过渡门控 ─────────────────────────────────
    // 此 runner 是否可以退出? (如 MimicPolicy 是否播放完毕)
    virtual bool exit_check() const { return true; }

    // 能否进入此 runner? (如 ONNX 模型是否加载成功)
    virtual bool enter_check() const { return true; }

    // 退出后清理 (释放 session, 重置状态等)
    virtual void after_exit() {}

    // ── 元数据 ───────────────────────────────────
    virtual std::string name() const = 0;

    // 此 runner 控制哪些关节 (用于多 runner 合并判定)
    virtual std::vector<std::string> owned_joints() const = 0;

    // 控制周期 (ms) — 由 ActionManager 从 YAML 设置
    virtual int period_ms() const { return yaml_period_ms_; }
    void set_period_ms(int ms) { yaml_period_ms_ = ms; }

    // 过渡混合时长 (秒), 0 = 无混合
    virtual float transition_duration() const { return 0.0f; }

    // 通知新 runner: 上一个 runner 的名字 (用于特殊过渡逻辑)
    virtual void set_prev_runner_name(const std::string& /*name*/) {}

    // 类型哈希 (对标 Python hash(class.__name__))
    // 用于 same-class 检测: 同类型 runner 过渡时不需要 exit+enter
    virtual size_t type_hash() const = 0;

    // ── Setters ──────────────────────────────────
    void set_name(const std::string& n) { name_ = n; }
    void set_cfg_path(const std::string& p) { cfg_path_ = p; }
    const std::string& cfg_path() const { return cfg_path_; }

    // 设置动作名称 (由 ActionManager 从 action_setting.yaml 的 key 提取)
    // 子类可在 configure_impl() 中使用 action_name_ 查找动作相关配置
    void set_action_name(const std::string& n) { action_name_ = n; }
    const std::string& action_name() const { return action_name_; }

    // Motion 参数 (由 ActionManager 从 action_setting.yaml 注入)
    void set_motion_name(const std::string& n) { motion_name_ = n; }
    const std::string& motion_name() const { return motion_name_; }

    void set_model_path(const std::string& p) { model_path_ = p; }
    const std::string& model_path() const { return model_path_; }

    void set_trajectory_path(const std::string& p) { trajectory_path_ = p; }
    const std::string& trajectory_path() const { return trajectory_path_; }

protected:
    std::string name_;
    std::string cfg_path_;
    std::string action_name_;  // 动作名称 (如 "STAND_UP", "LIE_FACE_UP")
    std::string motion_name_;  // motion 名称 (如 "LYING_FACE_UP_GET_UP_OS")
    std::string model_path_;   // ONNX 模型路径
    std::string trajectory_path_;  // NPZ 轨迹路径
    int yaml_period_ms_ = 2;  // 由 ActionManager 从 YAML 设置, 默认 2ms
};

// ── 类型哈希辅助宏 ──
// 用法: 在 Runner 子类中写 RUNNER_TYPE_HASH(ClassName)
#define RUNNER_TYPE_HASH(ClassName) \
    size_t type_hash() const override { \
        static const size_t h = std::hash<std::string>{}(#ClassName); \
        return h; \
    }

// ── Runner 工厂 ──
using RunnerFactory = std::function<std::unique_ptr<RunnerBase>()>;

// 全局 runner 注册表
inline std::unordered_map<std::string, RunnerFactory>& runner_registry() {
    static std::unordered_map<std::string, RunnerFactory> reg;
    return reg;
}

inline void register_runner(const std::string& name, RunnerFactory factory) {
    runner_registry()[name] = std::move(factory);
    spdlog::info("[RUNNER] Registered: {}", name);
}

inline std::unique_ptr<RunnerBase> create_runner(const std::string& name) {
    auto& reg = runner_registry();
    auto it = reg.find(name);
    if (it == reg.end()) {
        spdlog::error("[RUNNER] Unknown runner type: {}", name);
        return nullptr;
    }
    return it->second();
}

// 自动注册辅助
struct RunnerRegistrar {
    RunnerRegistrar(const std::string& name, RunnerFactory factory) {
        register_runner(name, std::move(factory));
    }
};

#define REGISTER_RUNNER(ClassName) \
    static RunnerRegistrar _reg_##ClassName( \
        #ClassName, []() -> std::unique_ptr<RunnerBase> { \
            return std::make_unique<ClassName>(); \
        })
