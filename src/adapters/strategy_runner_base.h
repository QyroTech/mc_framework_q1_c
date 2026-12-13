#pragma once
#include "runner_base.h"
#include "robot_config.h"
#include "policy_adapter.h"
#include "pipeline.h"
#include "index_map.h"
#include <spdlog/spdlog.h>
#include <algorithm>

// ═══════════════════════════════════════════════════════
// StrategyRunnerBase: 策略型 Runner 统一基类
// run() 标记 final，子类只覆盖 hook 方法
// Pipeline: extract → check → compute → write
// ═══════════════════════════════════════════════════════
class StrategyRunnerBase : public RunnerBase {
protected:
    // ── 子类 hook ─────────────────────────────────
    // 解析 runner 专属 YAML 字段
    virtual void configure_impl(const std::string& /*yaml_path*/,
                                const std::string& /*yaml_dir*/) {}
    // 初始化策略/模型 (build_adapter 之前调用, 确保指针有效)
    virtual void init_impl() {}
    // 构建策略适配器 (必须实现)
    virtual PolicyAdapter build_adapter() = 0;
    // pre_run_once 中 IndexMap 构建后的 hook
    virtual void pre_run_once_impl(const JointStateCache& /*js*/,
                                   const IMUStateCache& /*imu*/) {}
    // after_exit 中的清理 hook
    virtual void after_exit_impl() {}

    // ONNX session 生命周期: true=保留, false=销毁
    virtual bool session_lifecycle() const { return true; }
    // 过渡是否使用 smoothstep (否则 linear)
    virtual bool use_smoothstep_transition() const { return false; }
    // 是否使用 50Hz→500Hz 插值 (MimicRunner)
    virtual bool use_interpolation() const { return false; }
    // 过渡时长 (秒)
    virtual float get_transition_duration() const { return 0.0f; }
    // 推理频率: 返回 policy_update_interval (500Hz / N = 推理频率)
    // 默认 10 → 50Hz, 子类可覆盖 (如 5 → 100Hz)
    virtual int get_policy_update_interval() const { return 10; }

    // 每个 cycle 开始前的 hook (如速度命令同步)
    virtual void pre_cycle_hook() {}
    // 安全检查 (如 gravity guard), 返回 false 则本 cycle 跳过
    virtual bool pre_cycle_check() { return true; }

public:
    // ── 生命周期 (final) ──────────────────────────
    void configure(const std::string& yaml_path,
                   const std::string& config_dir) final {
        auto slash = yaml_path.find_last_of('/');
        yaml_dir_ = (slash != std::string::npos)
            ? yaml_path.substr(0, slash) : config_dir;
        cfg_path_ = yaml_path;

        try {
            auto ycfg = YamlConfig::from_yaml(yaml_path);
            cfg_ = RobotConfig::from_yaml(ycfg);
        } catch (const std::exception& e) {
            spdlog::error("[{}] configure: {}", name(), e.what());
        }

        configure_impl(yaml_path, yaml_dir_);
    }

    void init() final {
        init_impl();                   // 先创建 policy/session
        adapter_ = build_adapter();    // 再构建 adapter (lambda 捕获有效指针)
        spdlog::info("[{}] init done", name());
    }

    void pre_run_once(const JointStateCache& js,
                      const IMUStateCache& imu) final {
        // 构建 IndexMap: 传感器 ↔ 配置关节双向索引映射
        idx_map_ = IndexMap::build(js.names, cfg_.joint_names);

        // 分配过渡状态: pre_target_pos / pre_kps / pre_kds
        int n_cfg = static_cast<int>(cfg_.joint_names.size());
        pre_target_pos_.assign(n_cfg, 0.0f);
        pre_kps_ = cfg_.kps;
        pre_kds_ = cfg_.kds;
        for (int i = 0; i < n_cfg; ++i) {
            int si = idx_map_.sensor_for_config[i];
            if (si >= 0 && si < static_cast<int>(js.positions.size()))
                pre_target_pos_[i] = js.positions[si];
            else
                pre_target_pos_[i] = cfg_.default_pos[i];
        }

        pre_run_once_impl(js, imu);
        spdlog::info("[{}] pre_run_once: idx_map built ({} sensors, {} config)",
                     name(), js.names.size(), cfg_.joint_names.size());
    }

    void run(const JointStateCache& js,
             const IMUStateCache& imu,
             JointCommandBuffer& cmd_buf) final {
        // 1. Pre-cycle hook
        pre_cycle_hook();

        // 2. Extract joint state
        pipeline::extract_joint_state(js, cur_pos_, cur_vel_);

        // 3. Safety check (e.g. gravity guard → damping)
        if (!pre_cycle_check()) {
            pipeline::write_damping_all(js.names, cur_pos_, cur_vel_, 5.0f, cmd_buf);
            return;
        }

        // 4. Policy ready?
        if (!adapter_.is_ready()) {
            pipeline::write_hold(idx_map_, js.names, cur_pos_, cur_vel_,
                                 pre_target_pos_, pre_kps_, pre_kds_, cmd_buf);
            return;
        }

        // 5. Decimated compute (every policy_update_interval_ ticks)
        int interval = get_policy_update_interval();
        if (tick_ % interval == 0) {
            adapter_.compute(js, imu);
            // Update interpolation anchor so next 10 ticks interpolate
            // from THIS target to the NEXT one (not always from initial)
            if (use_interpolation()) {
                prev_interp_ = adapter_.target_pos();
            }
        }

        // 6. Get policy outputs
        const auto& targets = adapter_.target_pos();
        const auto& kps = adapter_.get_kps();
        const auto& kds = adapter_.get_kds();

        // 7. Write commands (three modes)
        float trans_dur = get_transition_duration();
        if (use_interpolation() && trans_dur <= 0.0f) {
            // MimicRunner: Hz→500Hz interpolation
            int interval = get_policy_update_interval();
            float ratio = static_cast<float>(tick_ % interval)
                        / interval;
            pipeline::interpolate_and_write(idx_map_, js.names, cur_pos_, cur_vel_,
                                             prev_interp_, targets, kps, kds,
                                             ratio, cmd_buf);
        } else if (trans_dur > 0.0f && transition_tick_ * (period_ms() / 1000.0f) < trans_dur) {
            // Transition blend (smoothstep or linear)
            float t = std::min(1.0f,
                transition_tick_ * (period_ms() / 1000.0f) / trans_dur);
            float ratio = use_smoothstep_transition() ? pipeline::smoothstep(t) : t;
            pipeline::blend_and_write(idx_map_, js.names, cur_pos_, cur_vel_,
                                       pre_target_pos_, pre_kps_, pre_kds_,
                                       targets, kps, kds, ratio, cmd_buf);
            transition_tick_++;
        } else {
            // Direct output (no transition)
            pipeline::map_to_pd_commands(idx_map_, js.names, cur_pos_, cur_vel_,
                                          targets, kps, kds,
                                          cfg_.default_pos, cfg_.kds, cmd_buf);
        }

        // 8. Advance tick (decimation counter always advances)
        tick_++;
    }

    void after_exit() final {
        tick_ = 0;
        transition_tick_ = 0;
        pre_target_pos_.clear();
        pre_kps_.clear();
        pre_kds_.clear();
        adapter_.on_after_exit();
        after_exit_impl();
        spdlog::info("[{}] after_exit", name());
    }

    // ── Metadata ──────────────────────────────────
    std::vector<std::string> owned_joints() const override {
        return cfg_.joint_names;
    }

    float transition_duration() const override {
        return get_transition_duration();
    }

protected:
    // ── Shared state ──────────────────────────────
    RobotConfig cfg_;
    std::string yaml_dir_;
    std::string cfg_path_;
    PolicyAdapter adapter_;
    IndexMap idx_map_;

    int tick_ = 0;                          // decimation counter
    int policy_update_interval_ = 10;        // 500Hz / 50Hz

    // Transition state
    int transition_tick_ = 0;
    std::vector<float> pre_target_pos_;
    std::vector<float> pre_kps_;
    std::vector<float> pre_kds_;

    // Per-cycle scratch (avoid reallocation)
    std::vector<float> cur_pos_;
    std::vector<float> cur_vel_;

    // MimicRunner interpolation
    std::vector<float> prev_interp_;
};
