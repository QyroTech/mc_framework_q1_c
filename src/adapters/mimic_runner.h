#pragma once
#include "strategy_runner_base.h"
#include "unified_policy.h"
#include "face_up_policy.h"
#include "posture.h"
#include "inference.h"
#include "policy_config_parser.h"
#include <memory>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// MimicRunner: 包裹 UnifiedPolicy (face_down) + FaceUpPolicy (face_up)
// 继承 StrategyRunnerBase, run() 由基类 final 提供
// 姿态检测在 pre_run_once_impl 中完成
// 50Hz→500Hz 线性插值由基类 use_interpolation 分支处理
// ═══════════════════════════════════════════════════════
class MimicRunner : public StrategyRunnerBase {
public:
    MimicRunner() = default;
    RUNNER_TYPE_HASH(MimicRunner)

    std::string name() const override { return "MimicRunner"; }

    bool exit_check() const override {
        if (!policy_ready_) return true;
        return adapter_.is_finished();
    }

    bool enter_check() const override {
        return true;  // 总是可以进入 (策略延迟到 pre_run_once 创建)
    }

protected:
    // ── 解析 face_down / face_up 模型和轨迹路径 ──
    void configure_impl(const std::string& /*yaml_path*/,
                        const std::string& /*yaml_dir*/) override {
        ryml::Tree tree;
        try { tree = load_yaml_tree(cfg_path_); }
        catch (const std::exception& e) {
            spdlog::error("[MimicRunner] cannot open: {}", e.what());
            return;
        }
        auto root = tree.rootref();

        auto standup = get_node(root, "StandUpConfig");
        if (standup.readable()) {
            auto mimic = get_node(standup, "mimic");
            if (mimic.readable()) {
                auto fd = get_node(mimic, "face_down");
                if (fd.readable()) {
                    face_down_model_ = resolve_path_(fd, "model_path");
                    face_down_traj_  = resolve_path_(fd, "trajectory_path");
                }
                auto fu = get_node(mimic, "face_up");
                if (fu.readable()) {
                    face_up_model_ = resolve_path_(fu, "model_path");
                    face_up_traj_  = resolve_path_(fu, "trajectory_path");
                }
            }
        }

        spdlog::info("[MimicRunner] face_down: model={} traj={}", face_down_model_.empty() ? "<not configured>" : "...", face_down_traj_.empty() ? "<not configured>" : "...");
        spdlog::info("[MimicRunner] face_up: model={} traj={}", face_up_model_.empty() ? "<not configured>" : "...", face_up_traj_.empty() ? "<not configured>" : "...");
    }

    // ── 预加载两个 ONNX session (启动时加载，消除切换延迟) ──
    void init_impl() override {
        if (!face_down_model_.empty()) {
            spdlog::info("[MimicRunner] preloading face_down ONNX...");
            fd_session_ = std::make_unique<ONNXAsyncSession>(face_down_model_);
        }
        if (!face_up_model_.empty()) {
            spdlog::info("[MimicRunner] preloading face_up ONNX...");
            fu_session_ = std::make_unique<ONNXAsyncSession>(face_up_model_);
        }
    }

    // ── 构建 stub adapter (pre_run_once_impl 中替换为真实策略) ──
    PolicyAdapter build_adapter() override {
        PolicyAdapter a;
        // 空 compute: 返回空 vector (pre_run_once 之前不会真正调用)
        a.compute = [](const JointStateCache&, const IMUStateCache&) {};
        a.target_pos = [this]() -> const std::vector<float>& { return cfg_.default_pos; };
        a.get_kps = [this]() -> const std::vector<float>& { return cfg_.kps; };
        a.get_kds = [this]() -> const std::vector<float>& { return cfg_.kds; };
        a.is_finished = []() { return false; };
        a.reset = [](const std::vector<float>&) {};
        a.reset_with_warmup = [](const std::vector<float>&, const JointStateCache&, const IMUStateCache&) {
            return true;
        };
        // is_ready = false: pre_run_once 之前 run() 会走 write_hold
        a.is_ready = [this]() { return policy_ready_; };
        return a;
    }

    // ── pre_run_once: 检测姿态 → 选择预加载 session + 创建策略 → 首帧推理 ──
    void pre_run_once_impl(const JointStateCache& js,
                           const IMUStateCache& imu) override {
        auto posture = detect_posture(imu);
        is_face_up_ = (posture == LYING_FACE_UP);

        std::string traj_path;
        if (is_face_up_) {
            traj_path = face_up_traj_;
            session_ = fu_session_.get();
            spdlog::info("[MimicRunner] posture=face_up (session preloaded)");
        } else {
            traj_path = face_down_traj_;
            session_ = fd_session_.get();
            spdlog::info("[MimicRunner] posture=face_down (session preloaded)");
        }

        if (!session_ || traj_path.empty()) {
            spdlog::error("[MimicRunner] missing preloaded session or trajectory path");
            return;
        }

        if (is_face_up_) {
            if (!face_up_policy_.load_csv(traj_path)) {
                spdlog::error("[MimicRunner] failed to load face_up csv: {}", traj_path);
                return;
            }
            face_up_policy_.init(session_, cfg_);
            face_up_policy_.reset(pre_target_pos_, js, imu);
        } else {
            // 从 YAML 解析 PolicyConfig (替代硬编码)
            ryml::Tree tree = load_yaml_tree(cfg_path_);
            auto root = tree.rootref();
            auto standup = get_node(root, "StandUpConfig");
            auto mimic_node = get_node(standup, "mimic");
            auto fd = get_node(mimic_node, "face_down");
            auto pc = parse_policy_config(fd, yaml_dir_);
            pc.robot = cfg_;

            mimic_policy_ = std::make_unique<UnifiedPolicy>();
            mimic_policy_->init(session_, pc);
            mimic_policy_->load_trajectory(traj_path);
            mimic_policy_->reset(pre_target_pos_, js, imu);
        }

        policy_ready_ = true;

        // 替换 stub adapter 为真实策略
        adapter_ = build_real_adapter_();

        // 初始化插值起点: prev_interp_ = 当前策略输出
        prev_interp_ = adapter_.target_pos();
    }

    // ── after_exit: 清理策略状态 (保留预加载 session) ──
    void after_exit_impl() override {
        mimic_policy_.reset();
        session_ = nullptr;  // 仅清空借用指针，预加载 session 保留
        policy_ready_ = false;
    }

    // ── session 保留 (预加载，不随 after_exit 销毁) ──
    bool session_lifecycle() const override { return true; }

    // ── 50Hz→500Hz 线性插值 ──
    bool use_interpolation() const override { return true; }

    float get_transition_duration() const override { return 0.0f; }

private:
    // 根据当前姿态构建真实 adapter
    PolicyAdapter build_real_adapter_() {
        PolicyAdapter a;
        if (is_face_up_) {
            auto* p = &face_up_policy_;
            a.compute = [p](const JointStateCache& js, const IMUStateCache& imu) {
                p->compute(js, imu);
            };
            a.target_pos = [p]() -> const std::vector<float>& {
                return p->_last_target_pos;
            };
            a.get_kps = [this]() -> const std::vector<float>& { return cfg_.kps; };
            a.get_kds = [this]() -> const std::vector<float>& { return cfg_.kds; };
            a.is_finished = [p]() { return p->is_finished(); };
            a.reset = [p](const std::vector<float>& cmd) { p->reset(cmd); };
            a.reset_with_warmup = [p](const std::vector<float>& cmd,
                                      const JointStateCache& js,
                                      const IMUStateCache& imu) {
                return p->reset(cmd, js, imu);
            };
        } else {
            auto* p = mimic_policy_.get();
            a.compute = [p](const JointStateCache& js, const IMUStateCache& imu) {
                p->compute(js, imu);
            };
            a.target_pos = [p]() -> const std::vector<float>& {
                return p->last_target_pos();
            };
            a.get_kps = [this]() -> const std::vector<float>& { return cfg_.kps; };
            a.get_kds = [this]() -> const std::vector<float>& { return cfg_.kds; };
            a.is_finished = [p]() { return p->is_finished(); };
            a.reset = [p](const std::vector<float>& cmd) { p->reset(cmd); };
            a.reset_with_warmup = [p](const std::vector<float>& cmd,
                                      const JointStateCache& js,
                                      const IMUStateCache& imu) {
                return p->reset(cmd, js, imu);
            };
        }
        return a;
    }

    // 从 YAML 节点解析相对路径
    std::string resolve_path_(ryml::ConstNodeRef parent, const char* key) {
        auto node = get_node(parent, key);
        if (!node.readable()) return {};
        auto p = yaml_str(node);
        if (!p.empty() && p[0] != '/')
            p = yaml_dir_ + "/" + p;
        return p;
    }

    // ── MimicRunner 专属状态 ──
    std::string face_down_model_, face_down_traj_;
    std::string face_up_model_, face_up_traj_;

    // 预加载 ONNX session (init_impl 创建，析构时销毁)
    std::unique_ptr<ONNXAsyncSession> fd_session_;
    std::unique_ptr<ONNXAsyncSession> fu_session_;

    // 当前借用的 session 指针 (pre_run_once 中选择)
    ONNXAsyncSession* session_ = nullptr;

    std::unique_ptr<UnifiedPolicy> mimic_policy_;
    FaceUpPolicy face_up_policy_;
    bool is_face_up_ = false;
    bool policy_ready_ = false;
};


