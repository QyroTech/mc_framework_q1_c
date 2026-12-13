#pragma once
#include "config_parser.h"
#include "policy_config_types.h"
#include <set>
#include <string>
#include <spdlog/spdlog.h>

// ═══════════════════════════════════════════════════════
// parse_policy_config: YAML → PolicyConfig
//
// Reads the `policy:` section from a YAML node and returns
// a fully populated PolicyConfig struct.  Missing fields
// fall back to PolicyConfig defaults so the function is
// safe to call on any node (even one without a policy: key).
// ═══════════════════════════════════════════════════════
inline PolicyConfig parse_policy_config(ryml::ConstNodeRef node,
                                        const std::string& /*yaml_dir*/) {
    PolicyConfig pc;

    auto policy = get_node(node, "policy");
    if (!policy.readable()) {
        spdlog::warn("[parse_policy_config] no 'policy:' section found, using defaults");
        return pc;
    }

    // ── 核心参数 ──
    pc.obs_dim    = yaml_int(get_node(policy, "obs_dim"), 72);
    pc.hist_len   = yaml_int(get_node(policy, "hist_len"), 10);
    pc.action_dim = yaml_int(get_node(policy, "action_dim"), 22);
    pc.obs_clip   = yaml_float(get_node(policy, "obs_clip"), 18.0f);
    pc.action_clip = yaml_float(get_node(policy, "action_clip"), 18.0f);

    // imu_mode: gravity_proj | euler
    auto imu_str = yaml_str(get_node(policy, "imu_mode"), "gravity_proj");
    pc.imu_mode = (imu_str == "euler") ? PolicyConfig::EULER
                                       : PolicyConfig::GRAVITY_PROJ;

    pc.ang_vel_scale       = yaml_float(get_node(policy, "ang_vel_scale"), 1.0f);
    pc.dof_pos_scale       = yaml_float(get_node(policy, "dof_pos_scale"), 1.0f);
    pc.dof_vel_scale_override = yaml_float(get_node(policy, "dof_vel_scale"), -1.0f);
    pc.has_command         = yaml_bool(get_node(policy, "has_command"), false);
    pc.command_lin_scale   = yaml_float(get_node(policy, "command_lin_scale"), 1.0f);
    pc.command_ang_scale   = yaml_float(get_node(policy, "command_ang_scale"), 1.0f);

    // ── obs_index ──
    auto oi = get_node(policy, "obs_index");
    if (oi.readable()) {
        pc.obs_index.imu_omega = yaml_int(get_node(oi, "imu_omega"), 0);
        pc.obs_index.imu_repr  = yaml_int(get_node(oi, "imu_repr"), 3);
        pc.obs_index.command   = yaml_int(get_node(oi, "command"), -1);
        pc.obs_index.pattern   = yaml_int(get_node(oi, "pattern"), -1);
        pc.obs_index.pos       = yaml_int(get_node(oi, "pos"), 6);
        pc.obs_index.vel       = yaml_int(get_node(oi, "vel"), 28);
        pc.obs_index.action    = yaml_int(get_node(oi, "action"), 50);
        pc.obs_index.cpg       = yaml_int(get_node(oi, "cpg"), -1);
    }

    // ── constant_pattern / constant_cpg / skip_action_joints ──
    auto cp = get_node(policy, "constant_pattern");
    if (cp.readable()) pc.constant_pattern = yaml_float_list(cp);

    auto cc = get_node(policy, "constant_cpg");
    if (cc.readable()) pc.constant_cpg = yaml_float_list(cc);

    auto saj = get_node(policy, "skip_action_joints");
    if (saj.readable() && saj.is_seq()) {
        for (auto c : saj.children()) {
            if (c.has_val()) {
                try { pc.skip_action_joints.insert(std::stoi(c4_to_str(c.val()))); }
                catch (...) {}
            }
        }
    }

    // ── trajectory ──
    auto traj = get_node(policy, "trajectory");
    if (traj.readable()) {
        auto mode_str = yaml_str(get_node(traj, "mode"), "none");
        if (mode_str == "reference")       pc.traj_mode = PolicyConfig::TRAJ_REFERENCE;
        else if (mode_str == "lookahead")  pc.traj_mode = PolicyConfig::TRAJ_LOOKAHEAD;
        else                               pc.traj_mode = PolicyConfig::TRAJ_NONE;

        pc.traj_cols      = yaml_int(get_node(traj, "cols"), 32);
        pc.traj_window    = yaml_int(get_node(traj, "window"), 20);
        pc.traj_lookahead = yaml_int(get_node(traj, "lookahead"), 10);
        pc.csv_skip_header = yaml_bool(get_node(traj, "csv_skip_header"), false);
    }

    // ── onnx ──
    auto onnx = get_node(policy, "onnx");
    if (onnx.readable()) {
        auto m = yaml_str(get_node(onnx, "mode"), "single");
        pc.onnx_mode = (m == "dual") ? PolicyConfig::DUAL_INPUT
                                     : PolicyConfig::SINGLE_INPUT;
    }

    // ── output ──
    auto out = get_node(policy, "output");
    if (out.readable()) {
        auto tm = yaml_str(get_node(out, "trans_mode"), "none");
        if (tm == "mimic")        pc.trans_mode = PolicyConfig::TRANS_MIMIC;
        else if (tm == "boxing")  pc.trans_mode = PolicyConfig::TRANS_BOXING;
        else                      pc.trans_mode = PolicyConfig::TRANS_NONE;

        pc.trans_window_frames = yaml_float(get_node(out, "trans_window_frames"), 20.0f);
        pc.torque_clip = yaml_bool(get_node(out, "torque_clip"), false);

        auto bj = get_node(out, "big_joints");
        if (bj.readable() && bj.is_seq()) {
            for (auto c : bj.children()) {
                if (c.has_val()) {
                    try { pc.big_joints.insert(std::stoi(c4_to_str(c.val()))); }
                    catch (...) {}
                }
            }
        }

        auto sj = get_node(out, "small_joints");
        if (sj.readable() && sj.is_seq()) {
            for (auto c : sj.children()) {
                if (c.has_val()) {
                    try { pc.small_joints.insert(std::stoi(c4_to_str(c.val()))); }
                    catch (...) {}
                }
            }
        }

        auto fm = yaml_str(get_node(out, "finish_mode"), "csv_end");
        pc.finish_mode = (fm == "never") ? PolicyConfig::FINISH_NEVER
                                         : PolicyConfig::FINISH_CSV_END;
    }

    spdlog::info("[parse_policy_config] obs_dim={} hist_len={} action_dim={} imu_mode={} "
                 "traj_mode={} onnx_mode={} trans_mode={} finish_mode={}",
                 pc.obs_dim, pc.hist_len, pc.action_dim,
                 (pc.imu_mode == PolicyConfig::EULER ? "euler" : "gravity_proj"),
                 (int)pc.traj_mode, (int)pc.onnx_mode, (int)pc.trans_mode,
                 (int)pc.finish_mode);

    return pc;
}
