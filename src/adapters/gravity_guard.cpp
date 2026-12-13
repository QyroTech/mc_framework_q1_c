#include "gravity_guard.h"
#include <fstream>
#include <sstream>
#include <cmath>
#include <spdlog/spdlog.h>
#include <algorithm>

void GravityGuard::load(const std::string& csv_path, float threshold_deg, int count_threshold) {
    if (csv_path.empty()) {
        spdlog::warn("[GRAVITY_GUARD] empty path, disabled");
        enabled_ = false;
        return;
    }

    std::ifstream file(csv_path);
    if (!file.is_open()) {
        spdlog::warn("[GRAVITY_GUARD] cannot open {}, disabled", csv_path);
        enabled_ = false;
        return;
    }

    reference_.clear();
    std::string line;

    // 跳过表头 (如果有)
    if (std::getline(file, line)) {
        // 检查是否包含 "gx" 或 "x" 等表头标记
        if (line.find("gx") != std::string::npos ||
            line.find("x") != std::string::npos ||
            line.find("frame") != std::string::npos ||
            (!line.empty() && !std::isdigit(line[0]) && line[0] != '-' && line[0] != '+')) {
            // 是表头, 跳过
            // 检测列数: 如果包含 "frame_id" 或逗号分隔后有 4 个字段, 则为 4 列格式
            std::stringstream hdr_ss(line);
            std::string hdr_token;
            int hdr_cols = 0;
            while (std::getline(hdr_ss, hdr_token, ',')) hdr_cols++;
            if (hdr_cols == 4) skip_first_col_ = true;
        } else {
            // 不是表头, 解析这行
            std::stringstream ss(line);
            std::string t0, t1, t2;
            Vec3 v{};
            try {
                if (skip_first_col_) {
                    // 4 列格式: 跳过第一列 (frame_id)
                    std::string skip;
                    std::getline(ss, skip, ',');
                }
                if (std::getline(ss, t0, ',') &&
                    std::getline(ss, t1, ',') &&
                    std::getline(ss, t2, ',')) {
                    v[0] = std::stof(t0);
                    v[1] = std::stof(t1);
                    v[2] = std::stof(t2);
                    reference_.push_back(v);
                }
            } catch (...) {}
        }
    }

    // 读取剩余行
    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::stringstream ss(line);
        std::string token;
        Vec3 v{};

        try {
            if (skip_first_col_) {
                // 4 列格式: 跳过第一列 (frame_id)
                std::string skip;
                std::getline(ss, skip, ',');
            }
            if (std::getline(ss, token, ',')) v[0] = std::stof(token);
            if (std::getline(ss, token, ',')) v[1] = std::stof(token);
            if (std::getline(ss, token, ',')) v[2] = std::stof(token);
            reference_.push_back(v);
        } catch (const std::exception& e) {
            spdlog::warn("[GRAVITY_GUARD] parse error: {}", e.what());
        }
    }

    if (reference_.empty()) {
        spdlog::warn("[GRAVITY_GUARD] empty reference, disabled");
        enabled_ = false;
        return;
    }

    // 设置阈值
    float clamped_deg = std::max(0.0f, std::min(threshold_deg, 180.0f));
    threshold_cos_ = std::cos(clamped_deg * M_PI / 180.0f);
    count_threshold_ = std::max(1, count_threshold);
    deviation_count_ = 0;
    enabled_ = true;

    spdlog::info("[GRAVITY_GUARD] loaded: frames={}", reference_.size());
}

void GravityGuard::reset() {
    deviation_count_ = 0;
}

bool GravityGuard::detect(const Vec3& current_gravity, int frame) {
    if (!enabled_ || reference_.empty()) {
        return false;
    }

    Vec3 ref = reference_at(frame);

    if (!valid_vec(current_gravity) || !valid_vec(ref)) {
        return false;
    }

    // 计算归一化向量
    float cur_norm = std::sqrt(current_gravity[0]*current_gravity[0] +
                               current_gravity[1]*current_gravity[1] +
                               current_gravity[2]*current_gravity[2]);
    float ref_norm = std::sqrt(ref[0]*ref[0] + ref[1]*ref[1] + ref[2]*ref[2]);

    if (cur_norm < 1e-6f || ref_norm < 1e-6f) {
        return false;
    }

    // 点积 = cos(angle)
    float dot = (current_gravity[0]*ref[0] +
                 current_gravity[1]*ref[1] +
                 current_gravity[2]*ref[2]) / (cur_norm * ref_norm);

    // 钳位到 [-1, 1]
    dot = std::max(-1.0f, std::min(1.0f, dot));

    if (dot < threshold_cos_) {
        // 角度超过阈值
        deviation_count_++;
        if (deviation_count_ >= count_threshold_) {
            float angle_deg = std::acos(dot) * 180.0f / M_PI;
            spdlog::warn("[GRAVITY_GUARD] deviation: frame={}, angle={:.2f}deg > threshold",
                        frame, angle_deg);
            return true;
        }
    } else {
        // 角度在阈值内, 重置计数
        deviation_count_ = 0;
    }

    return false;
}

bool GravityGuard::valid_vec(const Vec3& v) const {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) &&
           (v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) > 1e-6f;
}

Vec3 GravityGuard::reference_at(int frame) const {
    if (reference_.empty()) {
        return {0.0f, 0.0f, 0.0f};
    }
    int idx = std::max(0, std::min(frame, static_cast<int>(reference_.size()) - 1));
    return reference_[idx];
}
