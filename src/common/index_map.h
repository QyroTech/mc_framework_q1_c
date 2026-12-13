#pragma once
#include <vector>
#include <string>
#include <algorithm>

// ═══════════════════════════════════════════════════════
// IndexMap: 预计算的双向索引映射
// 在 pre_run_once() 时构建一次，消灭热路径中的 std::find
// ═══════════════════════════════════════════════════════
struct IndexMap {
    // config_for_sensor[sensor_idx] → config_idx (-1 if not found)
    // sensor_for_config[config_idx] → sensor_idx (-1 if not found)
    std::vector<int> config_for_sensor;
    std::vector<int> sensor_for_config;

    // 构建双向索引映射
    // sensor_names: 传感器关节名列表（来自 JointStateCache.names）
    // config_names: 配置关节名列表（来自 RobotConfig.joint_names）
    static IndexMap build(const std::vector<std::string>& sensor_names,
                          const std::vector<std::string>& config_names) {
        IndexMap map;
        int n_sensor = static_cast<int>(sensor_names.size());
        int n_config = static_cast<int>(config_names.size());

        // config_for_sensor: 对每个传感器关节，找它在配置中的索引
        map.config_for_sensor.resize(n_sensor, -1);
        for (int i = 0; i < n_sensor; ++i) {
            auto it = std::find(config_names.begin(), config_names.end(), sensor_names[i]);
            if (it != config_names.end()) {
                map.config_for_sensor[i] = static_cast<int>(std::distance(config_names.begin(), it));
            }
        }

        // sensor_for_config: 对每个配置关节，找它在传感器中的索引
        map.sensor_for_config.resize(n_config, -1);
        for (int i = 0; i < n_config; ++i) {
            auto it = std::find(sensor_names.begin(), sensor_names.end(), config_names[i]);
            if (it != sensor_names.end()) {
                map.sensor_for_config[i] = static_cast<int>(std::distance(sensor_names.begin(), it));
            }
        }

        return map;
    }
};
