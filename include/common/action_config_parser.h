#pragma once
#include "common/config_types.h"
#include <string>

namespace mc {

// 解析 action_setting.yaml，返回 ActionSlotsMap
// config_dir: 配置文件所在目录（用于相对路径解析）
ActionSlotsMap parse_action_slots(const std::string& config_dir);

}  // namespace mc
