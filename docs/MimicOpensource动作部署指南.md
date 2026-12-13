# MimicOpensource 动作部署指南

本文档说明如何为系统添加一个基于 `MimicOpensourceV2RLController` 的新动作（如起身、躺下等 ONNX 推理 + NPZ 轨迹跟踪动作）。

## 前置条件

- **配套训练框架**: 如需自行训练 RL 策略模型，请参考 [qyro_rl_mjlab](https://github.com/QyroTech/qyro_rl_mjlab) — 适配本框架的开源训练框架，支持 MuJoCo 仿真环境，可直接导出 ONNX 模型 + NPZ 轨迹。
- 已训练好的 ONNX 模型文件（119 维观测输入，22 维动作输出）
- 已生成的 NPZ 轨迹文件，包含以下数组：
  - `joint_pos`: shape `(N, 22)` — 每帧关节目标位置
  - `joint_vel`: shape `(N, 22)` — 每帧关节目标速度（可选，缺失时自动差分计算）
  - `body_quat_w`: shape `(N, 4)` 或 `(N, 26, 4)` — 参考姿态四元数 (wxyz)

## 添加步骤（以 STAND_UP 为例）

### 步骤 1: 放置资源文件

将模型和轨迹放到对应目录：

```
assets/
├── rl_models/
│   └── q1_getUp_v4.0_20260708.onnx      # ONNX 模型
└── npz/
    └── q1_getUp_v4.0_20260708.npz        # NPZ 轨迹
```

### 步骤 2: 在 action_setting.yaml 中注册动作

编辑 `config/action_setting.yaml`，在 `actions:` 下添加新动作定义：

```yaml
actions:
  STAND_UP:                                          # 动作名称
    runners:
      - type: MimicOpensourceV2RLController           # Runner 类型（固定）
        config: mimic_opensource_v2_config.yaml       # 公共配置文件（所有 MimicV2 共用）
        motion_name: LYING_FACE_UP_GET_UP_OS          # 动作标识（日志/调试用）
        model_path: ../assets/rl_models/q1_getUp_v4.0_20260708.onnx   # ONNX 模型路径
        trajectory_path: ../assets/npz/q1_getUp_v4.0_20260708.npz    # NPZ 轨迹路径
        period_ms: 2                                   # 控制周期 (ms)
        task_index: 0                                  # 线程槽位（通常 0）
```

**字段说明：**

| 字段 | 必填 | 说明 |
|------|------|------|
| `type` | ✅ | 固定为 `MimicOpensourceV2RLController` |
| `config` | ✅ | 公共配置文件，所有 MimicV2 动作共用 `mimic_opensource_v2_config.yaml` |
| `motion_name` | ✅ | 动作标识名，用于日志输出 |
| `model_path` | ✅ | ONNX 模型路径（相对 config 目录，或以 `/` 开头的绝对路径） |
| `trajectory_path` | ✅ | NPZ 轨迹路径（相对 config 目录，或以 `/` 开头的绝对路径） |
| `period_ms` | 否 | 控制周期，默认 2ms |
| `task_index` | 否 | TransitionTask 线程槽位，默认 0 |

### 步骤 3: 在 action_ruler.yaml 中添加路径

编辑 `config/action_ruler.yaml`，声明新动作可以到达哪些动作、哪些动作可以到达它：

```yaml
STAND_UP:
  next_actions:
    - MC_CORE_WALK_RUN
    - MC_CORE_BLIND_TERRAIN
    - MC_CORE_WBC
    - BIPED_STAND_DEFAULT
```

同时在其他已有动作的 `next_actions` 中添加指向新动作的路径（如有需要）。

**注意**：`action_ruler.yaml` 是 BFS 路径图。动作 A → 动作 B 的路径必须在图中连通，否则 `transition_action()` 会报 `no path from X to Y`。

### 步骤 4: （可选）添加到动作序列

如需在 `run.sh --sequence` 中使用该动作，编辑 `config/action_sequence.yaml`：

```yaml
default:
  actions:
    - action: "STAND_UP"
      duration_sec: 7        # 最大执行时间（秒），超时自动进入下一步
    - action: "BIPED_STAND_DEFAULT"
      duration_sec: 5
    - action: "LIE_FACE_UP"
      duration_sec: 9
  end_action: "ZERO_TORQUE"  # 序列结束后执行的动作
```

### 步骤 5: （可选）配置重力保护

如果新动作在躺下状态执行（不需要重力保护），在 `config/action_setting.yaml` 的 `gravity_guard` 中添加：

```yaml
gravity_guard:
  enabled: true
  tilt_deg: 75.0
  grace_ms: 4000
  max_triggers: 3
  skip_actions:
    - LIE_FACE_UP          # 新增
    - LYING_FACE_UP
    - ZERO_TORQUE
```

### 步骤 6: 确认公共配置

`config/mimic_opensource_v2_config.yaml` 是所有 MimicV2 动作共用的公共配置文件，包含：

- **BaseConfig**: 关节名称 (22个)、action_scale
- **StandUpConfig**: default_pos (22个)、kps (22个)、kds (22个)
- **StandUpConfig.mimic.face_up**: 推理参数 (dt, obs_clip, action_clip, dof_vel_scale, ang_vel_scale, transition_window_duration 等)

如果新动作的关节/PD增益与现有动作相同，**无需修改**此文件。如果不同（如使用不同的 kps/kds），需要扩展配置文件或在代码中支持多配置段。

## 运行验证如下：

以上步骤全部通过配置文件完成，**不需要修改任何 C++ 代码**。系统会自动：

1. `RunnerFactory::preload_all()` 解析 `action_setting.yaml`
2. 创建 `MimicOpensourceV2RLController` 实例，通过 `SlotAdapterRunner` 包装
3. `IQ1Adapter::configure_q1_slot()` 注入 `motion_name` / `model_path` / `trajectory_path` 等 setter
4. Q1 Runner `configure()` 读取公共配置（关节、PD 增益等）
5. Q1 Runner `init()` 预加载 ONNX 模型
6. Q1 Runner `pre_run_once()` 加载 NPZ 轨迹，首帧推理 warmup

## 完整示例：添加一个 FOLD 动作

假设有一个折叠动作的模型和轨迹：

```yaml
# config/action_setting.yaml
actions:
  FOLD:
    runners:
      - type: MimicOpensourceV2RLController
        config: mimic_opensource_v2_config.yaml
        motion_name: STANDING_TO_FOLD
        model_path: ../assets/rl_models/q1_fold_v1.0.onnx
        trajectory_path: ../assets/npz/q1_fold_v1.0.npz
        period_ms: 2
        task_index: 0
```

```yaml
# config/action_ruler.yaml (添加路径)
BIPED_STAND_DEFAULT:
  next_actions:
    - STAND_UP
    - LIE_FACE_UP
    - FOLD              # 新增

FOLD:
  next_actions:
    - BIPED_STAND_DEFAULT
```

```yaml
# config/action_sequence.yaml (可选，加入序列)
my_sequence:
  actions:
    - action: "STAND_UP"
      duration_sec: 9
    - action: "BIPED_STAND_DEFAULT"
      duration_sec: 5
    - action: "FOLD"
      duration_sec: 15
  end_action: "ZERO_TORQUE"
```

## 关键文件一览

| 文件 | 用途 |
|------|------|
| `config/action_setting.yaml` | 动作定义（runner 类型、模型/轨迹路径） |
| `config/action_ruler.yaml` | BFS 路径图（动作间可达性） |
| `config/action_sequence.yaml` | 动作序列定义（`run.sh --sequence` 使用） |
| `config/mimic_opensource_v2_config.yaml` | MimicV2 公共配置（关节、PD 增益、推理参数） |
| `src/runners/mimic_opensource_rl_controller_v2.h` | Runner 实现（通常无需修改） |
| `src/runners/runner_base.h` | Runner 基类（motion_name/model_path/trajectory_path 字段） |

## 常见问题

**Q: 模型输入维度是多少？**
A: 119 维 = motion_pos(22) + motion_vel(22) + ref_gravity(3) + gravity(3) + imu_omega(3) + dof_pos(22) + dof_vel(22) + actions(22)

**Q: NPZ 没有 joint_vel 怎么办？**
A: 系统会自动从 joint_pos 差分计算，但建议提供精确的 joint_vel 以获得更好的跟踪效果。

**Q: body_quat_w 的 shape 是 (N, 26, 4) 可以吗？**
A: 可以，系统会自动取 root body (index 0) 的四元数。

**Q: 相对路径的基准目录是什么？**
A: 相对于 `config/` 目录。例如 `../assets/rl_models/model.onnx` 实际解析为 `<project>/assets/rl_models/model.onnx`。
