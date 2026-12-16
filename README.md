# mc_framework_q1_c

面向 Q1 机器人的 C++17 高性能运控框架，通过 ROS2 (rclcpp) 直连 HAL，支持 500Hz 控制循环、50Hz ONNX 异步推理、多 Runner 编排和 C++ 双进程协同控制。

> 当前示例配置聚焦 `Q1_t2d0` 人形机器人。

---

## 1. 特性

- **500Hz 高频控制**：C++ 进程通过 rclcpp 直连 HAL，`RobotController` 按关节名合并多 Runner 输出
- **多 Runner 架构**：支持 MimicOpensource、Homing 归零、McCore 桥接等多种 Runner 类型
- **ONNX 异步推理**：内置 ONNX Runtime，50Hz 异步策略推理 + 500Hz 控制循环，generation 计数器轮询不阻塞
- **动作序列编排**：通过 YAML 配置定义动作序列、切换规则、Runner 映射，无需修改代码
- **C++ 双进程协同**：通过 POSIX 共享内存（`/dev/shm/mc_state`）与 mc_core_q1 高速通信
- **无锁传感器缓冲**：Triple-buffer 模式实现 ROS2 回调与控制线程间的零拷贝读取
- **实时调度保障**：SCHED_RR 优先级 + CPU 绑核（默认 Core 6-7），clock_nanosleep 高精度定时
- **安全停机机制**：站立姿态 Ctrl+C 自动执行躺下动作，重力保护自动切换阻尼模式
- **一键部署工具**：deploy.sh 打包自包含目录，方便拷贝到运控板

---

## 2. 架构概览

```
┌─────────────────────────────────────────────────────────────┐
│                    mc_framework_q1_c                        │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐       │
│  │action_sequence│  │action_setting│  │action_ruler  │       │
│  │  (序列编排)   │  │ (Runner映射) │  │ (切换规则)    │       │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘       │
│         └─────────────────┴─────────────────┘               │
│                           ↓                                 │
│                  ┌────────────────┐                         │
│                  │ ActionManager  │                         │
│                  │  (动作调度器)   │                         │
│                  └────────┬───────┘                         │
│                           ↓                                 │
│  ┌────────────────────────────────────────────────┐         │
│  │              RobotController                   │         │
│  │   (多 Runner 输出合并，关节命令聚合)             │         │
│  └────────────────────┬───────────────────────────┘         │
└───────────────────────┼─────────────────────────────────────┘
                        ↓
              ┌──────────────────┐
              │  ROS2 (rclcpp)   │
              └──────────────────┘
                        ↓
              ┌──────────────────┐
              │  传感器与执行器   │
              └──────────────────┘
```

详细的数据流、配置层、Runner 调度和 mc_core_q1 联动架构，请阅读 [运行架构](docs/运行架构.md)。

---

## ⚠️ 安全须知

### 运行安全

- **Ctrl+C 安全退出**：如果机器人处于站立状态，会主动执行躺下动作后再退出。
- 未停用原生 `mc` 前不要运行本框架。
- **mc_core_q1 联动时，必须先启动 mc_core_q1 进程，再启动 mc_framework_q1_c**，否则共享内存找不到。
- **两个进程的 CPU 绑核范围不可重叠**，避免实时线程互相竞争（默认 mc_framework_q1_c: Core 6-7，mc_core_q1: Core 4-5）。
- 未充分验证的新模型、新 CSV 或新 runner 必须先吊起测试。
- 保证机器人初始姿态与动作预期接近，避免上电或切换瞬间产生大扭矩。
- 复杂动作前清理周围空间，避免肢体扫到障碍物。

### 数据安全

- **OTA 升级前务必备份 `/home/run` 目录**。机器人 OTA 会清空 `/home/run` 下的所有文件，而运控框架（含 `mc_framework_q1_c`）通常部署在该目录下。升级前请将整个目录拷贝到其他位置备份，OTA 完成后恢复。

---

## 3. 前提条件

### 硬件要求

- **机器人**：Q1_t2d0
- **运行平台**：
  - 开发 PC：Ubuntu 22.04，x86_64 架构
  - 运控板：Ubuntu 22.04，ARM64 架构

### 软件环境

- **ROS2**：Humble
- **C++ 标准**：C++17
- **编译器**：GCC 11.4.0
- **编译工具**：CMake 3.16+、ament_cmake
- **依赖库**：ONNX Runtime 1.18.0、spdlog 1.15.0、ryml 0.12.0

### 网络要求

- 机器人与运行端处于同一局域网，可互相 `ping` 通
- 机器人已通过 APP 切换至低层运控开发模式（原生 `mc` 会自动关闭）

详细的系统选型、硬件配置、编译环境和安全要求，请先阅读 [推荐系统配置要求说明](docs/推荐系统配置要求说明.md)。

---

## 4. 快速开始

### 4.1 切换机器人开发模式

机器人默认工作在"标准生产模式"，该模式下外部设备无法直接发现机器人节点。在进行二次开发前，您必须先手动切换至"开发者模式"：

1. **确保手机 APP 已连接机器人**：打开手机上的 qyro 控制 APP，确认已成功连接到目标机器人。
2. **进入开发者功能设置**：在手机 APP 中进入「设置」页面，找到「开发者功能」按钮并点击进入。
3. **阅读启用须知**：首次进入会弹出「二次开发功能启用须知」，须知中说明开启开发者功能后将**不再享受维保服务**，请仔细阅读后确认开启。
4. **选择开发者模式**：在运行模式选项中选择「开发者模式」（默认为「标准模式」）。
5. **选择开发层级**：选择「高级开发模式」，打开**低层运控**。
6. **保存配置**：选择完成后，点击「保存配置」按钮使配置保存。
7. **生效**：若 APP 界面提示模式切换成功，请对机器人**重新上下电**使配置生效。

> **退出开发者模式**：回到「开发者功能」页面，将运行模式切换回「标准模式」，点击「保存配置」后对机器人重新上下电即可恢复。

### 4.2 编译

> **推荐：** 请从 [https://dev.qyro.com/download](https://dev.qyro.com/download) 下载官方 Docker 镜像，内置完整的交叉编译工具链、ROS2 Humble 和 ONNX Runtime，无需手动配置环境。

`build.sh` 会自动检测 `/opt/aarch64_toolchain.cmake` 是否存在并选择对应编译模式：
- 如果 toolchain 文件存在，使用交叉编译生成 ARM64 产物到 `build-aarch64/`
- 如果不存在，使用原生编译生成 x86_64 产物到 `build/`

两种模式使用不同的构建目录，互不覆盖。脚本会先构建 `msgs/aimdk_msgs`，再构建主项目。

#### 方式 A：交叉编译（运控板端侧部署，推荐）

在 `docker_x86_cross_arm` 交叉编译镜像中执行：

```bash
cd mc_framework_q1_c
./build.sh
```

镜像内置了完整的 aarch64 交叉编译工具链和 ROS2 Humble sysroot，`build.sh` 会自动检测到 `/opt/aarch64_toolchain.cmake`。

#### 方式 B：原生编译（开发 PC 调试）

```bash
cd mc_framework_q1_c
./build.sh
```

> `build.sh` 会自动 source ROS2 环境、清理旧构建产物、编译 `aimdk_msgs` 包和主项目。

### 4.3 运行 Q1 示例

> **⚠️ 起身前放置机器人：** 执行站起动作（`STAND_UP`）前，请根据动作类型将机器人正确放置在地面上：
> - **面朝上（face up）起身**：将机器人面朝上平放在地面上，四肢自然展开。
>
> 程序启动后会自动通过 IMU 检测机器人姿态，并在日志中输出提示信息（如 `检测到机器人面朝上躺平，即将执行起身动作`）。请确认日志提示与机器人实际姿态一致后再继续。

> **⚠️ 风险提示：首次运行务必做好安全保护**
>
> `default` 序列仅包含开源动作（起身 + 站立 + 躺下），默认配置进入只会执行 mimic_opensource 开源动作。请在运行前：
> - 确保机器人已安全吊挂，或有人员随时准备扶住机器人
> - 清理周围人员、障碍物和易损物品
> - 准备好急停或断电手段

使用一键启动脚本（自动停用原生 mc、设置环境变量、绑定 CPU 核心）：

```bash
./run.sh
```

或使用 CLI 参数指定配置目录和序列（序列定义见 `config/action_sequence.yaml`）：

```bash
./run.sh --configs config --sequence default
```

`run.sh` 参数：
- `--configs <dir>`：配置目录（默认: config）
- `--sequence <name>`：动作序列名（默认: default）
- `--cpu <cores>`：CPU 绑核（默认: 6-7），保证 500Hz 控制环路的实时性

> **注意：** 请始终使用 `run.sh` 启动程序。它会自动完成停用原生 mc、设置环境变量、检测构建目录（`build-aarch64/` 或 `build/`）和 CPU 绑核等操作，无需手动执行以下步骤。

> **注意：** 如需机器人在起身后自主站立并行走，请先完成 [4.4 一键部署](#44-一键部署到运控板) 配置 secret_store，再按 [4.5 联动运行](#45-运行-mc_core_q1-联动序列c-主框架--c-高级运控) 的步骤**先启动 mc_core_q1 进程**，最后启动 mc_framework_q1_c，然后使用 `mc_core_walk` 序列。否则 mc_core_q1 无法通过 secret_store 认证，从站立到 walk_run 的状态切换会失败。

### 4.4 一键部署到运控板

使用 `deploy.sh` 可以将所有运行时文件打包到一个自包含目录中，方便一次性拷贝到运控板。

**Step 1：在编译机上执行打包**

```bash
cd mc_framework_q1_c

# 先确保已编译
./build.sh

# 生成部署目录
chmod +x ./deploy.sh
./deploy.sh
```

`deploy.sh` 会在当前目录下创建 `mc_framework_q1_c/` 目录，只包含必要的依赖文件。

**Step 2：拷贝到运控板**

将整个 `mc_framework_q1_c` 目录拷贝到运控板的 `/home/run/` 下：

```bash
scp -r mc_framework_q1_c/ user@device:/home/run/
```

**Step 3：在运控板上配置并运行**

```bash
cd /home/run/mc_framework_q1_c

# 首次部署：运行自动配置脚本（检测 RK/Orin，配置 secret_store）
sudo ./scripts/configure_secret_store.sh
```

> **重要：** 配置完成后，请关机再重新开机，使 secret_store 和环境变量完全生效。

> **验证：** 重新开机后启动 mc_core_q1，若日志出现 `[Config] Loaded from bundle` 和 `[RLRunner] Model loaded successfully` 即表示部署成功。常见错误排查：
>
> | 错误关键字 | 原因 | 解决 |
> |---|---|---|
> | `EXE_UNMAPPED` | exe_mapping 缺少对应路径 | 重新运行 `configure_secret_store.sh` |
> | `Authentication failed` | 白名单未注册 | 重新运行 `configure_secret_store.sh` |
> | `invalid_file_path` | bundle 路径不在白名单 | 重新运行配置脚本 |
> | `[ONNX] Model not loaded` | 模型文件不存在 | 检查 models/ 目录是否完整复制 |

### 4.5 运行 mc_core_q1 联动序列（C++ 主框架 + C++ 高级运控）

当需要运行行走、WBC、越障行走等高级运控动作时，需要同时启动 mc_core_q1 进程和 mc_framework_q1_c。两者通过 POSIX 共享内存（`/dev/shm/mc_state`）进行高速通信。

**启动顺序：必须先启动 mc_core_q1，再启动 mc_framework_q1_c**

**Step 1：启动 mc_core_q1 进程（必须先启动）**

`mc_core_q1` 是加密的闭源可执行程序，负责高级运控（行走/WBC/越障行走）。其构建产物位于 `mc_core_q1/build-aarch64/` 子目录下。

```bash
chmod +x ./mc_core_q1/run.sh
cd mc_core_q1
./run.sh --config build-aarch64/configs_encrypted/robot.yaml --action wait
```

> **说明：**
> - `--action wait` 表示 mc_core_q1 启动后进入等待状态，等待 mc_framework_q1_c 通过共享内存发出控制请求。
> - CPU 绑核见 [4.3 运行](#43-运行-q1-示例) 的绑核说明，两者绑核范围不可重叠。

**Step 2：启动 mc_framework_q1_c（在另一个终端）**

```bash
chmod +x ./run.sh
./run.sh --sequence mc_core_walk
```

**常见问题：**

- **共享内存找不到？** 确保 mc_core_q1 已经启动。mc_framework_q1_c 会重试 20 次（共 10 秒），超时后报错。
- **切换时卡住？** 检查 mc_core_q1 进程是否正常运行，共享内存标志位是否正确设置。

### 4.6 行走速度控制工具

在 `mc_core_walk` 和 `mc_core_blind_terrain` 序列运行期间，稳定到站立状态后可通过 `tools/preconnect_velocity.py` 实时控制机器人的移动方向和速度。

**启动方式（开启一个新的终端）：**

```bash
source ./msgs/install/share/aimdk_msgs/local_setup.bash
python3 tools/preconnect_velocity.py
```

**键盘控制：**

| 按键 | 动作 | 说明 |
|------|------|------|
| `w` / `W` | 前进 | forward_velocity: 0.3 |
| `s` / `S` | 后退 | forward_velocity: -0.3 |
| `a` / `A` | 左转 | forward 0.2 + angular 0.3 |
| `d` / `D` | 右转 | forward 0.2 + angular -0.3 |
| `q` / `Q` | 左旋（原地） | angular_velocity: 0.5 |
| `e` / `E` | 右旋（原地） | angular_velocity: -0.5 |
| `x` / `X` | 左侧平移 | lateral_velocity: 0.2 |
| `c` / `C` | 右侧平移 | lateral_velocity: -0.2 |
| `空格` | 停止 | 所有速度归零 |
| `Ctrl+C` | 退出 | |

---

## 5. 详细文档

| 文档 | 内容 |
|------|------|
| [工程结构](docs/工程结构.md) | 完整目录树、各模块说明、配置文件位置 |
| [运行架构](docs/运行架构.md) | 数据流图、配置层、Runner 调度、mc_core_q1 联动架构 |
| [MimicOpensource 动作部署指南](docs/MimicOpensource动作部署指南.md) | ONNX 动作部署、参数调优、安全机制 |
| [推荐系统配置要求说明](docs/推荐系统配置要求说明.md) | 系统选型、硬件配置、编译环境与安全要求 |
| [接入说明](docs/接入说明.md) | API 参考、Runner 生命周期、YAML 配置详解 |

> 二开用户通常只需要修改 `config/` 下的 YAML 文件和资源（动作序列、动作参数、切换规则等）。

---

## 6. 二次开发

### 添加 MimicOpensource 动作

如需添加 MimicOpensource 类型的动作（ONNX 推理 + NPZ 轨迹跟踪，如起身、躺下），**无需修改 C++ 代码**，详见 [MimicOpensource 动作部署指南](docs/MimicOpensource动作部署指南.md)。

### 通用动作添加流程

1. 将模型或轨迹资源放到 `assets/`
2. 在 `config/action_setting.yaml` 新增动作定义（runner 类型、配置文件路径、model_path、trajectory_path）
3. 如需新 Runner，在 `src/runners/` 中继承 `RunnerBase` 实现生命周期（`configure_impl` / `init_impl` / `pre_run_once_impl` / `run` / `after_exit_impl`）
4. 使用 `REGISTER_RUNNER(类型名, 类名)` 宏注册 Runner
5. 在 `config/action_ruler.yaml` 增加切换规则
6. 在 `config/action_sequence.yaml` 中编排动作顺序

---

## 7. 相关项目

| 项目 | 说明 |
|------|------|
| [mc_framework_q1](https://dev.qyro.com/download) | Python 版运控框架，适合快速原型开发 |
| [sim_mujoco](https://dev.qyro.com/download) | MuJoCo 仿真环境，用于动作策略的离线调试与验证 |
| [qyro_rl_mjlab](https://github.com/qyroTech/qyro_rl_mjlab) | 适配本框架的开源训练框架，支持 MuJoCo 仿真环境和 ONNX 模型导出 |

---
