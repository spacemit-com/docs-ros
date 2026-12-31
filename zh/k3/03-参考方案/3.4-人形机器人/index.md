---
sidebar_position: 4
slug: /k3/reference-solutions/humanoid
---

# 3.4 人形机器人 Humanoid

## 1. 方案概述

基于 SpacemiT K3 板卡的人形机器人方案，涵盖全身运动、感知运控、具身操作、自主导航和语音交互，支持 MuJoCo 仿真与实机部署。SDK 提供三款机型的应用：

| 机型 | 描述 | 自由度 |
| --- | --- | --- |
| g1 | 宇树人形机器人 Unitree G1 | 29（左腿 6 + 右腿 6 + 腰 3 + 左臂 7 + 右臂 7） |
| linglong | 灵龙 L1 V1.4 | 28（左腿 6 + 右腿 6 + 头 2 + 左臂 7 + 右臂 7） |
| tiangong | 北京人形全尺寸人形机器人天工 2 | 20（左腿 6 + 右腿 6 + 左臂 4 + 右臂 4） |

**SDK 总体架构**：

![人形机器人 SDK 总体架构](assets/humanoid_sdk_architecture.png)

SDK 按三层组织：

- **应用层** `application/native/humanoid_<robot>`：每款机型一个独立仓库，包含 YAML 配置、MuJoCo 资源、RL 策略与参考动作、硬件配置和启动脚本，不含通用控制代码
- **共享层** `application/native/humanoid_common`：核心进程 `driver_runtime`、`control_runtime`、`hmi_runtime`，具身操作的大脑进程 `vla_runtime`，全身遥操进程 `pico_runtime`，算法验证用的 `control_sim2sim_runtime`；共享库包括状态机 `behavior_manager`、感知输入 `perception`、进程通信 `transport` 和操作客户端接口 `operator_client`；另有终端、网页、App、手柄和 MCP 客户端
- **组件层** `components/`：`model_zoo/rl`（RL 策略推理，支持 ONNX Runtime 与 MNN）、`simulation/mujoco`（MuJoCo 封装）、`control/whole_body`（整机硬件控制）、`peripherals/motor` 和 `peripherals/imu`（电机与 IMU 驱动）、`model_zoo/vla`（VLA 推理）、`voice_kit` 和 `omni_agent`（语音与对话），可被其他项目复用

分层职责与代码入口详见[3.4.2 开发基础](3.4.2-开发基础.md#1-sdk-架构) §1 SDK 架构。

**SDK 运行框架**：

![人形 SDK 运行框架](assets/runtime_framework.png)

仿真和实机使用同一套运行框架：

- **核心进程**：`driver_runtime`、`control_runtime`（含 behavior_manager）和 `hmi_runtime` 三个进程常驻运行，启动后保持 POWER_OFF；由各机型的一键脚本 `run_g1.sh`、`run_linglong.sh`、`run_tiangong.sh` 整组启动；灵龙和 G1 实机安装为 systemd 服务后随系统启动并在后台运行
- **操作服务**：`hmi_runtime` 内的 `operator_service` 是唯一接受操作请求的入口，负责身份验证、控制权、请求确认和速度限幅
- **操作客户端**：终端、网页、App、手柄、语音和 ROS 2 导航各自作为客户端连接操作服务，可独立启动、退出和重连；同一时间只有一个客户端持有控制权

进程与线程的划分、后台服务和安全边界详见[3.4.2 开发基础](3.4.2-开发基础.md#2-运行时通信与安全) §2 运行时通信与安全，各类客户端的接入见[3.4.7 人机交互](3.4.7-人机交互.md#2-统一操作接口与多端控制) §2 统一操作接口与多端控制，分步启动三个核心进程的流程见[3.4.8 仿真验证](3.4.8-仿真验证.md#2-跨机-fsm-全链仿真测试) §2 跨机 FSM 全链仿真测试。

验证策略模型时另有 sim2sim 简化链路：`control_sim2sim_runtime` + `driver_runtime` 双进程，不经过状态机和操作服务，详见[3.4.8 仿真验证](3.4.8-仿真验证.md#3-跨机-sim2sim-算法仿真测试) §3 跨机 sim2sim 算法仿真测试。

`driver_runtime` 的后端由启动参数 `--sim` / `--real` 或 YAML 的 `driver.backend` 选择：`mujoco` 用于仿真，`whole_body` 用于实机。

核心进程之间的通信后端通过 YAML 的 `transport.type` 切换，代码无需修改：

- `shm`（共享内存）：同机多进程，延迟 ~1–5 μs，适用于单机仿真和实机
- `udp`：跨机通信，适用于 PC 运行仿真 + K3 板卡运行控制
- `dds`：支持 CycloneDDS 和 Fast DDS，可以自动发现其他设备，适用于已有 DDS 网络的场景

## 2. 文档导航

| 页面 | 内容 |
| --- | --- |
| [3.4.1 快速开始](3.4.1-快速开始.md) | 硬件清单、环境搭建、代码获取与编译，在 PC 上运行第一个仿真 |
| [3.4.2 开发基础](3.4.2-开发基础.md) | SDK 分层、运行时通信、后台服务、安全机制、机型配置和 ROS 2 集成架构 |
| [3.4.3 本体接入](3.4.3-本体接入.md) | 机器人模型、关节映射、执行器、传感器、整机硬件后端，以及实机启动的通用要求与标定 |
| [3.4.4 全身运动](3.4.4-全身运动.md) | RL 策略接入、基础运控、动作模仿、全身动作跟踪、动作规划器、感知运控和策略切换 |
| [3.4.5 具身操作](3.4.5-具身操作.md) | G1 移动操作仿真：K3 运行 GR00T N1.7 和 SONIC v1.1，网页或语音下达任务 |
| [3.4.6 自主导航](3.4.6-自主导航.md) | G1 使用激光雷达和深度相机建图、定位，用 Nav2 导航并控制行走，可以在网页控制台中操作 |
| [3.4.7 人机交互](3.4.7-人机交互.md) | 网页、App、手柄等多端操作，Robot Agent 语音交互和地点导航，PICO 全身遥操，MCP 动作工具 |
| [3.4.8 仿真验证](3.4.8-仿真验证.md) | PC 与 K3 跨机的 FSM 全链仿真和 sim2sim 算法仿真、PC 单机仿真、K3 本机仿真，灵龙双臂视觉抓放，VLA 策略闭环评测 |
| [3.4.9 灵龙实机部署](3.4.9-灵龙实机部署.md) | 灵龙全身模式和固定底座展示、动作、网页语音和开机服务 |
| [3.4.10 G1 实机部署](3.4.10-G1实机部署.md) | G1 硬件配置、启动操作、运控模式、感知运控、Robot Agent 和开机服务 |

相关组件：

- RL 策略的模型接口与通用推理能力见[4.3 强化学习](../../04-AI与算法/4.3-强化学习.md)，VLA 推理见[4.8 VLA](../../04-AI与算法/4.8-VLA.md)。
- 人形方案使用 `components/simulation/mujoco` 提供的 MuJoCo 仿真组件。
- SDK 通用的代码获取和构建机制见[2.3 构建编译](../../02-快速入门/2.3-构建编译.md)。

## 3. 机型与功能兼容

### 3.1 机型信息

| 机型 | 机型包 | 关节数 | 仿真 | 实机 |
| --- | --- | --- | --- | --- |
| Unitree G1 | `humanoid_unitree_g1` | 29 | 支持 | 支持 |
| 灵龙 L1 V1.4 | `humanoid_linglong` | 28 | 支持 | 支持 |
| 天工 2 | `humanoid_tiangong` | 20 | 支持 | 需要适配硬件 |

### 3.2 功能兼容矩阵

| 功能 | G1 | 灵龙 | 天工 2 |
| --- | --- | --- | --- |
| 站立与行走 | 三种常规运控 | 站立 | 行走和奔跑，仅仿真 |
| 全身动作 | SONIC、SuperMimic、BFM-Zero；舞蹈运控仅仿真 | SONIC、SuperMimic、动作策略和手臂动作 | 不支持 |
| 动作规划器 | SONIC 规划行走、通用步态摇杆 | 不支持 | 不支持 |
| 全身遥操 | PICO 头显，SONIC 跟踪 | 不支持 | 不支持 |
| 感知运控 | Hiking；地形运控和跑酷仅仿真 | 不支持 | 不支持 |
| RL 中切换模式 | 所有模式 | SONIC 与 SuperMimic | 不支持 |
| 坐姿启动与返座 | 支持 | 不支持 | 不支持 |
| 固定底座展示 | 不支持 | 支持 | 不支持 |
| 操作客户端 | 终端、网页、App | 终端、网页、App | 终端、网页 |
| 手柄 | 支持 | 不支持 | 不支持 |
| 语音交互 | Robot Agent，唤醒词、自由对话和地点导航 | 网页按键语音 | 不支持 |
| 具身操作 | GR00T N1.7 移动操作，仅仿真 | 双臂视觉抓放，仅 PC 仿真 | 不支持 |
| 自主导航 | 建图、定位和 Nav2 导航 | 速度桥接 | 不支持 |

### 3.3 软件版本

| 软件 | PC | K3 |
| --- | --- | --- |
| 操作系统 | Ubuntu 22.04、24.04 | Bianbu |
| MuJoCo | 3.4.0 | 3.4.0，编译时自动获取 |
| 推理引擎 | ONNX Runtime 1.17 及以上、MNN | `spacemit-onnxruntime`、MNN |
| ROS 2（可选） | Humble | Humble |

G1 的 SONIC 规划行走需要 SpaceMIT EP 2.0.7 及以上，SONIC 和 BFM-Zero 对算子库的要求见 [3.4.10 G1 实机部署](3.4.10-G1实机部署.md#12-编译与模型下载) §1.2 编译与模型下载。

## 4. 版本说明

### 4.1 主要功能

| 模块 | 功能 |
| --- | --- |
| 全身运动 | SONIC、SuperMimic、BFM-Zero 全身动作跟踪，SONIC 规划行走与通用步态摇杆，RL 中切换策略 |
| 感知运控 | 深度图、高程图、机体速度和彩色图像通过 YAML 接入策略，支持台阶、地形和跑酷策略 |
| 具身操作 | GR00T N1.7 与 SONIC v1.1 协同的移动操作，支持网页和语音下达任务 |
| 自主导航 | 激光里程计、RTAB-Map 建图与定位、Nav2 导航，与人工和语音操作协调控制权 |
| 人机交互 | 终端、网页、Android App、手柄，Robot Agent 语音和地点导航，PICO 全身遥操，MCP 动作工具 |
| 仿真 | PC 和 K3 运行 MuJoCo，运行中切换场景，LIBERO、LocoManiLab 和 RoboCasa 策略评测 |
| 推理 | ONNX Runtime 与 MNN，SpaceMIT EP 和 CPU 算子加速，YAML 配置线程和 CPU |
| 整机硬件 | 电机与 IMU 聚合、关节耦合映射、反馈检查与故障保护 |
| 进程通信 | 共享内存、UDP、DDS |

### 4.2 升级说明

1. 停止运动并可靠支撑机器人，停止三个核心进程和相关服务。
2. 备份机型 YAML、标定文件和 `policy/` 目录。
3. 更新代码后重新编译 RL 组件、`humanoid_common` 和机型包。核心进程、YAML 和模型必须使用同一版本。
4. 重新运行下载脚本获取新增的模型。下载脚本跳过已有文件，更新已有模型时先删除旧文件。
5. 先在仿真中检查，再按[3.4.3 本体接入](3.4.3-本体接入.md#5-实机启动与标定) §5 的要求启动实机。

外部客户端需要与核心进程同时升级，包括语音服务、ROS 2 导航包和 Android App。
