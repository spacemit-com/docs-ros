---
sidebar_position: 4
slug: /k3/reference-solutions/humanoid
---

# 3.4 Humanoid Robot

## 1. Overview

This humanoid motion-control solution is based on the SpacemiT K3 board and supports MuJoCo simulation and real-hardware deployment. The SDK currently provides application examples for seven robot models:

| Model | Description | Degrees of freedom |
| --- | --- | --- |
| g1 | Unitree G1 humanoid robot | 29 (left leg 6 + right leg 6 + waist 3 + left arm 7 + right arm 7) |
| h1_2 | Unitree H1_2 full-size humanoid robot | 27 (left leg 6 + right leg 6 + waist 1 + left arm 7 + right arm 7) |
| r1 | Unitree R1 compact humanoid robot | 24 (left leg 6 + right leg 6 + waist 2 + left arm 5 + right arm 5) |
| go1 | Unitree Go1 quadruped robot | 12 (FR 3 + FL 3 + RR 3 + RL 3) |
| qinglong | Qinglong Shanghai full-size humanoid robot | 31 (left leg 6 + right leg 6 + waist 3 + head 2 + left arm 7 + right arm 7) |
| tiangong | Tiangong 2 Beijing full-size humanoid robot | 20 (left leg 6 + right leg 6 + left arm 4 + right arm 4) |
| linglong | LingLong L1 V1.4 humanoid robot | 28 (left leg 6 + right leg 6 + head 2 + left arm 7 + right arm 7) |

**Overall SDK architecture:**

![Humanoid robot SDK architecture](assets/humanoid_sdk_architecture.svg)

The SDK has three layers:

- **Application layer** `application/native/humanoid_<robot>`: one repository per robot model, containing YAML configuration, MuJoCo resources, RL policies and reference motions, hardware configuration, and startup scripts; it does not contain common control code
- **Shared layer** `application/native/humanoid_common`: four runtime processes (`driver_runtime`, `control_runtime`, `control_sim2sim_runtime`, and `hmi_runtime`), shared libraries such as `robot_base` (data structures), `behavior_manager` (FSM), `transport` (SHM and UDP backends), and `operator_client` (operator-service client API), plus terminal, web, app, gamepad, and MCP clients
- **Component layer** `components/`: `model_zoo/rl` (RL inference with ONNX Runtime and MNN), `simulation/mujoco` (MuJoCo wrapper), `control/whole_body` (whole-body hardware control), and `peripherals/motor` and `peripherals/imu` (motor and IMU drivers). These components are independent of the humanoid SDK and can be reused by other projects

For layer responsibilities and code entry points, see [Development Fundamentals, Section 1: SDK Architecture](3.4.2-开发基础.md#1-sdk-architecture).

**SDK runtime framework:**

![Humanoid SDK runtime framework](assets/runtime_framework.png)

Simulation and real hardware use the same runtime framework:

- **Core processes:** `driver_runtime`, `control_runtime` (including behavior_manager), and `hmi_runtime` run continuously and remain in POWER_OFF after startup. LingLong and G1 start them as a group with `run_linglong.sh` and `run_g1.sh`; on real hardware, a systemd service starts them in the background. Other robot models use separate scripts for the three processes.
- **Operator service:** `operator_service` inside `hmi_runtime` is the only entry point for operator requests. It handles authentication, control ownership, request acknowledgment, and velocity limiting.
- **Operator clients:** terminal, web, app, gamepad, voice, and ROS 2 navigation clients connect to the operator service. They can start, exit, and reconnect independently, but only one client can own control at a time.

For process and thread boundaries, background services, and safety boundaries, see [Development Fundamentals, Section 2: Runtime Communication and Safety](3.4.2-开发基础.md#2-runtime-communication-and-safety). For client integration, see [Human-Robot Interaction, Section 2: Unified Operator Interface and Multi-Client Control](3.4.7-人机交互.md#2-unified-operator-interface-and-multi-client-control). For the step-by-step startup of the three core processes, see [Simulation and Validation, Section 2: Cross-Machine Full-FSM Simulation Test](3.4.8-仿真验证.md#2-cross-machine-full-fsm-simulation-test).

For policy-model validation, the SDK also provides a simplified Sim2Sim path: `control_sim2sim_runtime` plus `driver_runtime`. It bypasses the state machine and operator service. See [Simulation and Validation, Section 3: Cross-Machine Sim2Sim Algorithm Simulation Test](3.4.8-仿真验证.md#3-cross-machine-sim2sim-algorithm-simulation-test).

`driver_runtime` selects its backend through startup options `--sim`/`--real` or YAML `driver.backend`: `mujoco` is for simulation and `whole_body` is for real hardware.

Core-process communication uses the backend selected by YAML `transport.type`; no code changes are required:

- `shm` (shared memory): multiple processes on one machine, with approximately 1–5 μs latency; suitable for single-machine simulation and real hardware
- `udp`: cross-machine communication, suitable when the PC runs simulation and the K3 board runs control

## 2. Documentation Navigation

| Page | Contents |
| --- | --- |
| [3.4.1 Quick Start](3.4.1-快速开始.md) | Hardware list, environment setup, code retrieval and build, and the first PC simulation |
| [3.4.2 Development Fundamentals](3.4.2-开发基础.md) | SDK layers, runtime communication, background services, safety, robot configuration, and ROS 2 integration architecture |
| [3.4.3 Robot Integration](3.4.3-本体接入.md) | Robot models, joint mapping, actuators, sensors, whole-body hardware backend, general real-hardware startup, and calibration |
| [3.4.4 Whole-Body Motion](3.4.4-全身运动.md) | RL policy integration, basic motion control, motion imitation, generic tracking, policy switching, and upper-body takeover |
| [3.4.5 Embodied Manipulation](3.4.5-具身操作.md) | Work in progress: G1 GR00T + SONIC loco-manipulation simulation |
| [3.4.6 Autonomous Navigation](3.4.6-自主导航.md) | Work in progress: integration between autonomous navigation and whole-body motion control |
| [3.4.7 Human-Robot Interaction](3.4.7-人机交互.md) | Unified multi-client control, voice actions, and MCP |
| [3.4.8 Simulation and Validation](3.4.8-仿真验证.md) | Cross-machine PC/K3 full-FSM and Sim2Sim simulation, PC-only simulation, and K3-local simulation |
| [3.4.9 LingLong Real-Hardware Deployment](3.4.9-灵龙实机部署.md) | LingLong whole-body startup, operator interfaces, voice, and service management |
| [3.4.10 G1 Real-Hardware Deployment](3.4.10-G1实机部署.md) | Work in progress: G1 whole-body hardware integration, motion-control modes, operator interfaces, and startup services |

Pages marked as work in progress are incomplete.

Related components:

- For the RL model interface and generic inference capabilities, see [4.3 Reinforcement Learning](../../04-AI与算法/4.3-强化学习.md).
- Humanoid solutions use the MuJoCo simulation component provided by `components/simulation/mujoco`.
- For the SDK's common code-retrieval and build mechanisms, see [2.3 Build](../../02-快速入门/2.3-构建编译.md).

## 3. Robot and Feature Compatibility

This section lists the compatibility scope for robot models, features, and software. Validate each robot with its matching models, configuration, and hardware. For upgrade notes, see [Section 4: Version Notes](#4-version-notes).

### 3.1 Robot Information

| Robot | Robot package | Logical joints | Current documentation scope |
| --- | --- | --- | --- |
| LingLong L1 V1.4 | `humanoid_linglong` | 28 | Simulation, whole-body hardware integration, standing/actions, SONIC motion tracking, SuperMimic standing, and multi-client interaction |
| Unitree G1 | `humanoid_unitree_g1` | 29 | Simulation, standard motion control and dance actions, SONIC tracking and planned walking, SuperMimic, whole-body hardware integration, and multi-client interaction |
| Unitree H1-2 | `humanoid_unitree_h1_2` | 27 | Robot model and configuration, and public simulation path |
| Unitree R1 | `humanoid_unitree_r1` | 24 | Robot model and configuration, and public simulation path |
| Qinglong | `humanoid_qinglong` | 31 | Robot model and configuration, and public simulation path |
| Tiangong 2 | `humanoid_tiangong` | 20 | Robot model and configuration, and public simulation path |

`humanoid_unitree_go1` is a quadruped compatibility example and is not counted as a humanoid body. Record model degrees of freedom, policy output dimensions, and physical motor count separately.

### 3.2 Feature Compatibility Matrix

| Capability | LingLong | G1 | Other robots |
| --- | --- | --- | --- |
| Public FSM and ONNX simulation | Configuration available | Configuration available | Validate with robot resources |
| whole_body real-hardware path | CAN motors, parallel ankles, and IMU | Multiple serial motor links, waist/ankle mapping, and IMU | Requires robot-specific hardware integration |
| Standing and upper-body interaction | Standing policy and local joint-trajectory takeover | LocoMode, MJLab, and RL Gym stand/walk; no upper-body trajectory takeover by default | Requires robot-specific integration |
| Standalone Mimic / generic tracker | Standalone action policies, SONIC action catalog, and SuperMimic static standing | Dance mode schedules standalone action models (simulation only); SONIC action catalog and planned walking; SuperMimic action catalog | Validate from policy configuration |
| Policy handoff during RL | No `switch_group` configured | Seven modes in one handoff group | Validate from policy configuration |
| Web, app, gamepad, and voice actions | Web/app/voice enabled by deployment configuration | Web/app/gamepad; voice agent requires robot-specific configuration and validation | Integrate and validate by robot configuration |
| ROS 2 velocity bridge and body TF | `/cmd_vel` bridge, head and camera TF | `/cmd_vel` bridge, waist and body-pose TF | Requires robot-specific integration |
| Visual grasping, navigation, and complex agent tasks | Future integration and acceptance | Future integration and acceptance | Integrate and accept each feature separately |

Existing real-hardware results apply only to their matching model, action, hardware, and software versions. Validate same-named capabilities separately for LingLong and G1; do not transfer conclusions between them. Run regression after updating components or configuration.

### 3.3 Software Versions

PC simulation is based on Ubuntu 22.04/24.04, MuJoCo 3.4.0, and a compatible ONNX Runtime. K3 uses riscv64 dependencies and inference libraries matching its system image. Record device access and dependency validation separately for containers, other operating systems, and other board images; do not reuse PC installation commands directly.

ROS 2 examples primarily use Humble, with velocity bridges and similar nodes connecting as operator clients. The RL component builds both ONNX Runtime and MNN backends by default. G1's SONIC planning model uses SpaceMIT EP options on K3 and requires SpaceMIT EP 2.0.7 or later. When changing a model or inference backend, update RL, common, the robot package, and whole_body together; do not replace only the model file.

## 4. Version Notes

This section describes the SDK's main capabilities, compatibility requirements, and upgrade notes.

### 4.1 Main Capabilities

| Module | Capabilities |
| --- | --- |
| Shared runtime and control | Unified operator service and server-side velocity ramp, multi-client access, asynchronous policy execution, same-group handoffs during RL, mode-specific action catalogs, target clamping, and upper-body action takeover |
| Whole-body motion tracking | SONIC encoder/decoder and background kinematic planner, SuperMimic observation and goal protocols, and tracking-policy action catalogs |
| RL inference | ONNX Runtime and MNN backends, unified model I/O, observation history, and action mapping; YAML-configured threads, warm-up, worker scheduling, and SpaceMIT EP options |
| Whole-body hardware | Motor and IMU aggregation, coupled-joint mapping, separate feedback-angle limits, feedback validation, and fault protection |
| Runtime diagnostics | Background logs, non-blocking state snapshots, pre-fault and post-fault segments, and bus diagnostics |
| Simulation | PC/K3 MuJoCo, separate physics and rendering, and windowed or headless operation |
| Robot applications | Models, policy combinations, action catalogs, hardware calibration, startup, and service configuration |

For the complete layer and data flow, see [Development Fundamentals, Section 1: SDK Architecture](3.4.2-开发基础.md#1-sdk-architecture). For robot scope, see [Section 3: Robot and Feature Compatibility](#3-robot-and-feature-compatibility).

### 4.2 Compatibility Requirements

- HMI consists of a persistent service and standalone clients. `hmi_runtime` provides the operator service; start the terminal interface separately with `hmi_tui`.
- Web, app, terminal, gamepad, voice actions, and the ROS 2 velocity bridge all use the operator service.
- The MCP client is built by common; the robot package provides the persona, action allowlist, and startup configuration.
- Upgrade core processes, runtime libraries, YAML, and resources as a compatible set, and keep internal communication protocols consistent.
- The RL component builds the MNN backend by default. `MNN_ROOT` can point to an existing MNN installation, while an artifact built with `USE_MNN_BACKEND=OFF` cannot load `.mnn` models. Policies select ONNX Runtime or MNN through `backend`.
- The operator service generates the velocity ramp. Clients send only direction and magnitude; a policy can set `command.smoothing: false` to handle smoothing itself.
- Policy models must match observation history, action feedback, joint mapping, and gain configuration. Stand/walk combinations, same-group handoffs, and mode-specific action catalogs each have their own configuration rules; see [Whole-Body Motion, Section 6: Policy Switching and Upper-Body Takeover](3.4.4-全身运动.md#6-policy-switching-and-upper-body-takeover).
- SONIC split-model, planning-model, and SuperMimic resources must match the robot YAML. G1's planning model requires SpaceMIT EP 2.0.7 or later on K3.

### 4.3 Upgrade Notes

Stop motion and support the robot securely. Save the old configuration, models, software versions, and logs, then stop the core process group. After updating, first check configuration parsing, resource completeness, and build artifacts, then run simulation/offline regression and affected real-hardware tests.

When a startup service is installed, update its installation paths and matching scripts to avoid running alongside manually started processes. After recovery, reconfirm state and control ownership; the operator must issue motion commands again. For real-hardware startup after an upgrade, repeat the checks in [Robot Integration, Section 5: Real-Hardware Startup and Calibration](3.4.3-本体接入.md#5-real-hardware-startup-and-calibration).
