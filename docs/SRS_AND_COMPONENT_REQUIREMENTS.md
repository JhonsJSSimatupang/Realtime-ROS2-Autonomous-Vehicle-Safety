# System Requirements Specification (SRS) & Component Requirements

**Project:** Real-Time ROS 2 Autonomous Vehicle Safety System  
**Competition:** MathWorks Global Student Challenge 2026 (Robotics)  
**Version:** 1.0  
**Date:** 2026-12-21  

---

## 1. Purpose & Scope

This document defines the formal **System Requirements** and **Component Requirements** for a real-time closed-loop autonomous collision-avoidance system integrating **CARLA 0.9.15**, a **ROS 2 communication layer** (UDP Pub/Sub/Broker + native `rclpy` `ca_bridge`), and **MATLAB/Simulink (R2025b)**.

---

## 2. System-Level Requirements

| ID | Category | Requirement Statement | Priority | Verification Method |
|---|---|---|---|---|
| **REQ-SYS-001** | Functional | The system shall operate in a closed loop: `CARLA → ROS 2 → MATLAB → ROS 2 → CARLA` at ≥ 10 Hz nominal update rate. | Mandatory | Integration Test / Live Video |
| **REQ-SYS-002** | Safety | The ego vehicle shall maintain a minimum clearance of **≥ 1.50 m** from static and dynamic obstacles under nominal and disturbed conditions. | Mandatory | Simulation & Robustness Suite |
| **REQ-SYS-003** | Safety | The system shall enforce a **direction-of-travel curved safety corridor** derived from kinematic bicycle curvature (`L = 2.85 m`) and speed-dependent stopping distance `d_safe = max(5.5, 2.5 + 0.8v + v²/13)`. | Mandatory | Unit Test (`test_safety_and_navigation.py`) |
| **REQ-SYS-004** | Safety | The system shall force an emergency **`BRAKE`** override when `red_light == true`, `lidar_front_block == true`, `wrong_way == true`, or `TTC < 1.8 s`. | Mandatory | Unit Test & CARLA Live |
| **REQ-SYS-005** | Navigation | The system shall compute a drivable road-following route from Ego position `A` to user-selected Destination `B` using A\* waypoint search and display `ARRIVED_B` when `dist < 8.5 m`. | Mandatory | Unit Test & CARLA Live |
| **REQ-SYS-006** | Robustness | The system shall achieve **0 collisions** and **100% Safe Rate** under sensor noise (`σ ≤ 0.25 m`), ROS 2 latency (`≤ 250 ms`), packet dropout (`≤ 20%`), jitter (`80 ± 60 ms`), and `1.0 s` burst interruption. | Mandatory | `run_robustness_suite.py` |
| **REQ-SYS-007** | Usability | The system shall provide a 1-click launcher (`START_FULL_DEMO.bat`) for Windows and lightweight MATLAB/Python instructions for macOS/laptops without GPU. | High | Manual Inspection |
| **REQ-SYS-008** | Traceability | The system shall log per-step simulation telemetry to CSV (`results/robustness_logs.csv`) and generate quantitative summary charts. | High | Artifact Inspection |

---

## 3. Component Requirements

### 3.1 Perception & Simulation (`src/carla/carla_mgsc_app.py`)
| ID | Requirement | Interface / Value |
|---|---|---|
| **REQ-CAR-001** | Stream 32-channel 360° LiDAR point cloud (rolling 6–8 sweep buffer) and detect obstacles inside curved `d_safe` corridor. | `sensor.lidar.ray_cast`, 120–140k pts/s |
| **REQ-CAR-002** | Provide front RGB ComVis camera (`320×180`, `FOV 75°`) emitting detected `CAR`, `PERSON`, and `RED_LIGHT` metadata. | `payload.comvis` JSON |
| **REQ-CAR-003** | Support switchable driver-seat **`FPP`** (`x=0.12, y=-0.36, z=1.22`) and trailing **`TPP`** views via `[V]` key. | Keyboard `[V]` |
| **REQ-CAR-004** | Provide GTA-style circular radar with rotating `N` indicator, pink A\* route, and interactive `[M]` city map pin placement. | Keyboard `[M]`, `[1]–[4]`, `[R]` |
| **REQ-CAR-005** | Clean orphan actors on startup and enforce green-biased traffic light timing (`4s red / 12s green`, `6s auto-release`) to prevent deadlocks. | CARLA World API |

### 3.2 Communication Layer (`src/term_broker.py`, `src/ros2_ws/src/ca_bridge/`)
| ID | Requirement | Interface / Value |
|---|---|---|
| **REQ-ROS-001** | Route `/ego/state` from CARLA to Subscriber (`:9102`) and MATLAB (`:9105`) and forward `/matlab/cmd` back to CARLA (`:9002`). | UDP `:9100` (Broker) |
| **REQ-ROS-002** | Support runtime disturbance injection parameters: `latency_ms`, `drop_prob`, and `noise_std_m`. | CLI args / ROS 2 params |
| **REQ-ROS-003** | Broadcast `/matlab/hello` connection notifications and `/matlab/stop` summaries to all 3 terminals. | JSON UDP messages |
| **REQ-ROS-004** | Provide native `rclpy` ROS 2 package (`ca_bridge`) with equivalent node topology (`ue_bridge_node`, `collision_avoidance_node`, `rl_safety_node`). | `src/ros2_ws/src/ca_bridge/` |

### 3.3 Control, Safety & Modeling (`src/matlab/`)
| ID | Requirement | Interface / Value |
|---|---|---|
| **REQ-MAT-001** | Implement closed-loop Safe RL (`q_table.json` 16×4) + CBF/TTC + LiDAR Safety Shield + `FOLLOW_ACC` + Stanley lateral control. | `matlab_ros2_carla_loop.m` |
| **REQ-MAT-002** | Maintain Simulink block diagram containing parallel `Perception_LiDAR_Noise` and `ComVis_Camera_Detector`, `Sensor_Fusion`, `Behavior_Planner_TTC_AEB`, `ROS2_Latency_Delay`, and `Vehicle_Bicycle_Model`. | `CollisionAvoidanceSystem.slx` |
| **REQ-MAT-003** | Trigger `simulink_ros2_hook('start'/'stop')` automatically on Simulink Run/Stop callbacks. | `StartFcn` / `StopFcn` |
| **REQ-MAT-004** | Preserve forward compatibility with MATLAB `R2026+` / `R2027+` and provide `build_simulink_model.m` to rebuild `.slx` on older releases (`< R2025b`). | Pure MATLAB core + Java UDP |

---

## 4. Hardware & Software Environment

- **Primary Demo Workstation:** Windows 11, 32 GB RAM, NVIDIA RTX GPU, **CARLA 0.9.15**, **MATLAB/Simulink R2025b**, **Miniconda Python 3.7** (`carla37`: `carla-0.9.15`, `numpy==1.21.6`, `pygame==2.6.1`, `pillow`), **Python 3.13** (ROS 2 UDP terminals & robustness suite), **FFmpeg** (`libx264`).
- **Lightweight / macOS Mode:** Python 3.x + MATLAB/Simulink (`animate_overtake_mac.m`, `live_full_dashboard.m`, `CollisionAvoidanceSystem.slx`) without CARLA.
- **Native ROS 2 Mode:** Ubuntu / WSL2 with ROS 2 (`rclpy`) + `colcon build --packages-select ca_bridge`.
