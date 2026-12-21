# Final Engineering Report — MGSC 2026 (Robotics)

**Title:** Real-Time ROS 2 Autonomous Vehicle Safety System  
**Stack:** CARLA 0.9.15 · ROS 2 (UDP Broker & Native `rclpy`) · MATLAB & Simulink R2025b  
**Repository:** `https://github.com/JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety`  

---

## 1. Problem Statement & Objectives

Autonomous vehicles must react safely to road obstacles, pedestrians, and traffic signals even under **sensor noise, communication latency, packet dropouts, jitter, and temporary outages**. This project builds and verifies a real-time closed-loop collision avoidance pipeline combining:
1. High-fidelity 3D sensing & urban driving (**CARLA 0.9.15**, `Town10HD_Opt`),
2. Modular publish/subscribe/broker messaging (**ROS 2**, with disturbance injection), and
3. Formal control, fusion, reinforcement learning, and safety shielding (**MATLAB/Simulink**).

## 2. System Architecture & Methodology

- **Perception:** 32-channel 360° LiDAR (rolling sweep buffer) + front RGB ComVis (`CAR`, `PERSON`, `RED_LIGHT`).
- **Sensor Fusion (Simulink):** Parallel `Perception_LiDAR_Noise` and `ComVis_Camera_Detector` merged in `Sensor_Fusion`.
- **Navigation:** A\* waypoint router over CARLA driving lanes (`step = 5.0 m`, lane-change penalty `3.0×`, dynamic stuck replanning `> 4.5 s`).
- **Control & Safety:**
  - **Safe RL (16×4 Q-Table)** trained over 350 episodes (`q_table.json`).
  - **Curved Direction-of-Travel Safety Corridor:** `y_arc(x) = 0.5 · (tan(δ) / 2.85) · x²` with dynamic stopping envelope `d_safe = max(5.5, 2.5 + 0.8v + v²/13)`.
  - **Mandatory `BRAKE` override** on `red_light`, `lidar_front_block`, `wrong_way` (`|heading_err| > 1.35 rad`), or `TTC < 1.8 s`.
  - **Adaptive Cruise (`FOLLOW_ACC`)** + hysteresis lane-change logic to prevent chatter/freezes.
  - **Stanley Lateral Controller** (*Hoffmann et al., IEEE ACC 2007*) tracking lane centerline waypoints.

## 3. Experimental Validation & Performance Analysis

| Scenario | Avg Latency (ms) | Avg Response (ms) | Dropped Pkts | Min Clearance (m) | Collisions | Safe Rate (%) | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| Baseline (`0 ms`) | 0.0 | 0.0 | 0 | **3.11** | 0 | **100.0** | PASS |
| Sensor Noise (`0.25 m`) | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | PASS |
| Latency `50 ms` | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | PASS |
| Latency `150 ms` | 150.0 | 151.6 | 0 | **3.09** | 0 | **100.0** | PASS |
| Latency `250 ms` | 250.0 | 250.0 | 0 | **3.08** | 0 | **100.0** | PASS |
| Dropout `10%` | 50.0 | 51.1 | 37 | **3.10** | 0 | **100.0** | PASS |
| Dropout `20%` | 50.0 | 52.1 | 80 | **3.10** | 0 | **100.0** | PASS |
| Irregular Jitter (`80±60 ms`) | 80.3 | 99.7 | 27 | **3.09** | 0 | **100.0** | PASS |
| ROS 2 Burst Drop (`1.0 s`) | 50.0 | 50.0 | 21 | **2.96** | 0 | **100.0** | PASS |

- **Normal vs. Disturbed Degradation:** From Baseline (`0 ms`, `3.11 m`) to extreme **`250 ms` latency** (`3.08 m`), clearance drops by only **`0.03 m` (0.96%)**. Even under a **`1.0 s` complete communication burst drop** (`21` consecutive dropped packets), clearance remains **`2.96 m`**, still **`1.46 m` above** the `1.50 m` minimum safe threshold.
- **Additional Automated Verification:**
  - `tests/test_safety_and_navigation.py`: **5 / 5 PASSED** (curved corridor, `FOLLOW_ACC`, `wrong_way`, no sidewalk overtake, A\* branching).
  - `CollisionAvoidanceSystem.slx`: **521 samples logged cleanly** with `StartFcn`/`StopFcn` ROS 2 hooks verified.

## 4. Conclusion & Future Work

The system meets all functional, safety, real-time, and robustness requirements with **0 collisions across all 9 operating conditions**. Future work includes running `colcon build` for the native `ca_bridge` `rclpy` package in WSL2 Ubuntu and swapping the deterministic 3D-projection ComVis layer with a YOLOv8/YOLOv11 detector.

## 5. References

1. Hoffmann et al., *IEEE ACC 2007* (Stanley Controller)
2. Vogel, *Accident Analysis & Prevention 2003* (TTC)
3. DTTCNet, *IEEE TMC 2024*, `10.1109/TMC.2024.3454122`
4. Macenski et al., *Science Robotics 2022*, `10.1126/scirobotics.abm6074`
5. Casini et al., *ECRTS 2019* (ROS 2 Timing Analysis)
6. Safe RL + Control Barrier Function (CBF) Safety Filters
