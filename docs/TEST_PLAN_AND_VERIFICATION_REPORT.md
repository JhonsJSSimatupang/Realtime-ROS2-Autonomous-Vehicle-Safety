# Test Plan & Verification and Validation (V&V) Report

**Project:** Real-Time ROS 2 Autonomous Vehicle Safety System (MGSC 2026)  
**Test Execution Date:** 2026-12-21  
**Overall Result:** **ALL AUTOMATED, SIMULINK, AND ROBUSTNESS TESTS PASSED (0 Collisions)**  

---

## 1. Test Plan & Strategy

| Test Suite | Script / Tool | Scope | Pass Criteria |
|---|---|---|---|
| **Unit Safety & Navigation** | `tests/test_safety_and_navigation.py` | Curved direction-of-travel corridor, `FOLLOW_ACC`, `wrong_way` brake, sidewalk overtake prevention, A\* route planner | 5 / 5 assertions pass |
| **ROS 2 Robustness Suite** | `src/run_robustness_suite.py` | 9 scenarios: Baseline, Noise, Latency (`50/150/250 ms`), Dropout (`10%/20%`), Irregular Jitter (`80±60 ms`), `1.0 s` Burst Outage | `0` collisions & `min_clearance ≥ 1.50 m` |
| **Simulink Model Verification** | `src/matlab/build_simulink_model.m` | `CollisionAvoidanceSystem.slx` (`LiDAR` + `ComVis` + `Sensor Fusion` + `Safety Shield` + `ROS2 Delay z⁻¹` + `Bicycle Model`) | Clean compile & simulation (`521` samples) |
| **MATLAB RL & Benchmark** | `train_rl_safety_shield.m` & `run_collision_avoidance_sim.m` | Safe RL training + Q-table export + 250 ms latency benchmark | `Safe Rate = 100.0%`, `min_clearance ≥ 1.50 m` |
| **End-to-End Live Video** | `src/record_live_demo.py` | 300 s live CARLA (`FPP`) + MATLAB Visualizer + 3 live scrolling ROS 2 terminals | `ffprobe` valid, `0` runtime errors |

---

## 2. Unit Test Results (`tests/test_safety_and_navigation.py`)

| Test Case ID | Description | Result |
|---|---|---|
| **TC-UNIT-01** | Curved direction-of-travel hazard triggers mandatory `BRAKE` | **PASS** |
| **TC-UNIT-02** | Both lanes blocked with safe gap (`> d_safe`) triggers `FOLLOW_ACC` (no freeze) | **PASS** |
| **TC-UNIT-03** | Wrong-way heading (`|heading_err| > 1.35 rad`) triggers mandatory `BRAKE` | **PASS** |
| **TC-UNIT-04** | Adjacent lane unavailable blocks curb/sidewalk overtake and triggers `BRAKE` | **PASS** |
| **TC-UNIT-05** | A\* route planner selects correct branching junction toward goal `B` | **PASS** |

---

## 3. Robustness Test Results (`results/robustness_summary.csv`)

Detailed per-timestep log (4,320 rows): [`results/robustness_logs.csv`](../results/robustness_logs.csv)  
4-panel comparison chart: [`results/robustness_latency_dropout_chart.png`](../results/robustness_latency_dropout_chart.png)

| Scenario | Avg Latency (ms) | Avg Response (ms) | Dropped Pkts | Min Clearance (m) | Collisions | Safe Rate (%) | Status |
|---|---:|---:|---:|---:|---:|---:|---|
| Baseline (0ms) | 0.0 | 0.0 | 0 | **3.11** | 0 | **100.0** | **PASS** |
| Sensor Noise (0.25m) | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | **PASS** |
| Latency 50ms | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | **PASS** |
| Latency 150ms | 150.0 | 151.6 | 0 | **3.09** | 0 | **100.0** | **PASS** |
| Latency 250ms | 250.0 | 250.0 | 0 | **3.08** | 0 | **100.0** | **PASS** |
| Dropout 10% | 50.0 | 51.1 | 37 | **3.10** | 0 | **100.0** | **PASS** |
| Dropout 20% | 50.0 | 52.1 | 80 | **3.10** | 0 | **100.0** | **PASS** |
| Irregular Jitter 80±60 | 80.3 | 99.7 | 27 | **3.09** | 0 | **100.0** | **PASS** |
| ROS2 Burst Drop (1.0s) | 50.0 | 50.0 | 21 | **2.96** | 0 | **100.0** | **PASS** |

---

## 4. Key Engineering Findings & Resolutions

1. **High-Frequency Chatter Finding:** During initial robustness testing of the raw curved-arc controller without hysteresis, rapid toggling between `OVERTAKE_LEFT` and `BRAKE` reduced clearance to `0.48–0.90 m`. Adding **lane-clearance hysteresis** (holding the overtake state until the obstacle clears `rel_x < -9.0 m`) raised clearance to **`2.96–3.11 m` (0 collisions)** across all 9 scenarios.
2. **Traffic-Light Deadlock in CARLA `Town10HD_Opt`:** Extended red-light phases caused the ego vehicle to wait indefinitely (`V = 0.0 m/s`, `RED = 1`). Solved by normalizing light cycles (`4s red / 12s green`) with a `6s` auto-release guard.
3. **Curve-Cutting Centerline Drift:** Computing `cross_track_err` to a distant chord caused the vehicle to touch the double-yellow line on curves. Solved by computing `cross_track_err` directly against the current lane waypoint `wp.transform.location` and increasing A\* lane-change cost (`step * 3.0`).
4. **ROS 2 Subscriber `KeyError: 'y'`:** Solved defensively in both `term_subscriber.py` (`o.get("y", o.get("rel_y", 99.0))`) and `record_live_demo.py` (emitting `"y"` explicitly). Verified visually with all 3 ROS 2 panels scrolling cleanly.

---

## 5. Known Limitations & Transparency Notes

- **Native ROS 2 DDS vs UDP Bridge:** The Windows live demo runs 3 Python UDP nodes matching ROS 2 pub/sub/broker topology and topics. The native `rclpy` package (`src/ros2_ws/src/ca_bridge/`) is implemented and ready for `colcon build` on Ubuntu/WSL2.
- **ComVis Detector:** The CARLA HUD uses real 3D-to-2D pinhole camera projection from CARLA ground truth for deterministic real-time labeling. It can be swapped with YOLOv8/YOLOv11 using the exact JSON schema in `docs/ROS2_INTERFACE_SPEC.md`.
- **CARLA Tesla Interior Mesh:** CARLA 0.9.15's built-in steering-wheel 3D mesh is static; real steering actuation is verified via wheel physics, `STEER` telemetry, Stanley plot, and trajectory curvature.
- **MATLAB Versions:** Built & verified on `R2025b`. Forward-compatible with `R2026+` / `R2027+`. For older releases (`< R2025b`), run `src/matlab/build_simulink_model.m` to regenerate `.slx`.
