# Real-Time ROS 2 Autonomous Vehicle Safety (MGSC 2026)

**MathWorks Global Student Challenge 2026 — Robotics Track**

A real-time, closed-loop autonomous vehicle collision-avoidance platform integrating **CARLA 0.9.15 (UE 4.26)**, **ROS 2 Middleware (Broker / Publisher / Subscriber + native `rclpy` bridge)**, and **MATLAB / Simulink R2025b** with a **Predictive Causal AI Safety Shield (`PC-Shield`)**, **Dual 360° LiDAR (Front + Rear)**, **Dual RGB Computer Vision (Front + Backup Camera)**, **A\* Cross-City Navigation (`>110 m`)**, **Smart Shoulder Auto-Parking**, and **Reverse Braking (`REV_STOP!`)**.

> **10-Minute Final Demo Video (included directly in repository — 32.5 MB):**
> **[`results/MGSC2026_10MIN_FULL_DEMO_EN.mp4`](results/MGSC2026_10MIN_FULL_DEMO_EN.mp4)**
> *(Opening → MATLAB/Simulink Architecture → CARLA + MATLAB Visualizer → ROS 2 [3 Live Terminals] + CARLA → Robustness 9/9 & Conclusion → Outro, with subtle cabin road audio.)*

---

## One-Click Quick Start ("Sekali Jalan Aja")

Judges and teammates only need to double-click **one** launcher matching their PC/laptop GPU:

| Mode | Launcher Script | CARLA Quality & Resolution | Target Hardware |
|---|---|---|---|
| **HIGH Graphics** | [`START_HIGH_GRAPHICS.bat`](START_HIGH_GRAPHICS.bat) | `Epic` · `1280×720` · `Town10HD_Opt` | Dedicated GPU (RTX 2060 / 3060+ / 6 GB+ VRAM) |
| **LOW Graphics** | [`START_LOW_GRAPHICS.bat`](START_LOW_GRAPHICS.bat) | `Low` · `800×600` · `Town10HD_Opt` | Laptop / Integrated GPU / GTX 1050–1650 (2–4 GB VRAM) |

Both scripts automatically launch in order:
1. **CARLA 0.9.15 Server** (`Town10HD_Opt`, TCP `:2000`)
2. **3 Live ROS 2 Terminals** (`Broker :9100`, `Publisher :9101`, `Subscriber :9102`)
3. **MATLAB R2025b** (`CollisionAvoidanceSystem.slx` + `matlab_ros2_carla_loop.m` on `:9105`)
4. **CARLA HUD Simulator** (`carla_mgsc_app.py`: Dual LCD Cockpit, 3D Proximity Radar, Google-Maps A\* Map `[M]`, `KAMERA BELAKANG [B]`, Fuel/Range `[F]`, Sound Toggle `[S]`, FPP/TPP `[V]`)

---

## Hardware, PC / Laptop & MATLAB Specifications

| Component | Minimum (**LOW Graphics**) | Recommended (**HIGH Graphics**) |
|---|---|---|
| **OS** | Windows 10/11 64-bit | Windows 10/11 64-bit (or Ubuntu 22.04 for native ROS 2) |
| **CPU** | Intel Core i5 (8th Gen+) / Ryzen 5 | Intel Core i7 (11th Gen+) / Ryzen 7 |
| **RAM** | **16 GB** | **32 GB** |
| **GPU** | GTX 1050 Ti / GTX 1650 (4 GB VRAM) | RTX 3060 / 3070 / 4060+ (6–8 GB+ VRAM) |
| **Storage** | **40 GB SSD free** (CARLA + MATLAB + repo) | **60 GB NVMe SSD free** |
| **MATLAB** | **R2025b** (Simulink + Stateflow MATLAB Function; older releases rebuild via `build_simulink_model.m`; forward-compatible with `R2026+`) | **R2025b+** (optional: **System Composer** add-on to run native mode of `build_system_composer_model.m`) |
| **Python** | Conda `carla37` (**Python 3.7.12**), `carla==0.9.15`, `numpy==1.21.6`, `pygame==2.6.1`, `pillow` | Same (`requirements-carla.txt`) |

---

## Formal Engineering Architecture (Monochrome IEEE/ISO Diagrams)

### Figure 1 — System Architecture (Black & White, Rigid Orthogonal)
![Formal Black and White System Architecture](results/system_architecture_bw_ieee.png)
*Figure 1: Formal monochrome IEEE/ISO-style closed-loop system architecture separating Layer 1 (CARLA 0.9.15 / UE 4.26 plant, sensors, Dual LCD HMI, and ADAS audio), Layer 2 (ROS 2 Publisher `:9101`, Broker `:9100`, Subscriber `:9102`, and native `rclpy` bridge), and Layer 3 (Dual Perception, Sensor Fusion, PC-AI Safety Shield, Braking/AEB/Auto-Park, Stanley + Safe RL controller, and verification outputs).*

### Figure 2 — Closed-Loop Control & Safety Shield Pipeline
![Formal Black and White Control Pipeline](results/control_pipeline_bw_ieee.png)
*Figure 2: End-to-end signal flow from dual sensors (32-channel 360° LiDAR + Front/Rear RGB cameras) through multi-modal fusion, multi-horizon Predictive Causal AI Safety Shield (`0.5–2.0 s` rollout, pedestrian uncertainty cones, risk `[0..100]`), A\* cross-city planner (`>110 m`), braking/reverse/shoulder-park supervisor, and Stanley lateral actuation with ROS 2 `z⁻¹` (`50 ms`) feedback.*

---

## Simulink Model-Based Design & Verification Diagrams

### Upgraded Simulink Closed-Loop Model (`CollisionAvoidanceSystem.slx`)
![Upgraded Simulink Block Diagram](results/simulink_block_diagram.png)
*Figure 3: Exported directly from MATLAB R2025b (`print -sCollisionAvoidanceSystem -dpng -r200`). Features real runnable `MATLAB Function` blocks for front/rear LiDAR (`Perception_LiDAR_Noise`), dual front/rear cameras (`ComVis_Camera_Detector`), `Sensor_Fusion`, `PC_AI_Safety_Shield` (`ai_risk [0–100]`), `Behavior_Planner_TTC_AEB` (Safe RL + Stanley), `Braking_AEB_AutoPark` (AEB, non-stalling `AI_PRE_SLOW`, reverse auto-stop, shoulder park), `ROS2_Latency_Delay z⁻¹`, `Vehicle_Bicycle_Model` (`L = 2.85 m`), 5 Scopes, and 2 Displays. Full simulation verified: **521 discrete samples, zero errors, live `/matlab/hello` ROS 2 handshake OK**.*

### All 5 Core Simulink Subfunctions (Zoomed HD)
![All 5 Simulink Subfunctions](results/subfunctions_all_collage.png)
*Figure 4: Color-coded zoomed overview of the core `MATLAB Function` logic inside `CollisionAvoidanceSystem.slx` (LiDAR swept-path corridor & TTC, ComVis detector, multi-modal sensor fusion, Safe RL + Stanley behavior planner, and kinematic Tesla bicycle model).*

### MBD Subsystem Architecture Model (`MGSC2026_Architecture.slx`)
![MBD Architecture Model](results/system_composer_architecture.png)
*Figure 5: 9-subsystem Model-Based Design architecture generated via [`src/matlab/build_system_composer_model.m`](src/matlab/build_system_composer_model.m). Automatically uses **native System Composer** on licensed installations and cleanly falls back to an equivalent Simulink Subsystem architecture otherwise.*

---

## Test Results, Robustness Suite & Simulation Screenshots

### Automated Unit & Safety Verification (**10 / 10 PASSED**)
- [`tests/test_safety_and_navigation.py`](tests/test_safety_and_navigation.py): **5 / 5 PASSED** *(curved direction-of-travel hazard, `FOLLOW_ACC` when both lanes blocked, wrong-way mandatory brake, illegal curb/sidewalk overtake prevention, A\* branching route planner)*.
- [`tests/test_predictive_ai_safety.py`](tests/test_predictive_ai_safety.py): **5 / 5 PASSED** *(clear road zero override, pedestrian uncertainty cone, obstacle ahead override, double-yellow steer clamp, latency-aware stopping envelope)*.

### 9-Scenario ROS 2 Robustness Suite (**0 Collisions, 100.0% Safe Rate**)
![ROS 2 Robustness Suite Results](results/robustness_latency_dropout_chart.png)
*Figure 6: Results across all 9 adverse communication scenarios logged in [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) and [`results/robustness_summary.csv`](results/robustness_summary.csv): Baseline (`0 ms`), Sensor Noise (`0.25 m`), Latency (`50 / 150 / 250 ms`), Dropout (`10% / 20%`), Irregular Jitter (`80 ± 60 ms`), and `1.0 s` ROS 2 Burst Interruption. Every scenario achieved **0 collisions**, **100.0% safe rate**, and **`2.96–3.11 m` minimum obstacle clearance**.*

### MATLAB Live 5-Panel Control Dashboard
![MATLAB Live Dashboard](results/matlab_live_dashboard_snapshot.png)
*Figure 7: Live MATLAB telemetry showing obstacle avoidance trajectory, target vs. actual longitudinal velocity, smooth Stanley steering response, obstacle clearance margin above `1.5 m`, and Safe RL decision states.*

### Safe RL Training & Latency Margin Analysis
![Safe RL Safety Shield Results](results/rl_safety_shield_results.png)
*Figure 8: 350-episode Q-Learning reward convergence, decreasing mandatory safety-shield interventions, `100%` safe pass rate across `0–300 ms` latency, overtaking trajectory comparison, learned `16×4` Q-table heatmap, and clearance margin.*

### Live CARLA + MATLAB + ROS 2 Simulator Views
| CARLA FPP + MATLAB Live Closed-Loop | CARLA + 3 Live ROS 2 Terminals |
|---|---|
| ![CARLA FPP MATLAB Live](results/carla_fpp_matlab_live.png) | ![CARLA FPP ROS 2 Live](results/carla_fpp_ros2_live.png) |
*Figure 9: Live closed-loop CARLA 0.9.15 simulation running simultaneously with MATLAB R2025b (left) and the 3 active ROS 2 terminals — Broker `:9100`, Publisher `:9101`, Subscriber `:9102` (right).*

---

## Complete Project Requirements Checklist

### 1. Engineering Documentation
- [x] **System Requirements Specification (SRS)** & **Component Requirements** → [`docs/SRS_AND_COMPONENT_REQUIREMENTS.md`](docs/SRS_AND_COMPONENT_REQUIREMENTS.md)
- [x] **System Architecture Diagram (Monochrome IEEE/ISO)** → [`results/system_architecture_bw_ieee.png`](results/system_architecture_bw_ieee.png) & [`results/control_pipeline_bw_ieee.png`](results/control_pipeline_bw_ieee.png)
- [x] **ROS 2 Interface Specification** → [`docs/ROS2_INTERFACE_SPEC.md`](docs/ROS2_INTERFACE_SPEC.md)
- [x] **Test Plan & Test Cases** + **Verification & Validation Report** → [`docs/TEST_PLAN_AND_VERIFICATION_REPORT.md`](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md)

### 2. System Implementation
- [x] **ROS 2 source code**: [`src/term_broker.py`](src/term_broker.py), [`src/term_publisher.py`](src/term_publisher.py), [`src/term_subscriber.py`](src/term_subscriber.py), native `rclpy` package [`src/ros2_ws/src/ca_bridge`](src/ros2_ws/src/ca_bridge)
- [x] **MATLAB scripts (`.m`)**: [`src/matlab/matlab_ros2_carla_loop.m`](src/matlab/matlab_ros2_carla_loop.m), [`src/matlab/build_simulink_model.m`](src/matlab/build_simulink_model.m), [`src/matlab/build_system_composer_model.m`](src/matlab/build_system_composer_model.m), [`src/matlab/simulink_ros2_hook.m`](src/matlab/simulink_ros2_hook.m), [`src/matlab/train_rl_safety_shield.m`](src/matlab/train_rl_safety_shield.m)
- [x] **Simulink models (`.slx`)**: [`src/matlab/CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx) & [`src/matlab/MGSC2026_Architecture.slx`](src/matlab/MGSC2026_Architecture.slx)
- [x] **System Composer note**: Native `systemcomposer.createModel` is implemented in [`build_system_composer_model.m`](src/matlab/build_system_composer_model.m) and runs automatically whenever the **System Composer** toolbox license is active; fallback Simulink MBD model is included for unlicensed environments.
- [x] **CARLA + ROS 2 + MATLAB Integration**: [`src/carla/carla_mgsc_app.py`](src/carla/carla_mgsc_app.py), [`src/carla/predictive_ai_safety.py`](src/carla/predictive_ai_safety.py), [`requirements-carla.txt`](requirements-carla.txt), [`START_HIGH_GRAPHICS.bat`](START_HIGH_GRAPHICS.bat), [`START_LOW_GRAPHICS.bat`](START_LOW_GRAPHICS.bat)

### 3. System Testing & 4. Results
- [x] **Baseline, Latency (`50–250 ms`), Dropout (`10–20%`), Irregular Jitter, ROS 2 Burst Interruption (`1.0 s`)** → [`src/run_robustness_suite.py`](src/run_robustness_suite.py)
- [x] **CSV logs**: [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) & [`results/robustness_summary.csv`](results/robustness_summary.csv)
- [x] **Latency, Response Time, Safe Rate & Min Clearance charts**: [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png), [`results/jury_comparison_chart.png`](results/jury_comparison_chart.png), [`results/rl_safety_shield_results.png`](results/rl_safety_shield_results.png)
- [x] **Simulation screenshots & analysis**: [`results/`](results/) + [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md)

### 5. Final Submission
- [x] **Final `README.md`** (setup, dependencies, hardware specs, one-click HIGH/LOW launchers, full results)
- [x] **`LICENSE`** (MIT)
- [x] **10-Minute Final Demo Video** → [`results/MGSC2026_10MIN_FULL_DEMO_EN.mp4`](results/MGSC2026_10MIN_FULL_DEMO_EN.mp4) (`1280×720`, `600.0 s`, `32.5 MB`)
- [x] **Final Engineering Report** → [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md)
- [x] **Public GitHub Repository**: [`ezra1702/Realtime-ROS2-Autonomous-Vehicle-Safety`](https://github.com/ezra1702/Realtime-ROS2-Autonomous-Vehicle-Safety) & upstream [`JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety`](https://github.com/JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety)

---

## References
1. Hoffmann, G. M., Tomlin, C. J., Montemerlo, M., & Thrun, S. (2007). *Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing.* IEEE ACC.
2. Vogel, K. (2003). *A Comparison of Headway and Time to Collision as Safety Indicators.* Accident Analysis & Prevention.
3. DTTCNet (2024). *Dynamic Time-to-Collision Network for Autonomous Driving Safety.* IEEE.
4. Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022). *Robot Operating System 2: Design, Architecture, and Uses in the Wild.* Science Robotics.
5. Casini, D., Blass, T., Lütkeziehmann, I., & Brandenburg, B. B. (2019). *Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling.* ECRTS.
6. Dosovitskiy, A., Ros, G., Codevilla, F., Lopez, A., & Koltun, V. (2017). *CARLA: An Open Urban Driving Simulator.* CoRL.
