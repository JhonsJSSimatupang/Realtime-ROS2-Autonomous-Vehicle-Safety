# Real-Time ROS 2 Autonomous Vehicle Safety System

<p align="center">
  <strong>Closed-Loop Collision Avoidance · Safe RL + CBF/TTC Safety Shield · Curved Travel-Corridor Protection · Multi-Modal Sensor Fusion</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Competition-MathWorks%20Global%20Student%20Challenge%202026-0076A8?style=for-the-badge" alt="MGSC 2026">
  <img src="https://img.shields.io/badge/Category-Robotics-orange?style=for-the-badge" alt="Robotics">
  <img src="https://img.shields.io/badge/CARLA-0.9.15-1f6feb?style=for-the-badge" alt="CARLA 0.9.15">
  <img src="https://img.shields.io/badge/ROS%202-UDP%20%26%20rclpy-22314E?style=for-the-badge&logo=ros" alt="ROS 2">
  <img src="https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-orange?style=for-the-badge&logo=mathworks" alt="MATLAB">
  <img src="https://img.shields.io/badge/Robustness%20Suite-9%2F9%20PASS-3fb950?style=for-the-badge" alt="9/9 PASS">
  <img src="https://img.shields.io/badge/Unit%20Tests-5%2F5%20PASS-3fb950?style=for-the-badge" alt="5/5 PASS">
  <img src="https://img.shields.io/badge/License-BSD--2--Clause-blue?style=for-the-badge" alt="License">
</p>

---

## Executive Summary

Real-world autonomous driving systems must maintain safety under **sensor noise, communication latency, packet dropouts, jitter, and sudden outages**. This repository delivers a fully documented, verified, end-to-end **real-time closed-loop collision avoidance system** integrating:

- **CARLA 0.9.15 (`Town10HD_Opt`)** — Tesla Model 3 Ego vehicle (`FPP` driver seat & `TPP`), 32-channel 360° rainbow LiDAR, front RGB ComVis camera, A\* waypoint route planner (`A → B`), GTA-style circular radar & interactive city map (`[M]`), NPC traffic, and AI pedestrians.
- **ROS 2 Communication Layer** — Real-time Pub/Sub/Broker UDP stack (`:9100`, `:9101`, `:9102`) with runtime disturbance injection (`noise_std_m`, `latency_ms`, `drop_prob`, jitter, burst outage), **plus** a complete native `rclpy` DDS package (`src/ros2_ws/src/ca_bridge/`).
- **MATLAB & Simulink (`R2025b`)** — Multi-modal **LiDAR + ComVis Sensor Fusion**, **Safe RL (16×4 Q-table)**, **CBF/TTC + Curved Direction-of-Travel Safety Shield**, **`FOLLOW_ACC` Adaptive Cruise**, **Stanley Lateral Controller**, and live closed-loop telemetry visualization.

| Headline Metric | Verified Result | Artifact |
|---|---:|---|
| **Robustness Test Suite (9 Conditions)** | **9 / 9 (`100.0%` Safe Rate)** | [`results/robustness_summary.csv`](results/robustness_summary.csv) |
| **Total Collisions Across All Tests** | **0 Collisions** | [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) |
| **Minimum Obstacle Clearance** | **`2.96 m – 3.11 m`** *(safe ≥ `1.50 m`)* | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) |
| **Degradation (Baseline `0 ms` → `250 ms` Latency)** | **Only `-0.03 m` (`-0.96%`)** | [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md) |
| **Safety & A\* Automated Unit Tests** | **5 / 5 PASSED** | [`tests/test_safety_and_navigation.py`](tests/test_safety_and_navigation.py) |
| **Simulink Closed-Loop Verification** | **521 Samples (`OK`)** | [`src/matlab/CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx) |

---

## Live Demo Screenshots & HD Visual Gallery (12 Images)

### 1. HD Closed-Loop System Architecture Diagram
![HD Closed-Loop System Architecture](results/system_architecture_hd.png)

### 2. HD Perception, Sensor Fusion, Safety Shield & Control Pipeline
![HD Control Pipeline](results/control_pipeline_hd.png)

### 3. Live CARLA `FPP` + Real-Time MATLAB Control Visualizer
*Driver steering-wheel `FPP` view (`7.6 m/s`), 360° rainbow LiDAR (`5,416 pts`), GTA radar with pink A\* route, alongside real-time Ego Trajectory `(X,Y)`, Speed, Stanley Steer, Safety Shield, and ComVis telemetry.*
![CARLA FPP and Live MATLAB Visualizer](results/carla_fpp_matlab_live.png)

### 4. Live CARLA `FPP` + Full 3-Terminal ROS 2 Stack (0 Errors)
*Same live Ego vehicle with all 3 ROS 2 terminals scrolling in real time: **Broker (`:9100`, green)**, **Publisher (`:9101`, cyan)**, and **Subscriber (`:9102`, yellow)**.*
![CARLA FPP and 3 Scrolling ROS 2 Terminals](results/carla_fpp_ros2_live.png)

### 5. Live CARLA `TPP` Multi-Class Perception & Intersection Views
| Intersection View (`14,572 pts` LiDAR + GTA Radar + ComVis) | Smooth Cruise (`CV=4C/3P`, `LIDAR=OK`) |
|---|---|
| ![CARLA TPP Intersection](results/carla_tpp_intersection_hd.jpg) | ![CARLA TPP ComVis](results/carla_tpp_comvis_hd.jpg) |

### 6. Simulink Block Diagram (`LiDAR + ComVis → Sensor Fusion → Safety Shield → Stanley → Delay z⁻¹`)
![Simulink Block Diagram](results/simulink_block_diagram.png)

### 7. ROS 2 Robustness Suite (Baseline, Noise, Latency, Dropout, Jitter, `1.0 s` Burst Outage)
![Robustness Latency Dropout Chart](results/robustness_latency_dropout_chart.png)

### 8. Overtake Benchmarks & Safe RL Safety Shield
| Overtake Trajectory Benchmark (`0 / Noise / 250 ms`) | Safe RL + CBF/TTC Safety Shield Results |
|---|---|
| ![Overtake Benchmark](results/overtake_benchmark.png) | ![Safe RL Results](results/rl_safety_shield_results.png) |

### 9. MATLAB 5-Panel Live Dashboard & Jury Comparison Chart
| MATLAB 5-Panel Live Control Dashboard | Jury Comparison Chart |
|---|---|
| ![MATLAB Live Dashboard](results/matlab_live_dashboard_snapshot.png) | ![Jury Comparison Chart](results/jury_comparison_chart.png) |

---

## Complete Project Requirements Checklist

### 1. Engineering Documentation
| Requirement | Status | Location |
|---|---|---|
| System Requirements Specification (SRS) | ✅ Complete | [`docs/SRS_AND_COMPONENT_REQUIREMENTS.md`](docs/SRS_AND_COMPONENT_REQUIREMENTS.md) |
| Component Requirements | ✅ Complete | [`docs/SRS_AND_COMPONENT_REQUIREMENTS.md`](docs/SRS_AND_COMPONENT_REQUIREMENTS.md) (§3) |
| System Architecture Diagram | ✅ Complete | Below (Mermaid) & [`docs/CONTROL_SYSTEM_ARCHITECTURE.md`](docs/CONTROL_SYSTEM_ARCHITECTURE.md) |
| Interface Specification ROS 2 | ✅ Complete | [`docs/ROS2_INTERFACE_SPEC.md`](docs/ROS2_INTERFACE_SPEC.md) |
| Test Plan & Test Cases | ✅ Complete | [`docs/TEST_PLAN_AND_VERIFICATION_REPORT.md`](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md) (§1–§2) |
| Verification & Validation (V&V) Report | ✅ Complete | [`docs/TEST_PLAN_AND_VERIFICATION_REPORT.md`](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md) (§3–§5) |

### 2. System Implementation
| Requirement | Status | Location |
|---|---|---|
| ROS 2 source code (UDP Pub/Sub/Broker) | ✅ Complete | [`src/term_broker.py`](src/term_broker.py), [`src/term_publisher.py`](src/term_publisher.py), [`src/term_subscriber.py`](src/term_subscriber.py) |
| Native ROS 2 package (`rclpy` / DDS) | ✅ Implemented *(WSL2 build pending)* | [`src/ros2_ws/src/ca_bridge/`](src/ros2_ws/src/ca_bridge/) |
| MATLAB scripts (`.m`) | ✅ Complete | [`src/matlab/`](src/matlab/) (`matlab_ros2_carla_loop.m`, `live_full_dashboard.m`, `run_collision_avoidance_sim.m`, `train_rl_safety_shield.m`, `generate_jury_metrics.m`, `animate_overtake_mac.m`) |
| Simulink model (`.slx`) | ✅ Complete & Simulated (`521` samples) | [`src/matlab/CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx) & [`build_simulink_model.m`](src/matlab/build_simulink_model.m) |
| System Composer model | ℹ️ Not used *(optional)* | Architecture modeled in Simulink + Mermaid |
| CARLA + ROS 2 + MATLAB/Simulink integration | ✅ Complete (5 UDP ports verified) | [`src/carla/carla_mgsc_app.py`](src/carla/carla_mgsc_app.py) + [`src/matlab/matlab_ros2_carla_loop.m`](src/matlab/matlab_ros2_carla_loop.m) |
| Config files & dependencies | ✅ Complete | [`requirements-carla.txt`](requirements-carla.txt), [`START_FULL_DEMO.bat`](START_FULL_DEMO.bat), [`.gitignore`](.gitignore) |

### 3. System Testing
| Test Scenario | Status | Verification |
|---|---|---|
| Baseline testing (0 ms, no disturbance) | ✅ **PASS** (`3.11 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| Sensor noise testing (`σ = 0.25 m`) | ✅ **PASS** (`3.10 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| Latency testing (`50 / 150 / 250 ms`) | ✅ **PASS** (`3.08–3.10 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| Data dropout testing (`10% / 20%`) | ✅ **PASS** (`3.10 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| Irregular communication / jitter (`80 ± 60 ms`) | ✅ **PASS** (`3.09 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| ROS 2 communication interruption (`1.0 s` burst) | ✅ **PASS** (`2.96 m`, `0` col) | [`src/run_robustness_suite.py`](src/run_robustness_suite.py) |
| Normal vs. disturbed comparison | ✅ **PASS** (`-0.96%` clearance delta at `250 ms`) | [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md) |
| Automated unit tests (Safety Shield & A\*) | ✅ **5/5 PASS** | [`tests/test_safety_and_navigation.py`](tests/test_safety_and_navigation.py) |

### 4. Test Results & Artifacts
| Deliverable | Status | Location |
|---|---|---|
| CSV simulation logs (per-step) | ✅ Complete (`4,320` rows) | [`results/robustness_logs.csv`](results/robustness_logs.csv) |
| CSV summary table | ✅ Complete (`9` scenarios) | [`results/robustness_summary.csv`](results/robustness_summary.csv) |
| Latency graph | ✅ Complete | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) (Panel 2) |
| Response time graph | ✅ Complete | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) (Panel 3) |
| Collision rate / Safe rate graph | ✅ Complete | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) (Panel 4) & [`results/jury_comparison_chart.png`](results/jury_comparison_chart.png) |
| Minimum distance to obstacle graph | ✅ Complete | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) (Panel 1) & [`results/overtake_benchmark.png`](results/overtake_benchmark.png) |
| Simulation screenshots | ✅ Complete (8 PNGs) | Embedded above in [`results/`](results/) |
| Performance analysis | ✅ Complete | Below & [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md) |

### 5. Final Submission
| Deliverable | Status | Location / Notes |
|---|---|---|
| Final `README.md` (setup, deps, run, results) | ✅ Complete | This file |
| License (`BSD-2-Clause`) | ✅ Complete | [`LICENSE`](LICENSE) |
| Video demo (53 s pitch overview in repo) | ✅ Complete | [`results/MGSC2026_Submission_Demo.mp4`](results/MGSC2026_Submission_Demo.mp4) (`0.89 MB`) |
| Video demo (5:00 live English, local upload) | ✅ Complete locally | `results/MGSC2026_LIVE_5Min_FULL_EN.mp4` (`82.22 MB`, ready for Drive/YouTube) |
| Final engineering report | ✅ Complete | [`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md) |
| Public GitHub repository | ✅ Synced | `JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety` |
| MathWorks submission form | ⏳ User manual step | Submit repo link + video URL on official portal |

---

## System Architecture

```mermaid
flowchart LR
    subgraph CARLA["CARLA 0.9.15 (Town10HD_Opt)"]
        EGO["Ego Vehicle (Tesla Model 3)\n+ NPC Traffic & AI Pedestrians"]
        SENS["32-ch 360° LiDAR\n+ ComVis RGB Camera\n+ Main Cam (FPP/TPP)"]
        HUD["CARLA HUD (carla_mgsc_app.py)\nA* Route Planner (A→B)\nGTA Radar & Map [M] | RX :9002"]
        EGO --> SENS --> HUD
    end

    subgraph ROS2["ROS 2 Communication Layer"]
        BROKER["Broker (term_broker.py)\nUDP :9100\nLatency / Drop / Jitter"]
        PUB["Publisher (:9101)"]
        SUB["Subscriber (:9102)"]
        BROKER <--> PUB
        BROKER <--> SUB
    end

    subgraph MATLAB["MATLAB R2025b & Simulink"]
        LOOP["Closed-Loop Node\n(matlab_ros2_carla_loop.m | :9105)\nSafe RL + Shield + FOLLOW_ACC + Stanley"]
        SLX["CollisionAvoidanceSystem.slx\nLiDAR + ComVis → Sensor Fusion\n→ Safety Shield + Delay z⁻¹"]
    end

    HUD -->|"/ego/state\n(ego, obstacles, comvis,\nsafety, destination)"| BROKER
    BROKER -->|"forward :9105"| LOOP
    LOOP -->|"/matlab/cmd\n(state, steer, throttle, brake)"| BROKER
    BROKER -->|"forward :9002"| HUD
    SLX -.->|"/matlab/hello & /stop"| BROKER
```

### Real-Time Closed-Loop Sequence

```mermaid
sequenceDiagram
    participant C as CARLA HUD (:9002)
    participant B as ROS 2 Broker (:9100)
    participant M as MATLAB (:9105)

    M->>B: /matlab/hello (handshake)
    B-->>C: status CONNECTED
    loop 10–20 Hz Real-Time Loop
        C->>B: /ego/state (pose, LiDAR safety, ComVis, A* dest B)
        B->>M: Forward /ego/state (:9105)
        Note over M: Safe RL → CBF/TTC + Curved Corridor Shield<br/>→ FOLLOW_ACC / Overtake / Brake → Stanley
        M->>B: /matlab/cmd (state, steer_cmd, throttle, brake)
        B->>C: Forward cmd (:9002) with latency/drop injection
        C->>C: Apply VehicleControl & update FPP/TPP HUD
    end
```

---

## Control Laws & Safety Algorithms

1. **Curved Direction-of-Travel Safety Corridor** (`L = 2.85 m` kinematic bicycle arc):
   $$y_{\text{arc}}(x) = \frac{1}{2} \cdot \frac{\tan(\delta)}{L} \cdot x^2$$
2. **Speed-Dependent Stopping Envelope:**
   $$d_{\text{safe}}(v) = \max\!\left(5.5,\; 2.5 + 0.8v + \frac{v^2}{13.0}\right)$$
3. **Stanley Lateral Path-Tracking Law** (*Hoffmann et al., IEEE ACC 2007*):
   $$\delta = \psi_{\text{err}} + \arctan\!\left(\frac{k_{\text{stanley}} \cdot e_{\text{ct}}}{\max(3.5,\; v)}\right)$$
4. **Time-to-Collision (TTC) Risk Metric** (*Vogel, 2003; DTTCNet, IEEE TMC 2024*):
   $$\text{TTC} = \frac{\max(0.05,\; \Delta x - 3.2)}{v}$$
5. **Mandatory Safety Shield Overrides:**
   - Forces **`BRAKE`** on `red_light`, `lidar_front_block`, `wrong_way` (`|heading_err| > 1.35 rad`), or `TTC < 1.8 s`.
   - Enforces **hysteresis overtaking** (`x_min = -9.0 m` hold latch) and **adjacent-lane legality** (never overtakes onto curbs/sidewalks).
   - Uses **`FOLLOW_ACC`** (`55%` target speed) when both adjacent lanes are blocked and gap `> d_safe`.

---

## Detailed Robustness Results & Performance Analysis

Source: [`results/robustness_summary.csv`](results/robustness_summary.csv) | Per-step telemetry: [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320 rows`)

| Scenario | Avg Latency (ms) | Avg Response (ms) | Dropped Pkts | Min Clearance (m) | Collisions | Safe Rate (%) | Status |
|---|---:|---:|---:|---:|---:|---:|---|
| Baseline (`0 ms`) | 0.0 | 0.0 | 0 | **3.11** | 0 | **100.0** | ✅ PASS |
| Sensor Noise (`0.25 m`) | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | ✅ PASS |
| Latency `50 ms` | 50.0 | 50.0 | 0 | **3.10** | 0 | **100.0** | ✅ PASS |
| Latency `150 ms` | 150.0 | 151.6 | 0 | **3.09** | 0 | **100.0** | ✅ PASS |
| Latency `250 ms` | 250.0 | 250.0 | 0 | **3.08** | 0 | **100.0** | ✅ PASS |
| Dropout `10%` | 50.0 | 51.1 | 37 | **3.10** | 0 | **100.0** | ✅ PASS |
| Dropout `20%` | 50.0 | 52.1 | 80 | **3.10** | 0 | **100.0** | ✅ PASS |
| Irregular Jitter (`80 ± 60 ms`) | 80.3 | 99.7 | 27 | **3.09** | 0 | **100.0** | ✅ PASS |
| ROS 2 Burst Drop (`1.0 s`) | 50.0 | 50.0 | 21 | **2.96** | 0 | **100.0** | ✅ PASS |

### Performance Analysis
- **Latency Resilience:** Increasing end-to-end delay from `0 ms` to **`250 ms`** reduced minimum clearance by only **`0.03 m` (`3.11 m → 3.08 m`, `-0.96%`)**, maintaining more than **2×** the `1.50 m` safety threshold.
- **Dropout & Jitter Tolerance:** Under **`20%` random packet loss (`80` dropped packets)** and **`80 ± 60 ms` irregular jitter**, the last-command hold buffer + hysteresis overtaking preserved **`3.09–3.10 m`** clearance with **0 collisions**.
- **Worst-Case Burst Outage:** A complete **`1.0 s` ROS 2 outage (`21` consecutive dropped packets)** during obstacle approach resulted in **`2.96 m`** minimum clearance — still **`+1.46 m` above** the `1.50 m` safety floor.
- **Key Bug Caught & Fixed During V&V:** An initial curved-arc test without hysteresis showed `OVERTAKE_LEFT ↔ BRAKE` chatter (`0.48–0.90 m` clearance). Adding lane-clearance hysteresis restored clearance to **`2.96–3.11 m` (9/9 PASS)**.

---

## Quick Start

### Option A — Windows Full Stack (1-Click Launcher)
**Prerequisites:**
- **CARLA 0.9.15** at `G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe` *(override with `CARLA_EXE`)*
- **MATLAB & Simulink R2025b** *(override with `MATLAB_EXE`; forward-compatible to `R2026+`/`R2027+`)*
- **Conda env `carla37` (Python 3.7):**
  ```powershell
  conda create -n carla37 -c conda-forge --override-channels python=3.7 -y
  conda activate carla37
  pip install "G:\CARLA_0.9.15\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.15-cp37-cp37m-win_amd64.whl"
  pip install -r requirements-carla.txt
  ```

```powershell
.\START_FULL_DEMO.bat
```

| Key | Control |
|---|---|
| **`V`** | Switch **`TPP`** ↔ **`FPP`** (driver steering-wheel view) |
| **`M`** | Open **GTA City Map** — click any road to set destination **`B`** |
| **`1`–`4`** / **`R`** | Cycle preset destinations (`Plaza` / `Harbor` / `Intersec` / `Museum`) |
| **`Esc`** | Close map / exit |

### Option B — macOS / Lightweight Laptop (No CARLA Required)
```bash
python3 src/term_broker.py --latency-ms 50 --drop 0.0
python3 src/term_publisher.py --noise 0.15
python3 src/term_subscriber.py --mode rl_shield --speed 9.0
```
```matlab
cd('src/matlab')
open_system('CollisionAvoidanceSystem.slx')   % Simulink block diagram
live_full_dashboard                           % 5-panel live dashboard
animate_overtake_mac                          % Lightweight Mac demo
run_collision_avoidance_sim                   % Noise & 250 ms benchmark
train_rl_safety_shield                        % Retrain Q-table & export JSON
generate_jury_metrics                         % Export jury table & chart
```
> **MATLAB Compatibility Note:** `CollisionAvoidanceSystem.slx` is saved in `R2025b` (forward-compatible with `R2026+`/`R2027+`). On older releases (`< R2025b`), run **`build_simulink_model`** to rebuild `.slx` automatically.

### Option C — Native ROS 2 (`rclpy` / DDS on Ubuntu / WSL2)
```bash
cd src/ros2_ws
colcon build --packages-select ca_bridge
source install/setup.bash
ros2 launch ca_bridge ca_system.launch.py
```

### Reproduce Automated Tests, CSV Logs & Videos
```bash
python tests/test_safety_and_navigation.py     # 5/5 Safety & A* unit tests
python src/run_robustness_suite.py             # Generates CSV logs + 4-panel chart
python src/make_submission_video.py            # Generates 53s pitch overview MP4
```

---

## Transparency Notes

- **UDP Bridge vs. Native DDS:** The Windows live demo runs 3 Python UDP nodes matching ROS 2 pub/sub/broker topology and JSON schemas (`term_broker.py`, `term_publisher.py`, `term_subscriber.py`). The native `rclpy` package is implemented in [`src/ros2_ws/src/ca_bridge/`](src/ros2_ws/src/ca_bridge/) for Ubuntu/WSL2 `colcon build`.
- **ComVis Detection:** The CARLA HUD uses deterministic 3D-to-2D pinhole camera projection from ground-truth actors, ready to swap with YOLOv8/YOLOv11 using the schema in [`docs/ROS2_INTERFACE_SPEC.md`](docs/ROS2_INTERFACE_SPEC.md).
- **CARLA Interior Steering Wheel:** CARLA 0.9.15's built-in Tesla Model 3 interior mesh has a static steering wheel; physical steering actuation is verified via wheel dynamics, `STEER` telemetry, Stanley steering curves, and Ego trajectory plots.

---

## Academic References

1. **Hoffmann, G. M., Tomlin, C. J., Montemerlo, M., & Thrun, S. (2007).** *Autonomous Automobile Trajectory Tracking for Off-Road Driving.* IEEE ACC. *(Stanley Controller)*
2. **Vogel, K. (2003).** *A Comparison of Headway and Time to Collision as Safety Indicators.* Accident Analysis & Prevention. *(TTC)*
3. **DTTCNet (2024).** *IEEE Transactions on Mobile Computing.* `DOI: 10.1109/TMC.2024.3454122` *(Dynamic TTC)*
4. **Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022).** *Robot Operating System 2: Design, Architecture, and Uses in the Wild.* Science Robotics. `DOI: 10.1126/scirobotics.abm6074` *(ROS 2)*
5. **Casini, D., Blass, T., Lütkebohle, I., & Brandenburg, B. B. (2019).** *Response-Time Analysis of ROS 2 Processing Chains under Reservation-Based Scheduling.* ECRTS. *(ROS 2 Timing)*
6. **Safe RL + Control Barrier Function (CBF) Safety Filters.** *Runtime Safety Shielding for Reinforcement Learning Agents.*

---

## License

Released under the [BSD-2-Clause License](LICENSE).
