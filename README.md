# Real-Time ROS 2 Autonomous Vehicle Safety System

<p align="center">
  <strong>Closed-Loop Collision Avoidance, Safe RL + CBF/TTC Safety Shield, Curved Travel-Corridor Protection, & Multi-Modal Sensor Fusion</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Competition-MathWorks%20Global%20Student%20Challenge%202026-0076A8?style=for-the-badge" alt="MGSC 2026">
  <img src="https://img.shields.io/badge/Category-Robotics-orange?style=for-the-badge" alt="Robotics">
  <img src="https://img.shields.io/badge/CARLA-0.9.15-1f6feb?style=for-the-badge" alt="CARLA 0.9.15">
  <img src="https://img.shields.io/badge/ROS%202-UDP%20%26%20rclpy-22314E?style=for-the-badge&logo=ros" alt="ROS 2">
  <img src="https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-orange?style=for-the-badge&logo=mathworks" alt="MATLAB">
  <img src="https://img.shields.io/badge/Robustness%20Suite-9%2F9%20PASS-3fb950?style=for-the-badge" alt="9/9 PASS">
  <img src="https://img.shields.io/badge/License-BSD--2--Clause-blue?style=for-the-badge" alt="License">
</p>

---

## Executive Summary

Autonomous driving stacks must remain safe under **sensor noise, communication latency, packet dropouts, jitter, and sudden outages**. This repository implements an end-to-end **real-time closed-loop collision avoidance system** connecting **CARLA 0.9.15**, a **ROS 2 communication layer** (UDP Pub/Sub/Broker + native `rclpy` package), and **MATLAB/Simulink** as the control, fusion, and safety verification core.

| Key Metric | Verified Result | Artifact |
|---|---:|---|
| **Robustness Scenarios Passed** | **9 / 9 (`100.0%` Safe Rate)** | [`results/robustness_summary.csv`](results/robustness_summary.csv) |
| **Collisions (0–250 ms Latency, 20% Drop, 1.0 s Burst)** | **0 Collisions** | [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) |
| **Minimum Obstacle Clearance** | **`2.96 m – 3.11 m`** *(threshold `1.50 m`)* | [`results/robustness_latency_dropout_chart.png`](results/robustness_latency_dropout_chart.png) |
| **Automated Safety & A\* Unit Tests** | **5 / 5 PASSED** | [`tests/test_safety_and_navigation.py`](tests/test_safety_and_navigation.py) |
| **Simulink Closed-Loop Verification** | **521 Logged Samples (`OK`)** | [`src/matlab/CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx) |

---

## System Architecture

```mermaid
flowchart LR
    subgraph CARLA["CARLA 0.9.15 (Town10HD_Opt)"]
        EGO["Ego Vehicle (Tesla Model 3)\n+ NPC Traffic & Pedestrians"]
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
    B-->>C: CONNECTED notification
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

## Visual Results Gallery

### 1. Simulink Block Diagram (`LiDAR + ComVis → Sensor Fusion → Safety Shield → Stanley`)
![Simulink Block Diagram](results/simulink_block_diagram.png)

### 2. ROS 2 Robustness Suite (9 Scenarios: Baseline, Noise, Latency, Dropout, Jitter, Burst Outage)
![Robustness Chart](results/robustness_latency_dropout_chart.png)

### 3. Safe RL + CBF/TTC Safety Shield & MATLAB 5-Panel Live Dashboard
| Safe RL Safety Shield | MATLAB 5-Panel Live Dashboard |
|---|---|
| ![Safe RL Shield](results/rl_safety_shield_results.png) | ![MATLAB Live Dashboard](results/matlab_live_dashboard_snapshot.png) |

---

## Control & Safety Stack

1. **Multi-Modal Perception & Sensor Fusion:**
   - **32-Channel 360° LiDAR** (rolling sweep ring buffer) detects spatial obstacles and computes TTC.
   - **ComVis Front RGB Camera** (`320×180`, `FOV 75°`) provides semantic class labels (`CAR`, `PERSON`, `RED_LIGHT`).
2. **A\* Road-Graph Route Planner (`A → B`):**
   - Computes shortest drivable path over CARLA waypoints (`step = 5.0 m`), heavily penalizing unnecessary lane changes (`3.0×`), with automatic replanning if off-route (`> 18 m`) or jammed (`> 4.5 s`).
3. **Direction-of-Travel Mandatory Safety Shield:**
   - **Curved swept-path corridor** using the kinematic bicycle model (`L = 2.85 m`): `y_arc(x) = 0.5 · (tan(δ) / L) · x²`.
   - **Speed-dependent stopping envelope:** `d_safe = max(5.5, 2.5 + 0.8v + v² / 13.0)`.
   - **Mandatory `BRAKE` override** on `red_light`, `lidar_front_block`, `wrong_way` (`|heading_err| > 1.35 rad`), or `TTC < 1.8 s`.
   - **Lane legality guard:** blocks overtaking into curbs/sidewalks unless a same-direction drivable lane exists.
4. **Adaptive Cruise (`FOLLOW_ACC`) + Hysteresis Overtaking:**
   - Smoothly follows traffic when both adjacent lanes are blocked and gap `> d_safe`, eliminating stop-and-go chatter and intersection freezes.
5. **Stanley Lateral Controller** (*Hoffmann et al., IEEE ACC 2007*):
   - Computes steering relative to the current lane centerline waypoint (`wp.transform.location`), preventing curve cutting across center lines.
6. **Safe RL (`Q-Learning`) Policy:**
   - Trained 16×4 Q-table ([`q_table.json`](src/ros2_ws/src/ca_bridge/ca_bridge/q_table.json)) wrapped inside the deterministic CBF/TTC Safety Shield.

---

## Repository Structure

```text
Realtime-ROS2-Autonomous-Vehicle-Safety/
├── START_FULL_DEMO.bat                 # 1-click Windows full-stack launcher (relative paths)
├── RECORD_5MIN_DEMO.bat                # Full-screen 5-min FFmpeg recorder helper
├── requirements-carla.txt              # Python 3.7 dependencies for CARLA 0.9.15
├── LICENSE                             # BSD-2-Clause License
├── docs/
│   ├── SRS_AND_COMPONENT_REQUIREMENTS.md   # Formal SRS & component requirements
│   ├── ROS2_INTERFACE_SPEC.md              # Complete topic, port, & JSON schema spec
│   ├── TEST_PLAN_AND_VERIFICATION_REPORT.md# Test plan, test cases, & V&V report
│   └── CONTROL_SYSTEM_ARCHITECTURE.md      # 5 Mermaid diagrams & 6 academic papers
├── src/
│   ├── carla/
│   │   ├── carla_mgsc_app.py           # Main HUD: LiDAR 360°, ComVis, GTA Map [M], FPP [V], A*
│   │   ├── carla_launcher.bat          # CARLA-only launcher
│   │   └── SETUP_CARLA_GUIDE.md        # CARLA 0.9.15 setup instructions
│   ├── matlab/
│   │   ├── CollisionAvoidanceSystem.slx# Upgraded Simulink model (with ROS 2 Start/Stop hooks)
│   │   ├── build_simulink_model.m      # Programmatic Simulink builder (for MATLAB < R2025b)
│   │   ├── matlab_ros2_carla_loop.m    # Live closed-loop controller <-> CARLA (:9105)
│   │   ├── simulink_ros2_hook.m        # Simulink StartFcn/StopFcn -> 3 ROS 2 CMD windows
│   │   ├── live_full_dashboard.m       # Standalone 5-panel live animation dashboard
│   │   ├── animate_overtake_mac.m      # Lightweight demo for macOS / non-GPU laptops
│   │   ├── run_collision_avoidance_sim.m # Baseline/Noise/250 ms benchmark
│   │   ├── train_rl_safety_shield.m    # Safe RL training + q_table.json exporter
│   │   └── generate_jury_metrics.m     # Generates jury comparison table & PNG chart
│   ├── ros2_ws/src/ca_bridge/          # Native ROS 2 package (rclpy/DDS) + q_table.json
│   ├── term_broker.py                  # ROS 2 UDP Broker (:9100) + latency/drop injection
│   ├── term_publisher.py               # ROS 2 UDP Publisher (:9101)
│   ├── term_subscriber.py              # ROS 2 UDP Subscriber (:9102)
│   ├── run_robustness_suite.py         # 9-scenario disturbance suite -> CSV & 4-panel PNG
│   ├── record_live_demo.py             # 100% live 5:00 English compositor video recorder
│   └── make_storyboard_video.py        # Storyboard MP4 video generator
├── tests/
│   └── test_safety_and_navigation.py   # 5 automated unit tests (safety shield & A*)
└── results/
    ├── robustness_logs.csv             # 4,320 rows of per-step simulation telemetry
    ├── robustness_summary.csv          # Summary metrics across all 9 scenarios
    ├── robustness_latency_dropout_chart.png
    ├── simulink_block_diagram.png
    ├── jury_comparison_table.md & jury_comparison_chart.png
    ├── rl_safety_shield_results.png & overtake_benchmark.png
    ├── matlab_live_dashboard_snapshot.png
    └── MGSC2026_Submission_Demo.mp4    # Pitch overview video (53s, 0.89 MB)
```

---

## Quick Start

### Option A — Windows Full Stack (CARLA 0.9.15 + ROS 2 + MATLAB/Simulink)

**Prerequisites:**
- **CARLA 0.9.15** extracted at `G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe` *(override via `CARLA_EXE`)*
- **MATLAB & Simulink R2025b** *(override via `MATLAB_EXE`, forward-compatible with `R2026+`/`R2027+`)*
- **Conda env `carla37` (Python 3.7)** with bundled CARLA wheel:
  ```powershell
  conda create -n carla37 -c conda-forge --override-channels python=3.7 -y
  conda activate carla37
  pip install "G:\CARLA_0.9.15\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.15-cp37-cp37m-win_amd64.whl"
  pip install -r requirements-carla.txt
  ```

**Run Everything in 1 Click:**
```powershell
.\START_FULL_DEMO.bat
```

**CARLA HUD Controls:**
| Key | Action |
|---|---|
| **`V`** | Toggle **`TPP`** ↔ **`FPP`** (driver steering-wheel view) |
| **`M`** | Open/close **GTA City Map** — click any road to set destination **`B`** |
| **`1`–`4`** / **`R`** | Switch preset destinations (`Plaza` / `Harbor` / `Intersec` / `Museum`) |
| **`Esc`** | Close map / exit |

---

### Option B — macOS / Lightweight Laptop (No CARLA Required)

```bash
# Run 3 ROS 2-style Python 3 terminals
python3 src/term_broker.py --latency-ms 50 --drop 0.0
python3 src/term_publisher.py --noise 0.15
python3 src/term_subscriber.py --mode rl_shield --speed 9.0
```

```matlab
% In MATLAB Command Window
cd('src/matlab')
open_system('CollisionAvoidanceSystem.slx')   % Simulink block diagram
live_full_dashboard                           % 5-panel live dashboard
animate_overtake_mac                          % Lightweight Mac demo
run_collision_avoidance_sim                   % Noise & 250 ms benchmark
train_rl_safety_shield                        % Retrain Safe RL Q-table
generate_jury_metrics                         % Export jury table & chart
```

> **MATLAB Version Compatibility:** `CollisionAvoidanceSystem.slx` is saved in `R2025b` and is **forward-compatible** with `R2026a/b` and newer releases. If using an older MATLAB release (`< R2025b`), run **`build_simulink_model`** to rebuild the `.slx` automatically.

---

### Option C — Native ROS 2 (`rclpy` / DDS on Ubuntu or WSL2)

```bash
cd src/ros2_ws
colcon build --packages-select ca_bridge
source install/setup.bash
ros2 launch ca_bridge ca_system.launch.py
```

---

### Reproduce All Automated Tests & Robustness CSV Logs

```bash
python tests/test_safety_and_navigation.py     # 5/5 Safety & A* unit tests
python src/run_robustness_suite.py             # Generates CSV logs + 4-panel PNG
```

---

## Verified Robustness Results

Source: [`results/robustness_summary.csv`](results/robustness_summary.csv) | Full per-step log: [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320 rows`)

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

---

## Engineering Documentation

| Document | Contents |
|---|---|
| [`docs/SRS_AND_COMPONENT_REQUIREMENTS.md`](docs/SRS_AND_COMPONENT_REQUIREMENTS.md) | Formal System & Component Requirements (`REQ-SYS-*`, `REQ-CAR-*`, `REQ-ROS-*`, `REQ-MAT-*`) |
| [`docs/ROS2_INTERFACE_SPEC.md`](docs/ROS2_INTERFACE_SPEC.md) | Ports, coordinate frames, topic catalog, JSON schemas, & native `rclpy` mapping |
| [`docs/TEST_PLAN_AND_VERIFICATION_REPORT.md`](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md) | Test Plan, Test Cases, 9/9 Robustness V&V Report, & Engineering Findings |
| [`docs/CONTROL_SYSTEM_ARCHITECTURE.md`](docs/CONTROL_SYSTEM_ARCHITECTURE.md) | 5 Mermaid diagrams & 6 verified academic paper references |

---

## Demo Videos & Transparency Notes

- **Overview Video (in repo):** [`results/MGSC2026_Submission_Demo.mp4`](results/MGSC2026_Submission_Demo.mp4) (`53 s`, `0.89 MB`, `1280×720`)
- **Full Live 5:00 English Video (local / upload link):** `results/MGSC2026_LIVE_5Min_FULL_EN.mp4` (`300 s`, `82.22 MB`, `1280×720`, 20 FPS — generated by `src/record_live_demo.py`, showcasing live CARLA `FPP` driving + live MATLAB telemetry graphs + 3 live scrolling ROS 2 terminals with 0 errors)
- **Transparency Notes:**
  1. The Windows live demo uses 3 Python UDP nodes matching ROS 2 pub/sub/broker topology and JSON schemas; the native `rclpy` DDS package is provided in [`src/ros2_ws/src/ca_bridge/`](src/ros2_ws/src/ca_bridge/).
  2. The CARLA HUD `ComVis` overlay uses deterministic 3D-to-2D pinhole projection from ground truth; it is ready to be swapped with YOLOv8/YOLOv11 using the schema in `docs/ROS2_INTERFACE_SPEC.md`.
  3. CARLA 0.9.15's built-in Tesla Model 3 interior steering-wheel mesh is static; real steering actuation is verified via wheel physics, `STEER` telemetry, Stanley steering plots, and trajectory curvature.

---

## Academic References

1. **Hoffmann, G. M., Tomlin, C. J., Montemerlo, M., & Thrun, S. (2007).** *Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing.* IEEE American Control Conference (ACC). *(Stanley Controller)*
2. **Vogel, K. (2003).** *A Comparison of Headway and Time to Collision as Safety Indicators.* Accident Analysis & Prevention. *(TTC Risk Metric)*
3. **DTTCNet (2024).** *IEEE Transactions on Mobile Computing.* `DOI: 10.1109/TMC.2024.3454122` *(Dynamic TTC Estimation)*
4. **Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022).** *Robot Operating System 2: Design, Architecture, and Uses in the Wild.* Science Robotics. `DOI: 10.1126/scirobotics.abm6074` *(ROS 2 DDS Architecture)*
5. **Casini, D., Blass, T., Lütkebohle, I., & Brandenburg, B. B. (2019).** *Response-Time Analysis of ROS 2 Processing Chains under Reservation-Based Scheduling.* ECRTS 2019. *(Real-Time ROS 2 Timing)*
6. **Safe RL + Control Barrier Function (CBF) Safety Filters.** *Formal Runtime Safety Shielding for Reinforcement Learning Agents.*

---

## License

Released under the [BSD-2-Clause License](LICENSE).
