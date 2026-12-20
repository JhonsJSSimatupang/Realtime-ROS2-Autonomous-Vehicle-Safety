# Diagram Sistem Kontrol Lengkap & Paper Acuan (*Underrated* + Utama)

Dokumen ini disiapkan untuk **MathWorks Global Student Challenge 2026** — membuktikan arsitektur **Unreal Engine 5.8 ↔ ROS 2 ↔ Safe RL + CBF/TTC Safety Shield ↔ MATLAB/Simulink**.

---

## 1. Arsitektur End-to-End (UE 5.8 ↔ ROS 2 ↔ MATLAB)

```mermaid
flowchart TB
    subgraph UE["Unreal Engine 5.8 (CityCompact)"]
        EGO["Ego_Intersection\n(LiDAR + Kamera + Radar)"]
        TPP["Cam_TPP_Ego\n(Third-Person Camera)"]
        OBS["3 Rintangan\n(Cones, Barricade, Stalled Car)"]
        BR["ue_ros_bridge.py\n(UDP JSON @ 20 Hz)"]
    end

    subgraph ROS["ROS 2 (WSL2 Ubuntu) — ca_bridge"]
        UBN["ue_bridge_node\n(Noise / Latency / Drop Injector)"]
        CAN["collision_avoidance_node\n(FSM + Stanley + TTC/AEB)"]
        RLN["rl_safety_node\n(Q-Learning + CBF/TTC Shield)"]
    end

    subgraph ML["MATLAB R2025b / Simulink"]
        TRN["train_rl_safety_shield.m\n(350 Episodes -> q_table.json)"]
        SLX["CollisionAvoidanceSystem.slx\n(Closed-Loop Block Diagram)"]
        BM["run_collision_avoidance_sim.m\n(Latency & Noise Benchmark)"]
    end

    EGO --- TPP
    EGO --> BR
    OBS --> BR
    BR -->|"UDP :9001"| UBN
    UBN -->|"/ego/state"| CAN
    UBN -->|"/perception/obstacles"| CAN
    UBN -->|"/ego/state"| RLN
    UBN -->|"/perception/obstacles"| RLN
    TRN -->|"export q_table.json"| RLN
    RLN -->|"/vehicle/cmd"| UBN
    CAN -->|"/vehicle/cmd"| UBN
    UBN -->|"UDP :9002"| BR
    BR --> EGO
    SLX -.->|"ROS Toolbox"| ROS
    BM -.->|"results/*.png"| ROS
```

---

## 2. Diagram Blok Kontrol *Closed-Loop* (Safe RL + Safety Shield + Stanley)

```mermaid
flowchart LR
    REF["Setpoint\nv_ref = 9.0 m/s\ny_home = -1.75 m"] --> RL["Q-Learning Policy\nargmax Q(s, a)"]
    PER["LiDAR/Radar\n+ Gaussian Noise"] --> ST_ENC["State Encoder\n[hb, rb, lb, in_home]"]
    ST_ENC --> RL
    ST_ENC --> SHIELD["CBF / TTC Safety Shield\n(Hard Runtime Override)"]
    RL -->|"a_rl"| SHIELD
    SHIELD -->|"a_safe"| MAP["Target Lane & Speed\ny_target, v_target"]
    REF --> MAP
    MAP --> STAN["Stanley Controller\ndelta = -yaw + atan2(k*e_y, v)"]
    MAP --> LONG["Longitudinal Controller\nAccel / Adaptive Brake / AEB"]
    STAN --> DEL["ROS 2 Latency Delay\n(0-250 ms)"]
    LONG --> DEL
    DEL --> PLANT["Vehicle Bicycle Model\n(L = 2.75 m, dt = 0.05 s)"]
    PLANT --> FB["State Feedback\n[x, y, yaw, v]"]
    FB --> PER
    FB --> ST_ENC
    FB --> STAN
    FB --> LONG
```

---

## 3. State Machine Pengambilan Keputusan (Overtake + Fail-Safe AEB)

```mermaid
stateDiagram-v2
    [*] --> CRUISE
    CRUISE --> OVERTAKE_RIGHT : home_blocked && !right_blocked
    CRUISE --> OVERTAKE_LEFT : home_blocked && right_blocked && !left_blocked
    CRUISE --> AEB_STOP : home_blocked && right_blocked && left_blocked
    OVERTAKE_RIGHT --> RETURN_LANE : !home_blocked && |y - y_home| > 0.35 m
    OVERTAKE_LEFT --> RETURN_LANE : !home_blocked && |y - y_home| > 0.35 m
    OVERTAKE_RIGHT --> AEB_STOP : TTC < 1.4 s
    OVERTAKE_LEFT --> AEB_STOP : TTC < 1.4 s
    RETURN_LANE --> CRUISE : |y - y_home| <= 0.35 m
    RETURN_LANE --> OVERTAKE_RIGHT : home_blocked && !right_blocked
    AEB_STOP --> CRUISE : TTC >= 3.5 s && !home_blocked
```

---

## 4. Sequence Diagram Training & Runtime Safe RL + Shield

```mermaid
sequenceDiagram
    participant ML as MATLAB (Trainer)
    participant Q as q_table.json
    participant UE as UE 5.8 Bridge
    participant ROS as ROS 2 (ue_bridge_node)
    participant RL as rl_safety_node
    participant SH as CBF/TTC Shield

    ML->>ML: Train Q-Learning (350 episodes, 0-250 ms delay)
    ML->>Q: Export learned Q-table (16x4)
    RL->>Q: Load q_table.json on startup
    loop Every 50 ms (20 Hz)
        UE->>ROS: Ego state + Obstacles (UDP :9001)
        ROS->>RL: /ego/state + /perception/obstacles (+ noise/drop)
        RL->>RL: Propose action a_rl = argmax Q(s, a)
        RL->>SH: Validate (a_rl, lane_occupancy, TTC)
        SH-->>RL: Safe action a_safe (override if unsafe)
        RL->>ROS: /vehicle/cmd (steer, accel, brake, aeb)
        ROS->>UE: Delayed command (UDP :9002, + latency_ms)
    end
```

---

## 5. Grafik Komunikasi & Timing ROS 2

```mermaid
flowchart LR
    T1["/ego/state\nstd_msgs/String (JSON)\n20 Hz"]
    T2["/perception/obstacles\nstd_msgs/String (JSON)\n20 Hz"]
    T3["/metrics/latency_ms\nstd_msgs/Float32\n20 Hz"]
    T4["/metrics/rl_action\nstd_msgs/String\n20 Hz"]
    T5["/metrics/shield_active\nstd_msgs/Bool\n20 Hz"]
    T6["/metrics/min_ttc_s\nstd_msgs/Float32\n20 Hz"]
    T7["/vehicle/cmd\nstd_msgs/String (JSON)\n20 Hz"]

    UB["ue_bridge_node"] --> T1 & T2 & T3
    T1 & T2 --> RL["rl_safety_node"]
    RL --> T4 & T5 & T6 & T7
    T7 --> UB
```

---

## 6. Paper Acuan (Utama + *Underrated Gems* untuk Juri)

### A. Paper *Underrated* yang Jarang Dipakai Peserta Lomba (Nilai Plus Tinggi!)
1. **Daniel Casini, Tobias Blaß, Ingo Lütkebohle, & Björn B. Brandenburg**, *"Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling,"* **31st Euromicro Conference on Real-Time Systems (ECRTS 2019)**.  
   - *Kenapa underrated:* Menjelaskan perilaku **non-preemptive executor & priority inversion di ROS 2** secara matematis — sangat kuat untuk membuktikan analisis latensi real-time!
2. **Safe Reinforcement Learning with Control Barrier Function (CBF) Safety Filters (IEEE / arXiv):**  
   - Paradigma *Runtime Safety Filter*: RL menentukan manuver optimal (*overtake/lane-change*), sementara **CBF/TTC Safety Shield** memotong paksa aksi yang melanggar batas aman sebelum dikirim ke aktuator.

### B. Paper Fondasi Utama
3. **Gabriel M. Hoffmann, Claire J. Tomlin, Michael Montemerlo, & Sebastian Thrun**, *"Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing,"* **IEEE American Control Conference (ACC), 2007**. *(Stanley Lateral Controller — bukti kestabilan asimtotik global.)*
4. **Katja Vogel**, *"A comparison of headway and time to collision as safety indicators,"* **Accident Analysis & Prevention**, vol. 35, no. 3, pp. 427–433, 2003. *(Metrik kritis TTC.)*
5. **DTTCNet**, *"Time-to-Collision Estimation With Autonomous Emergency Braking Using Multi-Scale Transformer Network,"* **IEEE**, 2024. DOI: `10.1109/TMC.2024.3454122`.
6. **Steven Macenski, Tully Foote, Brian Gerkey, Chris Lalancette, & William Woodall**, *"Robot Operating System 2: Design, architecture, and uses in the wild,"* **Science Robotics**, vol. 7, no. 66, eabm6074, 2022. DOI: `10.1126/scirobotics.abm6074`.
