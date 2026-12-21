# 🚗 Real-Time ROS 2 Autonomous Vehicle Safety (MGSC 2026)

### Real-Time Collision Avoidance, Safe RL + CBF/TTC Shield, & Closed-Loop CARLA ↔ ROS 2 ↔ MATLAB/Simulink

<p align="center">
  <img src="https://img.shields.io/badge/Competition-MathWorks%20Global%20Student%20Challenge%202026-blue" alt="Competition">
  <img src="https://img.shields.io/badge/Category-Robotics-orange" alt="Category">
  <img src="https://img.shields.io/badge/CARLA-0.9.15-1f6feb" alt="CARLA">
  <img src="https://img.shields.io/badge/ROS%202-UDP%20%26%20rclpy-22314E?logo=ros" alt="ROS 2">
  <img src="https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-orange?logo=mathworks" alt="MATLAB">
</p>

---

## 📌 Ringkasan Proyek

Sistem penghindaran tabrakan (*collision avoidance & overtaking*) kendaraan otonom secara real-time yang menghubungkan **CARLA 0.9.15**, layer komunikasi **ROS 2 (Broker/Publisher/Subscriber)**, dan **MATLAB/Simulink** sebagai otak kontrol & keselamatan:

- **Persepsi & Navigasi (CARLA HUD):** LiDAR 32-channel 360° rainbow point cloud, kamera ComVis (`CAR`, `PERSON`, `RED LIGHT`), **Radar bulat ala GTA + Full Map interaktif (`[M]`)**, kamera **`TPP` ↔ `FPP` kursi setir (`[V]`)**, dan **A\* Waypoint Route Planner (`A → B`)**.
- **Sistem Kontrol & Keselamatan (MATLAB):** **Safe RL (`q_table.json` 16×4)** + **CBF/TTC + LiDAR Safety Shield** + **Adaptive Cruise (`FOLLOW_ACC`)** + **Stanley Lateral Controller**.
- **Uji Robustness:** Injeksi `noise_std_m`, `latency_ms` (hingga `250 ms`), dan `drop_prob`.

---

## 🏗️ Arsitektur Sistem

```mermaid
flowchart LR
    subgraph CARLA["CARLA 0.9.15 (Town10HD_Opt)"]
        EGO["Ego Vehicle (Tesla Model 3)\n+ NPC Traffic & Pedestrians"]
        HUD["HUD App (carla_mgsc_app.py)\nA* Route Planner | LiDAR 360°\nComVis | GTA Map [M] | RX :9002"]
        EGO <--> HUD
    end

    subgraph ROS2["ROS 2 Layer (Pub / Sub / Broker)"]
        BROKER["ROS 2 Broker\n(term_broker.py | UDP :9100)"]
        PUB["Publisher (:9101)"]
        SUB["Subscriber (:9102)"]
        BROKER <--> PUB
        BROKER <--> SUB
    end

    subgraph MATLAB["MATLAB R2025b & Simulink"]
        LOOP["Closed-Loop Controller\n(matlab_ros2_carla_loop.m | RX :9105)\nSafe RL + Shield + FOLLOW_ACC + Stanley"]
        SLX["Simulink Model\n(CollisionAvoidanceSystem.slx)\nStartFcn / StopFcn"]
    end

    HUD -->|"/ego/state (ego, obstacles,\ncomvis, safety, destination)"| BROKER
    BROKER -->|"forward :9105"| LOOP
    LOOP -->|"/matlab/cmd (state, steer,\nthrottle, brake)"| BROKER
    BROKER -->|"forward :9002"| HUD
    SLX -.->|"/matlab/hello & /stop"| BROKER
```

---

## 📂 Struktur Repositori

```text
Realtime-ROS2-Autonomous-Vehicle-Safety/
├── START_FULL_DEMO.bat              # Launcher 1-klik Windows (CARLA + 3 ROS 2 + MATLAB)
├── requirements-carla.txt           # Dependensi Python 3.7 untuk CARLA 0.9.15
├── src/
│   ├── carla/
│   │   ├── carla_mgsc_app.py        # Simulator HUD utama (LiDAR 360°, ComVis, GTA Map, A*)
│   │   ├── carla_launcher.bat       # Launcher khusus CARLA server + HUD
│   │   └── SETUP_CARLA_GUIDE.md     # Panduan setup CARLA 0.9.15
│   ├── matlab/
│   │   ├── CollisionAvoidanceSystem.slx   # Blok diagram Simulink (+ callback ROS 2)
│   │   ├── matlab_ros2_carla_loop.m       # Controller closed-loop real-time <-> CARLA
│   │   ├── simulink_ros2_hook.m           # Hook StartFcn/StopFcn -> 3 terminal ROS 2
│   │   ├── live_full_dashboard.m          # Dashboard animasi 5 panel (offline/demo ringan)
│   │   ├── animate_overtake_mac.m         # Demo ringan khusus macOS / laptop tanpa GPU
│   │   ├── run_collision_avoidance_sim.m  # Benchmark noise & latency 250 ms
│   │   └── train_rl_safety_shield.m       # Training Safe RL Q-table + export q_table.json
│   ├── ros2_ws/src/ca_bridge/       # Paket native ROS 2 (rclpy/DDS) + q_table.json
│   ├── term_broker.py               # Broker UDP :9100 (latency/drop + notifikasi MATLAB)
│   ├── term_publisher.py            # Publisher UDP :9101
│   └── term_subscriber.py           # Subscriber UDP :9102
├── docs/
│   ├── CONTROL_SYSTEM_ARCHITECTURE.md     # 5 diagram + 6 referensi paper ilmiah
│   └── UE5_STANDALONE_EXE_DESIGN.md       # Arsip desain UE 5.8
├── results/                         # Grafik benchmark, diagram Simulink, RL results
└── simulation/unreal/               # Aset & skrip UE 5.8 (arsip sebelum migrasi CARLA)
```

---

## 🚀 Cara Menjalankan

### Opsi A — Windows (Full Stack: CARLA + ROS 2 + MATLAB)
**Prasyarat:**
- **CARLA 0.9.15** diekstrak di `G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe` *(atau set env var `CARLA_EXE`)*
- **MATLAB R2025b** dengan Simulink *(atau set env var `MATLAB_EXE`)*
- **Conda env `carla37` (Python 3.7)** berisi wheel CARLA bawaan + dependensi:
  ```powershell
  conda create -n carla37 -c conda-forge --override-channels python=3.7 -y
  conda activate carla37
  pip install "G:\CARLA_0.9.15\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.15-cp37-cp37m-win_amd64.whl"
  pip install -r requirements-carla.txt
  ```

**Jalankan 1-Klik:**
Double-click **`START_FULL_DEMO.bat`** di folder root (semua path sudah relatif memakai `%~dp0`).

**Kontrol di jendela CARLA HUD:**
| Tombol | Fungsi |
|---|---|
| **`V`** | Ganti kamera **`TPP` ↔ `FPP`** (kursi setir pengemudi) |
| **`M`** | Buka/tutup **GTA City Map** — klik di jalan mana saja untuk set tujuan **`B`** |
| **`1`–`4`** / **`R`** | Pilih tujuan preset (`Plaza` / `Harbor` / `Intersec` / `Museum`) |
| **`Esc`** | Tutup peta / keluar |

---

### Opsi B — macOS / Laptop Ringan (Tanpa CARLA 7 GB!)
Cocok untuk teman tim / demo di **MacBook Pro** atau laptop tanpa GPU diskrit:

1. **Jalankan 3 Terminal ROS 2 Python (Python 3.x biasa, tanpa library tambahan):**
   ```bash
   # Terminal 1 — Broker
   python3 src/term_broker.py --latency-ms 50 --drop 0.0

   # Terminal 2 — Publisher
   python3 src/term_publisher.py --noise 0.15

   # Terminal 3 — Subscriber (Safe RL + Shield)
   python3 src/term_subscriber.py --mode rl_shield --speed 9.0
   ```

2. **Jalankan MATLAB / Simulink (di Command Window MATLAB):**
   ```matlab
   cd('src/matlab')

   % 1) Buka blok diagram Simulink
   open_system('CollisionAvoidanceSystem.slx')

   % 2) Demo animasi ringan (khusus Mac / laptop)
   animate_overtake_mac

   % 3) Dashboard lengkap 5 panel (Safe RL + CBF/TTC + Stanley)
   live_full_dashboard

   % 4) Benchmark noise & latency 250 ms
   run_collision_avoidance_sim

   % 5) Latih ulang Q-table Safe RL & ekspor q_table.json
   train_rl_safety_shield
   ```

---

### Opsi C — ROS 2 Native (`rclpy`/DDS di Ubuntu / WSL2)
```bash
cd src/ros2_ws
colcon build --packages-select ca_bridge
source install/setup.bash
ros2 launch ca_bridge ca_system.launch.py
```

---

## 📊 Hasil Benchmark & Robustness Terverifikasi

| Skenario (`results/robustness_summary.csv`) | Avg Latency | Avg Response | Dropped Pkts | Min Clearance | Safe Rate | Hasil |
|---|---:|---:|---:|---:|---:|---|
| Baseline (`0 ms`) | `0.0 ms` | `0.0 ms` | `0` | `3.11 m` | **`100.0%`** | ✅ Pass |
| Sensor Noise (`0.25 m`) | `50.0 ms` | `50.0 ms` | `0` | `3.10 m` | **`100.0%`** | ✅ Pass |
| Latency `50 ms` / `150 ms` / `250 ms` | `50–250 ms` | `50–250 ms` | `0` | `3.08–3.10 m` | **`100.0%`** | ✅ Pass |
| Data Dropout `10%` / `20%` | `50.0 ms` | `51.1–52.1 ms` | `37 / 80` | `3.10 m` | **`100.0%`** | ✅ Pass |
| Irregular Jitter (`80 ± 60 ms`) | `80.3 ms` | `99.7 ms` | `27` | `3.09 m` | **`100.0%`** | ✅ Pass |
| ROS 2 Burst Drop (`1.0 s`) | `50.0 ms` | `50.0 ms` | `21` | `2.96 m` | **`100.0%`** | ✅ Pass |

- **CSV Logs:** [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320 rows`), [`results/robustness_summary.csv`](results/robustness_summary.csv)
- **Grafik:** `robustness_latency_dropout_chart.png`, `overtake_benchmark.png`, `rl_safety_shield_results.png`, `simulink_block_diagram.png`, `jury_comparison_chart.png`
- **Catatan Kompatibilitas MATLAB:** Model `.slx` dibangun di `R2025b` dan *forward-compatible* ke `R2026+` / `R2027+`. Jika juri memakai MATLAB **lebih lama dari `R2025b`**, jalankan `src/matlab/build_simulink_model.m` untuk membangun ulang `.slx` secara otomatis.

## 📑 Dokumentasi Engineering Formal

- **[System Requirements Specification (SRS) & Component Requirements](docs/SRS_AND_COMPONENT_REQUIREMENTS.md)**
- **[ROS 2 Interface Specification](docs/ROS2_INTERFACE_SPEC.md)**
- **[Test Plan & Verification and Validation (V&V) Report](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md)**
- **[Control System Architecture & 6 Paper References](docs/CONTROL_SYSTEM_ARCHITECTURE.md)**

---

## 🛠️ Daftar Task Perbaikan Tim (Roadmap)

Checklist konkret untuk rekan tim yang akan melanjutkan / menyempurnakan repo ini:

- [x] **Navigasi & Map `A → B` (A\* Router):** Sudah ditambahkan di `carla_mgsc_app.py` (`plan_route_waypoints`) + *dynamic stuck replanning* (`> 4.5 s`).
- [x] **Safety Wajib Sesuai Arah Gerak Perjalanan:** Koridor lengkung dinamis (*kinematic bicycle swept-path* `y_arc(x) = 0.5*(tan(steer)/2.85)*x^2`), jarak henti dinamis `d_safe_m`, `wrong_way` brake override, dan visual koridor hijau/merah di LiDAR 3D PiP (sinkron CARLA + MATLAB).
- [x] **Automated Safety & Navigation Unit Tests:** `tests/test_safety_and_navigation.py` — **5/5 PASSED**.
- [x] **Simulink `ComVis_Camera_Detector` + `Sensor_Fusion`:** Sudah dibangun & disimulasikan di `CollisionAvoidanceSystem.slx` (`Samples = 521`, callback `StartFcn`/`StopFcn` terverifikasi OK).
- [x] **Tabel & Grafik Komparasi Juri:** Dihasilkan otomatis oleh `src/matlab/generate_jury_metrics.m` (`results/jury_comparison_table.md`, `results/jury_comparison_chart.png`).
- [x] **Video Demo Pengumpulan:** `results/MGSC2026_Submission_Demo.mp4` (`53.0s`, `1280×720`, `24 FPS`, H.264, `0.89 MB`) — dibuat dengan `src/make_submission_video.py`.
- [ ] **Opsional — Upgrade Detektor ComVis ke YOLO & Native ROS 2 DDS (WSL2):** Pipeline saat ini memakai proyeksi 3D-ke-2D ground-truth & UDP bridge bergaya ROS 2 (paket native `src/ros2_ws/src/ca_bridge/` siap di-`colcon build` di Ubuntu/WSL2).

---

## 📚 Referensi Ilmiah Utama

1. **Hoffmann et al., IEEE ACC 2007** — *Stanley Lateral Path-Tracking Controller*
2. **Vogel, 2003** — *Time-to-Collision (TTC) Risk Assessment*
3. **DTTCNet, IEEE TMC 2024** (`10.1109/TMC.2024.3454122`) — *Dynamic TTC Estimation*
4. **Macenski et al., Science Robotics 2022** (`10.1126/scirobotics.abm6074`) — *ROS 2 Architecture*
5. **Casini et al., ECRTS 2019** — *Response-Time Analysis of ROS 2 Processing Chains*
6. **Safe RL + CBF Safety Filters** — *Control Barrier Function Safety Shield for Q-Learning*

Detail lengkap ada di [docs/CONTROL_SYSTEM_ARCHITECTURE.md](docs/CONTROL_SYSTEM_ARCHITECTURE.md).
