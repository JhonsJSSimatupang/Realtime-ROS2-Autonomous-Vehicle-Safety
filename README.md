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

## 📊 Hasil Benchmark Terverifikasi

| Skenario | Min Clearance | Safe Rate | Hasil |
|---|---:|---:|---|
| Baseline (0 ms) | `3.01 m` | `100%` | ✅ Pass |
| Sensor Noise | `3.01 m` | `100%` | ✅ Pass |
| High Latency (`250 ms`) | `2.98 m` | `100%` | ✅ Pass |
| Safe RL + CBF/TTC Shield @ `250 ms` | `2.73 m` (avg) | **`100.0%`** | ✅ Pass |

Lihat grafik di `results/`: `overtake_benchmark.png`, `rl_safety_shield_results.png`, `simulink_block_diagram.png`, `matlab_live_dashboard_snapshot.png`.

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
