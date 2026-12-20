# Panduan Integrasi: Unreal Engine 5.8 ↔ ROS 2 (WSL2) ↔ MATLAB

Arsitektur hybrid yang dipakai:
```text
Unreal Engine 5.8 (CityCompact + Ego_Intersection + Cam_TPP_Ego)
        │  UDP JSON (:9001 state, :9002 cmd) @ 20 Hz
        ▼
ROS 2 (WSL2 Ubuntu) — paket `ca_bridge`
   ├── ue_bridge_node            (injeksi noise, latency, drop_prob)
   └── collision_avoidance_node  (opsional: TTC/AEB + Stanley di ROS 2)
        │  ROS 2 Topics (/ego/state, /perception/obstacles, /vehicle/cmd)
        ▼
MATLAB / Simulink (ROS Toolbox) — `src/matlab/run_collision_avoidance_sim.m`
```

## 1. Pasang ROS 2 di WSL2 Ubuntu (sekali saja)
Di terminal **WSL2 Ubuntu** (saat ini belum ada `/opt/ros`):
```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
# Contoh ROS 2 Humble (Ubuntu 22.04) atau Jazzy (Ubuntu 24.04)
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Build paket `ca_bridge`
```bash
cd /mnt/c/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/src/ros2_ws
colcon build --packages-select ca_bridge
source install/setup.bash
```

## 3. Jalankan Simulasi
### Opsi A — Dengan Unreal Engine 5.8 (TPP kamera mobil percobaan)
1. Di Unreal Editor (`CityCompact`), klik kanan **`Cam_TPP_Ego`** → **Pilot** (kamera *third-person* di belakang `Ego_Intersection`).
2. Di Output Log (mode **Python**), jalankan:
   ```python
   py "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/ue_ros_bridge.py"
   ```
3. Di WSL2 Ubuntu, jalankan bridge ROS 2 (bisa injeksi gangguan langsung!):
   ```bash
   ros2 run ca_bridge ue_bridge_node --ros-args -p noise_std_m:=0.3 -p latency_ms:=120.0
   ```
4. Di MATLAB, ubah `MODE = "ros2"` di `src/matlab/run_collision_avoidance_sim.m` lalu jalankan **Run**.

### Opsi B — Tanpa Unreal Engine (uji cepat di terminal)
```powershell
python C:\Users\USER\Desktop\Realtime-ROS2-Autonomous-Vehicle-Safety\src\mock_ue_sim.py
```
Lalu di WSL2 Ubuntu:
```bash
ros2 launch ca_bridge ca_system.launch.py noise_std_m:=0.2 latency_ms:=80.0
```

### Opsi C — Benchmark Offline di MATLAB (langsung dapat grafik!)
Buka `src/matlab/run_collision_avoidance_sim.m` dengan `MODE = "offline"`, lalu klik **Run**.  
Hasil grafik 4 panel (Speed, Clearance, TTC, Trajectory) otomatis tersimpan ke `results/collision_avoidance_benchmark.png`.
