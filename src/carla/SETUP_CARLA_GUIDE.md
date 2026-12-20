# Quickstart: CARLA 0.9.15 + ROS 2 + MATLAB (Tinggal Pencet-Pencet!)

## 1. Setelah `G:\CARLA_0.9.15\CARLA_0.9.15.zip` Selesai Diunduh
Ekstrak ke `G:\CARLA_0.9.15\WindowsNoEditor\`, lalu install client Python `carla`:
```powershell
C:\Users\USER\miniconda3\python.exe -m pip install carla==0.9.15 numpy pygame
```

## 2. Jalankan 1-Klik!
Double-click **`src/carla/carla_launcher.bat`**:
1. Otomatis menyalakan **`CarlaUE4.exe`** (`Town03` default, lengkap dengan lampu merah, AI traffic, & fisika nyata!).
2. Membuka menu **`SAMBUNG ROS 2 UNTUK MATLAB`**:
   - Pilih Map (`Town01`–`Town10HD_Opt`), Cuaca (`ClearNoon`, `HardRainNoon`, `HardRainNight`, dll.), Mode (`rl_shield` atau `fsm_stanley`), Latensi ROS 2, & Noise LiDAR.
   - Klik **`SAMBUNG ROS 2`**, lalu **`PLAY CARLA SIMULATOR`**.
3. Di dalam simulator 3D:
   - **Layar Utama:** Kamera 3D CARLA (**tekan `V`** untuk ganti **`FPP` ↔ `TPP`**!).
   - **Kiri Atas (`LiDAR`):** **3D Point Cloud *rainbow*** real-time (`sensor.lidar.ray_cast`, 32 channel!).
   - **Kanan Atas — Dalam (`Map`):** Minimap `A → B` + posisi mobil + rintangan.
   - **Kanan Atas — Luar (`ComVis`):** Kamera depan + *bounding box* deteksi mobil.
   - **Koneksi ROS 2 & MATLAB:** Otomatis mengirim JSON `@ 20 Hz` ke `:9001` dan menerima perintah kontrol dari `:9002`!

## 3. Landasan Paper
- **Stanley Lateral:** Hoffmann et al. (*IEEE ACC 2007*)
- **TTC Risk Metric:** Vogel (*Accident Analysis & Prevention 2003*) & DTTCNet (*IEEE 2024*)
- **Safe RL + Safety Shield:** Q-Learning (`q_table.json`) + CBF/TTC runtime override
- **ROS 2 Real-Time Timing:** Macenski et al. (*Science Robotics 2022*) & Casini et al. (*ECRTS 2019*)
