# Blueprint: Standalone UE 5.8 `.exe` Game Simulator (MGSC 2026)

Hasil penyelarasan `/grill-me` — arsitektur lengkap game **3D standalone (`ROS2CollisionSim.exe`)** yang terhubung dua arah dengan **ROS 2 & MATLAB**.

## Keputusan Desain Final
1. **Navigasi A → B:** Pemain memilih **Titik Awal (A)** dan **Tujuan (B)** di menu/minimap → **ROS 2 + MATLAB** menghitung rute dan menggerakkan mobil otomatis melewati rintangan.
2. **Gerbang Koneksi Wajib:** Menu utama di dalam game UE 5.8 berisi input IP/Port ROS 2, tombol **`CONNECT ROS 2`**, indikator status (**`Game ↔ ROS 2 ↔ MATLAB`**), dan tombol **`START`** terkunci sampai koneksi aktif *(tersedia tombol `Dev Bypass` opsional untuk uji cepat)*.
3. **LiDAR 360°, Computer Vision & Kamera FPP/TPP:**
   - **LiDAR 3D Point Cloud Multi-Channel (Gaya Velodyne/Ouster):** `LineTraceSingleByChannel` multi-ring (`16` ring vertikal × `120` sudut horizontal = `1.920` titik/scan @ 10–20 Hz) dengan pewarnaan *rainbow/turbo* berdasarkan tinggi (`Z`)/jarak/intensitas + toggle tampilan **3D Normal ↔ Point Cloud (`L` key)** + streaming `sensor_msgs/PointCloud2` ke **RViz2 / MATLAB `pcshow()`**.
   - **Computer Vision (ComVis) Deteksi Mobil/Objek:** Kamera depan (`SceneCaptureComponent2D`) mendeteksi mobil, *cone*, *barricade*, pejalan kaki, & lampu merah; ketika objek terdeteksi, sinyal langsung memicu **ROS 2 / MATLAB** untuk bermanuver (*overtake* / pengereman).
   - **Switch Kamera `FPP` ↔ `TPP` (tombol `V` / HUD):**
     - **TPP (*Third-Person*):** mengikuti dari belakang-atas `Ego_Intersection` (`-7,8 m`, `z = +2,9 m`).
     - **FPP (*First-Person*):** sudut pandang kaca depan/kokpit menghadap lurus ke jalan bersama *overlay* deteksi ComVis.
4. **Komponen Peta `CityCompact`:** Jalan multi-koridor, **tanjakan +2,8 m** (`Ramp_Up/Deck/Down`), polisi tidur, lubang jalan, lampu merah/kuning/hijau, 2 penyeberang `CitySampleCrowd`, 3 rintangan (`Cones`, `Barricade`, `Stalled Car`), dan 9 mobil bergerak bebas tabrakan.

## Layout HUD Utama di Dalam Game `.exe`
```text
+---------------+-------------------------+---------+-------------+
|  LiDAR PiP    |                         |   Map   |   ComVis    |
| (Point Cloud  |                         | (A -> B |  (Kamera +  |
|   Rainbow)    |                         |  route) |  BBox Car)  |
+---------------+                         +---------+-------------+
|                                                                 |
|                 Unreal Engine 5.8 Main View                     |
|           (CityCompact — Switch FPP / TPP tombol V)             |
|                                                                 |
+-----------------------------------------------------------------+
```

## Arsitektur Modul C++ (`ROS2CollisionSim`)
```text
Source/ROS2CollisionSim/
├── ROS2CollisionSim.Build.cs          (Sockets, Networking, Json, JsonUtilities, UMG)
├── Public/AVBridgeComponent.h         (UDP + LiDAR 360° + A->B Mission + Connection Gate)
└── Private/AVBridgeComponent.cpp
```

## Protokol UDP JSON Dua Arah (`@ 20 Hz`)
- **Game `.exe` → ROS 2 (`127.0.0.1:9001`):**
  `{ seq, t_ue, point_a, point_b, ego:{x,y,z,yaw,speed,grade_pct}, lidar_ranges[36], obstacles:[...] }`
- **ROS 2 / MATLAB → Game `.exe` (`127.0.0.1:9002`):**
  `{ heartbeat, ros2_ok, matlab_ok, state, steer_cmd, accel_cmd, brake_cmd, aeb_active, shield_active }`

## Langkah Setelah Visual Studio 2022 Selesai Install
1. Generate file C++ (`Source/ROS2CollisionSim/*`) & aktifkan plugin di `ROS2CollisionSim.uproject`.
2. Build & **Package Windows 64-bit** ke **`F:\Build_MGSC\ROS2CollisionSim.exe`** (agar `C:\` tetap lega).
3. Hubungkan **`ROS2CollisionSim.exe` ↔ `ca_bridge` (ROS 2) ↔ MATLAB (`CollisionAvoidanceSystem.slx`)**.
