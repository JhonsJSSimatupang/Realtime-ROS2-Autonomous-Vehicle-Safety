# Scene Unreal: Real-Time Collision Avoidance

Skrip `build_scene.py` membangun seluruh scene uji dari gambar referensi (`reference.png`) di Unreal Editor secara otomatis. Semua aktor bertag `CA` dan masuk ke folder Outliner `CollisionAvoidance/`, jadi skrip bisa dijalankan ulang tanpa menumpuk objek.

## Versi yang dipakai

- MATLAB R2025b memerlukan **Unreal Engine 5.3** dan **Visual Studio 2022 (17.4+, disarankan 17.6)**.
- Pasang lewat Epic Games Launcher: Unreal Engine, tab Library, pilih versi 5.3.x.

## Cara menjalankan

1. Buat project baru di UE 5.3: Games, Blank, C++ (supaya plugin MathWorks bisa dikompilasi), tanpa Starter Content.
2. Aktifkan plugin **Python Editor Script Plugin** (Edit, Plugins), lalu restart editor.
3. Buat level kosong: File, New Level, Empty Level, lalu simpan sebagai `CollisionAvoidance`.
4. Buka Window, Output Log. Ubah dropdown `Cmd` menjadi `Python`, lalu jalankan:

```
py "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/build_scene.py"
```

Ganti cuaca per skenario uji:

```
py "C:/.../build_scene.py" weather clear
py "C:/.../build_scene.py" weather rain
py "C:/.../build_scene.py" weather night_rain
py "C:/.../build_scene.py" weather fog
py "C:/.../build_scene.py" weather glare
py "C:/.../build_scene.py" weather night
```

Hapus semua objek scene: `py "C:/.../build_scene.py" clear`

## Aset buatan kode

`gen_assets.py` membuat model 3D lewat Geometry Script (UE 5.8): mobil otonom, sedan, angkot, bus, truk, motor, sepeda, orang, 4 jenis pohon, lampu jalan, lampu lalu lintas, halte, cone, barrier, gedung berjendela, dan ruko. Semua disimpan di `/Game/CollisionAvoidance/Meshes` dan dibuat ulang setiap `build_scene.py` dijalankan. Material prosedural ada di `/Game/CollisionAvoidance/Materials2`.

## Memakai aset sendiri

Isi `ASSETS` di bagian atas skrip dengan path StaticMesh di Content Browser, misalnya:

```
"ego": "/Game/Vehicles/SUV/SM_SUV.SM_SUV",
```

Mesh diskalakan otomatis ke ukuran nyata (mobil 4,4 m, bus 12 m, manusia 1,75 m, dan seterusnya), lalu diletakkan di atas tanah. Kategori yang dibiarkan kosong tetap memakai blockout.

## Sambung ke Simulink

1. Di MATLAB pasang Add-On **Simulink 3D Animation Interface for Unreal Engine Projects**.
2. Salin plugin `MathWorksSimulation` ke `C:\Program Files\Epic Games\UE_5.3\Plugins\Marketplace\Mathworks`.
3. Di project ini: Edit, Project Settings, General Settings, ubah Level Script Actor Class ke `Sim3dLevelScriptActor`.
4. Di model Simulink, blok **Simulation 3D Scene Configuration**: Scene source `Unreal Editor`, Project diisi file `.uproject` ini, lalu klik Open Unreal Editor. Mulai dari Simulink, lalu klik Play di Unreal.

Detail ukuran dan koordinat setiap skenario ada di `scene_spec.md`.
