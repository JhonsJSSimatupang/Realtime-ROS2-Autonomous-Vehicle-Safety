# Scene Spec

Satuan meter. Sumbu Unreal: X ke depan, Y ke kanan, Z ke atas. Lalu lintas **lajur kiri** seperti di Indonesia. Gambar acuan: `reference.png`.

## Area

| Area | Pusat | Isi |
|---|---|---|
| Intersection | (0, 0) | Simpang 4, 2 lajur per arah @3,5 m, trotoar 3 m (tinggi 15 cm), zebra cross 4 m, stop line, 4 lampu lalu lintas, 24 lampu jalan, halte, pohon, 8 gedung |
| Highway | (0, 300) | 3 lajur, panjang 320 m, on-ramp, guardrail, terowongan 50 m di x 110 s/d 160 |
| Jalan Indonesia | (0, -300) | 1 lajur per arah, garis tengah kuning putus-putus, ruko kedua sisi, motor parkir, warung, JPO di x 60, angkot |

## Ukuran aktor

| Aktor | P × L × T |
|---|---|
| Ego (crossover otonom) | 4,4 × 1,85 × 1,6 + LiDAR atap, kamera spion, radar depan |
| Mobil | 4,5 × 1,8 × 1,5 |
| Bus | 12,0 × 2,55 × 3,2 |
| Truk box | 7,0 × 2,3 × 3,3 |
| Angkot | 4,3 × 1,7 × 1,9 |
| Motor + pengendara | 2,0 × 0,7 × 1,75 |
| Sepeda + pengendara | 1,75 × 0,6 × 1,8 |
| Pejalan kaki dewasa / anak | tinggi 1,75 / 1,2 |

## Skenario

| Kode | Uji README | Aktor dan posisi awal | Cuaca |
|---|---|---|---|
| C1 | Normal operation, collision avoidance | Ego (-70, -1,75) arah +X; pejalan kaki menyeberang di zebra (-9,5, -8); anak di (9,5, 8) | `clear` |
| C2 | Collision avoidance (occlusion) | Bus berhenti di halte (-29, -5,25); pejalan kaki muncul dari depan bus (-22,3, -4,6) arah +Y | `clear`, `night_rain` |
| C3 | Sensor disturbance + lalu lintas campur | Ego (-45, -301,75); 4 motor di depan; 1 motor memotong dari (-36, -301) yaw -25°; angkot (10, -301,75) | `clear`, `rain` |
| C4 | Real-time response | Ego highway (-110, 296,5); mobil mogok + hazard (40, 300); 4 cone di x 28 | `clear`, `fog` |
| C5 | Communication latency | Truk cut-in (-60, 302) yaw -8° di depan ego | `clear`, `glare` |
| D3 | Sensor disturbance (fog) | Sepeda (30, -5,25) melaju ke arah ego | `fog` |

## Preset cuaca

| Preset | Matahari (pitch, yaw) | Intensitas | Fog density | Aspal | Lampu jalan |
|---|---|---|---|---|---|
| clear | -45°, 30° | 10 lux | 0,002 | kering | mati |
| rain | -50°, 30° | 3 | 0,03 | basah | mati |
| night | -30°, 200° | 0,02 | 0,004 | kering | nyala |
| night_rain | -30°, 200° | 0,02 | 0,03 | basah | nyala |
| fog | -35°, 30° | 4 | 0,3 + volumetric | basah | mati |
| glare | -4°, 180° (menghadap ego) | 12 | 0,004 | kering | mati |

Partikel hujan belum termasuk. Tambahkan Niagara rain dari Fab, lalu nyalakan hanya pada preset `rain` dan `night_rain`.

## Kamera

`Cam_TopDown`, `Cam_Chase_Intersection`, `Cam_Overview_Intersection`, `Cam_Chase_Highway`, `Cam_Chase_Indonesia`. Klik kanan kamera di Outliner, lalu pilih Pilot untuk melihat dari sudutnya.
