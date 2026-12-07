# Daftar Komponen

Daftar komponen IoT Rescue Bot berdasarkan informasi perangkat dan firmware proyek.

## Pengendali, jaringan, dan sensor

| Komponen | Spesifikasi / fungsi | Jumlah |
|---|---|---:|
| Board ESP32 | Pengendali utama robot | 1 |
| Modul ESP32-CAM | Pengolah dan pengirim video | 1 |
| Kamera OV3660 | Modul kamera untuk ESP32-CAM | 1 |
| Extension board ESP32 | Memudahkan pemasangan dan sambungan pin | 1 |
| Sensor suhu MLX GY-906 | Sensor inframerah; firmware memakai library MLX90614 | 1 |
| Modul RTC DS3231 | Menyediakan waktu untuk pencatatan data | 1 |
| Modul microSD dan kartu microSD | Penyimpanan data pembacaan sensor | 1 set |

## Penggerak dan mekanik

| Komponen | Spesifikasi / fungsi | Jumlah |
|---|---|---:|
| Driver motor | Model perlu dicocokkan: catatan menyebut L921N, diagram blok berlabel L298N | 1 |
| Motor DC | Penggerak roda robot | 2 |
| Servo TowerPro MG996R | Servo 180° untuk mekanisme lengan dan capit | 2 |
| Robotic gripper arm / metal claw clamp | Mekanisme penjepit | 1 set |

## Catu daya

| Komponen | Spesifikasi / fungsi | Jumlah |
|---|---|---:|
| Baterai 18650 Mitsuyama | 3,7 V; kapasitas tertulis 6800 mAh | 8 |
| Holder baterai 18650 | Dudukan baterai | 2 |
| Step-down XL4005 | Pengatur tegangan keluaran | 1 |
| Power bank | Catu daya ESP32-CAM sesuai rancangan proyek | 1 |

## Hal yang perlu dipastikan

- Cocokkan model driver motor dengan tulisan pada modul sebelum mengikuti diagram wiring.
- Pastikan angka 6800 mAh dan jumlah baterai sesuai label serta susunan rangkaian yang digunakan.
- Pastikan kamera OV3660 sesuai dengan model board ESP32-CAM.
- Atur keluaran XL4005 sesuai kebutuhan modul sebelum menyambungkan daya.
