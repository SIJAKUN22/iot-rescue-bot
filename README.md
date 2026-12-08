# 🤖 IoT Rescue Bot

> Robot rescue berbasis ESP32 untuk kendali jarak jauh, pemantauan suhu, pencatatan data, dan video langsung.

**[Buka Dashboard Kendali →](https://robot-team02-dashboard.web.app)**

![Diagram blok IoT Rescue Bot](diagram-flowchart%20sistem/block-diagram.png)

## Ringkasan

ESP32 mengendalikan dua motor DC dan dua servo untuk menggerakkan robot serta gripper/lift. Sensor MLX90614 membaca suhu. RTC DS3231 memberi waktu pada catatan microSD. Dashboard dan ESP32 bertukar perintah/status melalui Firebase Realtime Database, sedangkan ESP32-CAM mengirim video melalui Wi-Fi lokal.

## Fitur

- Kendali maju, mundur, kiri, kanan, dan kombinasi arah.
- Pengaturan posisi lengan dan bukaan capit melalui slider.
- Pemantauan suhu objek dan lingkungan.
- Peringatan suhu objek ke Firebase misi Garuda.
- Pencatatan pembacaan sensor dan waktu ke microSD.
- Streaming kamera dari ESP32-CAM melalui jaringan lokal.

## Alur komunikasi

| Alur | Cara kerja |
|---|---|
| Kendali gerak | Dashboard mengirim perintah ke Firebase `/command`, lalu ESP32 menjalankan gerakan motor dan servo. |
| Status dan sensor | ESP32 mengirim status serta pembacaan suhu ke Firebase `/status`; dashboard menampilkan data tersebut. |
| Peringatan suhu | Jika suhu objek mencapai 45 °C, ESP32 mengirim suhu dan peringatan ke Firebase misi Garuda (`missions/team02`). |
| Pencatatan | RTC DS3231 memberi waktu pada data yang disimpan ke microSD secara berkala. |
| Video kamera | ESP32-CAM mengirim video lewat Wi-Fi lokal langsung ke halaman kamera; jalur ini terpisah dari Firebase. |

## Diagram dan hardware

| Berkas | Keterangan |
|---|---|
| [Diagram blok](diagram-flowchart%20sistem/block-diagram.png) | Komponen utama robot |
| [Arsitektur IoT](diagram-flowchart%20sistem/iot-architecture.png) | Hubungan dashboard, Firebase, dan perangkat |
| [Flowchart](diagram-flowchart%20sistem/flowchart.png) | Urutan operasi robot |
| [Wiring](diagram-flowchart%20sistem/wiring-diagram.png) | Pemetaan sambungan berdasarkan firmware |
| [Daftar komponen](hardware/daftar-komponen.md) | Perangkat dan jumlah komponen |
| [Pemetaan pin](hardware/wiring.md) | Fungsi GPIO controller |

## Persiapan

- Arduino IDE dengan dukungan board ESP32.
- Library Arduino: `WiFiManager` oleh tzapu, `RTClib` oleh Adafruit, dan `Adafruit MLX90614` oleh Adafruit.
- Board ESP32 controller, ESP32-CAM, sensor, aktuator, dan modul pendukung sesuai daftar komponen.
- Hotspot Wi-Fi atau router dengan akses internet untuk ESP32 controller dan dashboard.

## Menjalankan sistem

### 1. Sambungkan ESP32 controller

1. Nyalakan hotspot/router Wi-Fi yang memiliki akses internet.
2. Buka `firmware/esp32_controller/esp32_controller.ino` di Arduino IDE. Pasang library yang diperlukan, pilih board dan port yang sesuai, lalu unggah program.
3. Jika Wi-Fi belum tersimpan, sambungkan ponsel ke portal `Robot-Senyum-Setup` (kata sandi awal `12345678`) dan pilih jaringan hotspot/router tadi.
4. Buka [dashboard kendali](https://robot-team02-dashboard.web.app). Tunggu sampai status ESP32 menunjukkan **Online**. Perintah baru dapat digunakan setelah ESP32 tersambung ke Wi-Fi dan Firebase.

### 2. Kendalikan gerak dan servo

- Tekan dan tahan tombol **Maju**, **Mundur**, **Kiri**, atau **Kanan** untuk menggerakkan robot. Lepaskan tombol untuk berhenti.
- Untuk bergerak diagonal, tekan dua tombol bersamaan, misalnya **Maju + Kanan** atau **Maju + Kiri**.
- Dashboard mengirim perintah ke Firebase terlebih dahulu; ESP32 mengambil perintah itu lalu menggerakkan motor dan servo. Status robot dikirim kembali ke dashboard melalui Firebase.
- Geser slider **Lengan/Lift** untuk menaikkan atau menurunkan lengan. Geser slider **Bukaan Capit** untuk membuka atau menutup capit.

### 3. Baca suhu dan simpan data

MLX90614 membaca suhu lingkungan dan objek, lalu nilainya tampil pada dashboard. Jika suhu objek mencapai **45 °C**, ESP32 mengirim nilai suhu dan peringatan ke Firebase misi Garuda (`missions/team02`). RTC DS3231 memberi timestamp, dan firmware menyimpan pembacaan ke microSD secara berkala.

### 4. Sambungkan kamera

1. Buka `firmware/esp32_cam/esp32_cam.ino`, pilih board ESP32-CAM dan port yang sesuai, lalu unggah.
2. Untuk konfigurasi Wi-Fi awal, sambungkan ke portal `DIMASCAM` (kata sandi awal `cam12345`).
3. Catat IP kamera dari Serial Monitor. Buka halaman kamera, masukkan IP tersebut, lalu izinkan akses jaringan lokal jika browser meminta.
4. Ponsel dan kamera harus terhubung ke jaringan Wi-Fi yang sama. PIN awal dashboard kamera adalah `1234`.

## Catatan penggunaan

Pastikan wiring dan tegangan catu daya sesuai diagram sebelum menyalakan robot. Ganti kata sandi portal Wi-Fi dan PIN kamera bawaan sebelum perangkat digunakan di luar demo.


