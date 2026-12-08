# Pemetaan Pin dan Wiring

Pemetaan GPIO di bawah mengikuti firmware controller. Diagram visual tersedia di [`docs/wiring-diagram.png`](../diagram-flowchart%20sistem/wiring-diagram.png). Cocokkan nama pin dengan label modul yang digunakan.

## Sensor dan pencatatan data

| Modul | Sinyal modul | GPIO ESP32 |
|---|---|---:|
| MLX90614 | SDA | 21 |
| MLX90614 | SCL | 22 |
| DS3231 RTC | SDA | 21 |
| DS3231 RTC | SCL | 22 |
| microSD | CS | 5 |
| microSD | SCK | 18 |
| microSD | MISO | 19 |
| microSD | MOSI | 23 |

MLX90614 dan DS3231 berbagi jalur I2C yang sama.

## Motor dan servo

| Fungsi | Label pada driver / perangkat | GPIO ESP32 |
|---|---|---:|
| PWM motor A | ENA | 32 |
| Arah motor A | IN1, IN2 | 33, 25 |
| PWM motor B | ENB | 14 |
| Arah motor B | IN3, IN4 | 26, 27 |
| Sinyal servo lengan | Servo | 13 |
| Sinyal servo capit | Servo | 16 |

Firmware memakai pin driver berlabel ENA, IN1–IN4, dan ENB. Pastikan tipe driver fisik cocok dengan pemetaan ini; model driver pada daftar proyek masih perlu diverifikasi.

## Sebelum memberi daya

- Periksa kembali polaritas dan sambungan kabel.
- Atur tegangan keluaran XL4005 sesuai modul yang akan diberi daya.
- Satukan jalur GND sesuai rangkaian.
- Uji motor pertama kali dengan roda terangkat dan area sekitar aman.

