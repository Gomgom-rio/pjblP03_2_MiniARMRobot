# Mini Arm Robot: Program ESP32-S3

Program lengan robot 3-DOF dengan gripper, dikendalikan dari HP melalui Bluetooth Low Energy (BLE). Tersedia **mode manual** dan **mode otomatis** (sortir warna).

File program: `C1_Program_ESP32_MiniArm.ino` (Kelompok P03-2)

## Perangkat keras

| Komponen | Sambungan |
|---|---|
| ESP32-S3 DevKitC-1 | Pengendali utama |
| Driver servo PCA9685 (0x40) | I2C: SDA = GPIO1, SCL = GPIO2 |
| Sensor warna TCS34725 (0x29) | I2C: SDA = GPIO1, SCL = GPIO2 |
| Sensor IR obstacle | OUT = GPIO4 |
| Servo MG90S: Base | PCA9685 CH0 |
| Servo MG90S: Shoulder | PCA9685 CH1 |
| Servo MG90S: Elbow | PCA9685 CH2 |
| Servo MG90S: Gripper | PCA9685 CH3 |

Program ini tidak memakai LED maupun OLED.

## Persiapan dan upload

1. Pasang Arduino IDE, lalu pasang board **esp32** dari Boards Manager.
2. Dari Library Manager, pasang **Adafruit PWM Servo Driver Library** dan **Adafruit TCS34725** (beserta dependensinya).
3. Simpan file `.ino` di dalam folder bernama sama: `C1_Program_ESP32_MiniArm`.
4. Pilih board **ESP32S3 Dev Module** dan port yang sesuai, lalu klik **Upload**.
5. Buka Serial Monitor pada **115200 baud**. Pesan `BLE siap. Cari perangkat: ArmRobot` menandakan program sudah berjalan.

## Koneksi BLE

Nama perangkat: **ArmRobot** (Nordic UART Service)

| Bagian | UUID |
|---|---|
| Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` |
| RX (HP menulis) | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` |
| TX (ESP32 notifikasi) | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` |

## Perintah

Setiap perintah diakhiri baris baru (newline). Perintah juga bisa diketik di Serial Monitor.

| Perintah | Fungsi |
|---|---|
| `B<sudut>` | Gerakkan base (manual, 10–170°) |
| `S<sudut>` | Gerakkan shoulder (manual, 10–170°) |
| `E<sudut>` | Gerakkan elbow (manual, 10–170°) |
| `G<sudut>` | Gerakkan gripper (manual, 5–175°; buka 140°, tutup 20°) |
| `H` | Posisi home 90/90/90, gripper tertutup (manual) |
| `M1` | Mode otomatis |
| `M0` | Mode manual |
| `X` | Stop: tahan posisi dan kembali ke mode manual |
| `K0` / `K1` / `K2` | Kalibrasi warna merah / hijau / biru (manual) |
| `K9` | Hapus kalibrasi warna |

Contoh: `B45` memutar base ke 45°.

Pesan yang dikirim ke HP antara lain `Mode: AUTO`, `Mode: MANUAL`, `STOP`, `HOME`, `IR:ADA`, `IR:KOSONG`, `WARNA:Merah`, `WARNA?`, `KEMBALI HOME`, `SIKLUS n`, `SENSOR WARNA ERR`, dan status kalibrasi (`KAL ...`).

## Cara kerja mode otomatis

1. Robot menuju home dengan gripper terbuka.
2. Menunggu sensor IR mendeteksi objek selama 400 ms.
3. Membaca warna objek selama 600 ms.
4. Jika warnanya merah, hijau, atau biru, robot menjepit objek dan menaruhnya sesuai warna:

| Warna | Sudut base tujuan |
|---|---|
| Merah | 180° |
| Hijau | 150° |
| Biru | 120° |

5. Jika warnanya tidak dikenali, robot menghampiri objek tanpa menjepit, lalu kembali ke home.
6. Proses berulang sampai menerima `X` atau `M0`.

Posisi pengambilan objek ada pada sudut base 0°.

## Kalibrasi warna

1. Pastikan robot dalam mode manual.
2. Letakkan objek merah di depan sensor, lalu kirim `K0`.
3. Ulangi untuk objek hijau (`K1`) dan biru (`K2`).

Hasil kalibrasi tersimpan di memori ESP32 dan tetap ada setelah dimatikan. Sebelum ketiga warna dikalibrasi, program memakai perbandingan nilai RGB sederhana.

## Pengaturan yang bisa diubah

| Konstanta | Fungsi |
|---|---|
| `IR_AKTIF_LOW` | Isi 1 jika modul IR mengeluarkan LOW saat ada objek |
| `AMBIL_B`, `TARUH_B` | Sudut base untuk ambil dan taruh |
| `NAIK_S`, `NAIK_E`, `TURUN_S`, `TURUN_E` | Posisi lengan saat naik dan turun |
| `G_JEPIT` | Naikkan jika servo gripper berdengung saat menjepit |
| `TOLERANSI` | Ketelitian pengenalan warna (makin kecil makin ketat) |
| `STEP_MS` | Kecepatan gerak (makin kecil makin cepat) |

Sudut mode otomatis perlu disesuaikan dengan tata letak meja. Jika `LIM_MIN`, `LIM_MAX`, `G_BUKA`, atau `G_TUTUP` diubah, samakan juga di aplikasi HP.

## Keamanan

- Jika koneksi BLE terputus, robot berhenti dan kembali ke mode manual.
- Sinyal servo dimatikan saat menyala, dan servo baru bergerak setelah ada perintah gerak.
- Jauhkan jari dari lengan dan roda gigi saat robot diberi daya.
