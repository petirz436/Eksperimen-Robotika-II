<div align="center">

<img src="assets/hero_banner.svg" alt="Eksbot2 AutoStack Challenge Banner" width="100%"/>

<br/><br/>

<p>
  <img src="https://img.shields.io/badge/ROS-Noetic-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS Noetic"/>
  <img src="https://img.shields.io/badge/Python_3-OpenCV-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python OpenCV"/>
  <img src="https://img.shields.io/badge/MCU-ESP32_%7C_Nano-E7352C?style=for-the-badge&logo=espressif&logoColor=white" alt="ESP32 & Nano"/>
  <img src="https://img.shields.io/badge/Autopilot-PID_%2B_Odometry-10B981?style=for-the-badge" alt="PID & Odometry"/>
</p>

<p>
  <a href="#-live-demo--web-hmi-showcase">Live Demo</a> •
  <a href="LAPORAN.md">📊 Laporan &amp; Plot Telemetri</a> •
  <a href="#1-gambaran--arsitektur-sistem">Arsitektur</a> •
  <a href="#2-spesifikasi-hardware-jaringan--pinout">Pinout &amp; Jaringan</a> •
  <a href="#5-cara-menjalankan-sistem">Cara Menjalankan</a> •
  <a href="#6-compile--flash-firmware-flash_otapy">OTA Flash</a> •
  <a href="#7-panduan-tuning-vision-pid--motor">Tuning PID</a> •
  <a href="#8-histori-progres--log-troubleshooting">Log Troubleshooting</a>
</p>

</div>

> Sistem robot **AutoStack Challenge** dengan deteksi & *tracking* kubus/base berwarna berbasis **OpenCV (Hybrid HSV + CSRT)**, antarmuka pilot **Web HMI** (**PID/HSV Tuner, 2D Minimap Odometri, Video Overlay MP4 & CSV 43 Kolom**), serta kendali nirkabel terdistribusi menggunakan **ESP32-CAM**, **ESP32-Control (Encoder JGA25-370)**, dan **Arduino Nano (Servo + NEMA 17 DRV8825)**.

---

## 🎬 Live Demo & Web HMI Showcase

<table>
  <tr>
    <th width="50%">🤖 Autonomous Full Mission (CV Overlay Real Robot)</th>
    <th width="50%">🏁 Adaptive Return Base → AT_BASE (68° → 20°)</th>
  </tr>
  <tr>
    <td align="center">
      <img src="assets/demo_run1_full_mission.gif" alt="Eksbot2 Full Mission Demo" width="100%"/>
      <br/><sub><i>Lock kubus → auto-tilt 20° → jepit (85°) &amp; angkat NEMA 17 → pulang ke Home · <a href="LAPORAN.md">Lihat Laporan &amp; Plot ↗</a></i></sub>
    </td>
    <td align="center">
      <img src="assets/demo_run2_return_base.gif" alt="Eksbot2 Adaptive Return Base Demo" width="100%"/>
      <br/><sub><i>Deteksi BASE BLUE (cyan) → full-lock PID → step-down 20° → berhenti aman di AT_BASE</i></sub>
    </td>
  </tr>
</table>

---

## 📋 Daftar Isi

1. [Gambaran & Arsitektur Sistem](#1-gambaran--arsitektur-sistem)
2. [Spesifikasi Hardware, Jaringan & Pinout](#2-spesifikasi-hardware-jaringan--pinout)
3. [Struktur Direktori Workspace](#3-struktur-direktori-workspace)
4. [Persiapan Lingkungan (ROS Network Fix)](#4-persiapan-lingkungan-ros-network-fix)
5. [Cara Menjalankan Sistem](#5-cara-menjalankan-sistem)
   - [A. Mode Simulasi Gazebo (ROS)](#a-mode-simulasi-gazebo-ros)
   - [B. Mode Robot Fisik (Wi-Fi UDP — Tanpa ROS)](#b-mode-robot-fisik-wi-fi-udp--tanpa-ros)
   - [C. Kontrol Keyboard & Fitur Web HMI](#c-kontrol-keyboard--fitur-web-hmi)
6. [Compile & Flash Firmware (`flash_ota.py`)](#6-compile--flash-firmware-flash_otapy)
7. [Panduan Tuning (Vision, PID & Motor)](#7-panduan-tuning-vision-pid--motor)
8. [Histori Progres & Log Troubleshooting](#8-histori-progres--log-troubleshooting)

---

## 1. Gambaran & Arsitektur Sistem

Robot bertugas mendeteksi, mengunci (*lock*), mengejar secara mulus (**PID + Auto-Tilt Kamera**), menjepit, dan mengangkat kubus berwarna (**Merah, Hijau, Biru, Kuning**) ke area *Stacking Pad*.

```mermaid
flowchart LR
    subgraph LAPTOP["💻 Laptop (Ground Station)"]
        CAM_SRC["Sumber Frame<br/>ESP32-CAM / Gazebo / Webcam"] --> VISION["vision.py<br/>HSV Filter + CSRT Tracker"]
        VISION --> CTRL["robot_api.py<br/>PID Tracking + Auto-Tilt + State Machine"]
        MAIN["main.py<br/>Orkestrator Loop"] --- VISION
        MAIN --- CTRL
        CTRL <--> HMI["hmi/server.py & index.html<br/>Web HUD · PID/HSV Tuner · OTA · Blackbox"]
    end

    subgraph ROBOT["🤖 Robot Fisik"]
        ESPCAM["ESP32-CAM<br/>SoftAP: dimas-cam<br/>192.168.4.1"]
        ESPCTRL["ESP32-Control<br/>UDP :8888 · OTA :80<br/>192.168.4.10"]
        NANO["Arduino Nano<br/>UART 115200 baud<br/>ACT:cam,lift,grip"]
        MOTOR["Motor DC Kiri/Kanan<br/>L298N / BTS7960"]
        ACT["Servo Kamera · Gripper · Stepper Lift"]

        ESPCAM -. "MJPEG /stream" .-> CAM_SRC
        CTRL -- "Wi-Fi UDP JSON :8888" --> ESPCTRL
        ESPCTRL -- "Telemetri Baterai" --> CTRL
        ESPCTRL --> MOTOR
        ESPCTRL -- "Serial2 TX2/RX2" --> NANO
        NANO --> ACT
    end
```

### Peran Tiap Modul
| Komponen | File Utama | Tugas Utama |
| :--- | :--- | :--- |
| **Orkestrator** | [`main.py`](catkin_ws/src/eksbot_simulation/scripts/main.py) | Entry point CLI (`--source esp \| sim \| webcam`, `--gui`), menjalankan loop kamera $\rightarrow$ controller $\rightarrow$ HMI. |
| **Vision Engine** | [`vision.py`](catkin_ws/src/eksbot_simulation/scripts/vision.py) | Segmentasi HSV 4 warna (`RED`, `GREEN`, `BLUE`, `YELLOW`), pengunci target **CSRT**, EMA smoothing, dan prediksi kecepatan target. |
| **Driver & Autopilot** | [`robot_api.py`](catkin_ws/src/eksbot_simulation/scripts/robot_api.py) | Pengirim perintah ROS/UDP, **PID Steering**, **Auto-Tilt kamera (90° $\rightarrow$ 30°)**, dan state machine `FOLLOWING` $\rightarrow$ `INTAKE` $\rightarrow$ `PICKUP`. |
| **Web HMI** | [`server.py`](catkin_ws/src/eksbot_simulation/scripts/hmi/server.py) & [`index.html`](catkin_ws/src/eksbot_simulation/scripts/hmi/index.html) | Konsol pilot di browser (`http://localhost:8000`): live HUD, *PID/HSV/Crosshair Tuner*, audio feedback, perekam MP4+CSV, dan flash OTA 1-klik. |
| **ESP32-CAM** | [`firmware_esp32_cam.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_esp32_cam/firmware_esp32_cam.ino) | Memancarkan Wi-Fi SoftAP utama `dimas-cam`, melayani MJPEG stream (`/stream`) dan OTA (`/update`). |
| **ESP32-Control** | [`firmware_esp32_control.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_esp32_control/firmware_esp32_control.ino) | Kontrol motor DC, ADC baterai, failsafe 500 ms, OTA (`/update`), dan meneruskan `ACT:cam,lift,grip` ke Nano via `Serial2`. |
| **Arduino Nano** | [`firmware_nano_actuator.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_nano_actuator/firmware_nano_actuator.ino) | Sub-kontroler servo kamera (smooth ramp), servo gripper kiri/kanan, dan stepper lifter. |

---

## 2. Spesifikasi Hardware, Jaringan & Pinout

### Konfigurasi Jaringan Wi-Fi Robot
| Perangkat | Mode Wi-Fi | SSID / Password | IP Address | Layanan & Port |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32-CAM** | SoftAP Utama | `dimas-cam` / `12345678` | `192.168.4.1` | Stream `/stream` (:80), OTA `/update` (:80) |
| **ESP32-Control** | Station (+ AP cadangan) | Konek `dimas-cam` *(AP: `dimas-control`)* | `192.168.4.10` *(cadangan `192.168.5.1`)* | Kontrol UDP (:8888), OTA `/update` (:80) |
| **Laptop (HMI)** | Client Wi-Fi | Konek ke `dimas-cam` | DHCP (`192.168.4.x`) | Web HMI `http://localhost:8000` |

### Pinout Mikrokontroler
| Board | Fungsi | Pin | Keterangan |
| :--- | :--- | :--- | :--- |
| **ESP32-Control** | Motor Kiri (L298N/BTS7960) | `ENA: 4`, `IN1: 16`, `IN2: 17` | PWM + arah roda kiri (kompensasi `MIN_PWM = 60`) |
| **ESP32-Control** | Motor Kanan (L298N/BTS7960) | `ENB: 21`, `IN3: 19`, `IN4: 18` | PWM + arah roda kanan (`WHEEL_BASE = 0.26 m`) |
| **ESP32-Control** | UART2 $\leftrightarrow$ Arduino Nano | `TX2: 22` $\rightarrow$ `D0`, `RX2: 23` $\leftarrow$ `D1` | Serial `115200` baud (`ACT:<cam>,<lift>,<grip>,<sum>\n`, refresh `80 ms`) |
| **ESP32-Control** | Encoder JGA25-370 (Kiri / Kanan) | Kiri: `IO27` (A), `IO14` (B) · Kanan: `IO25` (A), `IO26` (B) | Bebas strapping `IO12`, debounce `500 µs`, `234 tick/rev`, RPM + Trim PWM, UDP `4 Hz` |
| **ESP32-Control** | Sensor Baterai | `GPIO 34` (ADC) | Divider `4.0x` untuk LiPo 3S (`9.9V – 12.6V`) |
| **Arduino Nano** | Servo Kamera (SG90) | `D2` | Sudut `0°–180°`, default `90°`, auto-tilt adaptif hingga `20°` (`CAM_RAMP_MS = 10`) |
| **Arduino Nano** | Servo Gripper Kiri & Kanan | `D3` (Kiri), `D4` (Kanan) | Toleransi aman `5°–175°`: **`85°/95°`** = JEPIT (kendur `1°` ke `84°/96°`, tahan aktif), **`5°/175°`** = BUKA |
| **Arduino Nano** | Lifter Stepper (NEMA 17 + DRV8825) | `D10` (EN), `D8` (DIR), `D9` (STEP) | Mode Hybrid: `180` Jog Naik, `179` Jog Turun, `91` Stop/Hold, `0/90` Posisi AUTO |

> [!IMPORTANT]
> Pastikan **Common GND** antara ESP32-Control, Arduino Nano, dan catu daya driver motor/servo terhubung bersama, serta hindari pemakaian `GPIO 16/17` pada board **ESP32-CAM WROVER** karena bentrok dengan PSRAM.

---

## 3. Struktur Direktori Workspace

```text
eksbot2/
├── README.md                                  # Dokumentasi utama proyek
├── LAPORAN.md                                 # Laporan pengujian lapangan, plot telemetri 4-panel & demo GIF
├── PROGRESS_REPORT.md                         # Laporan progres & histori log AI
├── setup_env.sh                               # Script setup ROS_IP & ROS_MASTER_URI
├── flash_ota.py                               # Tool 1-klik compile & flash OTA/USB (ESP32 & Nano)
├── assets/                                    # Media visual README & LAPORAN (banner SVG, demo GIF, plot PNG)
├── program_dimas/                             # Referensi awal pinout & komunikasi ESP32
├── spesifikasi/                               # Gambar acuan arena, kubus, dan robot
├── tes_cam_lcd/                               # Uji kamera + LCD (referensi firmware kamera)
├── tes_manual_control/                        # Uji gerak manual direct Wi-Fi tanpa kamera
└── catkin_ws/
    └── src/
        └── eksbot_simulation/
            ├── CMakeLists.txt
            ├── package.xml
            ├── launch/
            │   ├── arena_simulation.launch    # Gazebo + Arena + Robot + Kubus
            │   ├── vision_control.launch      # Node ROS Vision Target (legacy)
            │   └── modular_control.launch     # Launch sistem modular utama (main.py)
            ├── firmware/
            │   ├── firmware_esp32_cam/        # Firmware ESP32-CAM (SoftAP + MJPEG + OTA)
            │   ├── firmware_esp32_control/    # Firmware ESP32-Control (Motor + UDP + OTA)
            │   └── firmware_nano_actuator/    # Firmware Arduino Nano (Servo + Stepper)
            ├── worlds/
            │   └── autostack_arena.world      # Dunia simulasi Gazebo
            ├── models/
            │   ├── arena_ground/              # Tekstur & model arena
            │   ├── cube_red/                  # SDF Kubus Merah
            │   ├── cube_green/                # SDF Kubus Hijau
            │   └── cube_blue/                 # SDF Kubus Biru
            ├── urdf/
            │   └── dummy_robot.urdf.xacro     # Model URDF robot & kamera
            └── scripts/
                ├── main.py                    # 1. Orkestrator CLI & loop utama
                ├── vision.py                  # 2. Vision Engine (HSV + CSRT + Velocity)
                ├── robot_api.py               # 3. Hardware Driver (UDP/ROS) & Autopilot PID
                ├── generate_arena_texture.py  # Generator tekstur spanduk arena
                ├── legacy_backup/             # Backup script vision lama (visionTarget.py, dll.)
                └── hmi/
                    ├── server.py              # HTTP Server, MJPEG Streamer, REST API
                    └── index.html             # Web Console HUD + PID/HSV/Crosshair Tuner
```

---

## 4. Persiapan Lingkungan (ROS Network Fix)

Jika saat menjalankan `roslaunch` muncul error berikut:

```text
RLException: Unable to contact my own server at [http://192.168.0.112:38651/]
```

Artinya variabel `ROS_IP` atau `ROS_MASTER_URI` masih menunjuk ke IP lama. Jalankan script [`setup_env.sh`](setup_env.sh) terlebih dahulu di setiap terminal ROS:

```bash
cd /home/fathir/eksbot2
source setup_env.sh
```

---

## 5. Cara Menjalankan Sistem

### A. Mode Simulasi Gazebo (ROS)

1. **Terminal 1 — Jalankan Arena & Robot Gazebo:**
   ```bash
   cd /home/fathir/eksbot2
   source setup_env.sh
   roslaunch eksbot_simulation arena_simulation.launch
   ```

2. **Terminal 2 — Jalankan Aplikasi Kontrol Modular:**
   ```bash
   cd /home/fathir/eksbot2
   source setup_env.sh
   roslaunch eksbot_simulation modular_control.launch
   # Atau langsung via Python:
   # python3 catkin_ws/src/eksbot_simulation/scripts/main.py --source sim
   ```

### B. Mode Robot Fisik (Wi-Fi UDP — Tanpa ROS)

1. Hubungkan Wi-Fi laptop ke Access Point robot **`dimas-cam`** (Password: `12345678`).
2. Jalankan program utama:
   ```bash
   cd /home/fathir/eksbot2
   python3 catkin_ws/src/eksbot_simulation/scripts/main.py
   ```
   *(Gunakan `--source webcam` untuk uji coba menggunakan webcam laptop, atau tambahkan `--gui` bila ingin membuka jendela OpenCV klasik).*
3. Browser akan otomatis membuka Web HMI di **`http://localhost:8000`**.

> [!TIP]
> **Alur Mode AUTO:** Klik langsung salah satu kubus pada live video untuk mengunci target (**CSRT Lock**). Robot otomatis beralih ke mode `AUTO`, mengejar dengan **PID Steering**, menundukkan kamera mulus hingga **`30°`** saat objek mendekat/tenggelam, lalu menjalankan urutan `PICKUP`.

### C. Kontrol Keyboard & Fitur Web HMI

| Tombol | Mode | Fungsi |
| :--- | :--- | :--- |
| **`W` / `S` / `A` / `D`** atau **Panah** | Tahan | Maju / Mundur / Belok Kiri / Belok Kanan *(otomatis ambil alih ke `MANUAL`)* |
| **`Q` / `E`** | Tahan | Kamera naik / turun secara halus |
| **`U` / `I`** | Tahan | Lifter NEMA 17 jog naik (`180`) / turun (`179`), lepas = stop/hold (`91`); mode `AUTO PICKUP` pakai posisi (`0`/`90`) |
| **`J` / `K`** | Tekan | Gripper jepit (`CLOSE`) / buka (`OPEN`) |
| **`Space`** | Tekan | **E-STOP**: hentikan seluruh motor & lift, lepas lock, kembali `MANUAL` |
| **`M`** / **`R`** | Tekan | Ganti mode `MANUAL` $\leftrightarrow$ `AUTO` / Batalkan target lock |
| **`1` / `2` / `3` / `4`** | Tekan | Pilih warna target: Merah / Hijau / Biru / Kuning |
| **`+` / `-`** atau **`]` / `[`** | Tekan | Naik / turunkan skala kecepatan (`20% – 150%`) |
| **`O`** / **`P`** | Tekan | Rekam video HUD `.mp4` + log `.csv` / Toggle audio feedback |
| **`C`** / **`Shift` + Panah** | Tekan | Tampil-sembunyi crosshair / Geser offset titik bidik (`aim`) |
| **`H`** / **`T`** / **`F`** | Tekan | Buka legenda tombol / Ganti tema Terang-Gelap / Layar penuh |

---

## 6. Compile & Flash Firmware (`flash_ota.py`)

Anda dapat mengompilasi `.ino` dan mengunggah firmware langsung lewat tombol **⚡ 1-Klik Compile .ino & Flash OTA** di Web HMI, atau lewat terminal dengan [`flash_ota.py`](flash_ota.py):

| Target Board | Perintah Terminal | Jalur Upload | Alamat / Port |
| :--- | :--- | :--- | :--- |
| **ESP32-Control** | `python3 flash_ota.py control` | Wi-Fi OTA | `http://192.168.4.10/update` |
| **ESP32-CAM** | `python3 flash_ota.py cam` | Wi-Fi OTA | `http://192.168.4.1/update` |
| **Arduino Nano** | `python3 flash_ota.py nano` | Kabel USB | Deteksi port otomatis *(fallback Old Bootloader)* |
| **ESP32 via USB** | `python3 flash_ota.py control --usb` *(atau `cam --usb`)* | Kabel USB | Gunakan `--port /dev/ttyUSB0` bila perlu |

---

## 7. Panduan Tuning (Vision, PID & Motor)

### A. Threshold Warna HSV (Live di Web HMI atau `vision.py`)
Gunakan panel **HSV Tuner** di Web HMI untuk kalibrasi *real-time* sesuai pencahayaan arena, atau ubah preset default di [`vision.py`](catkin_ws/src/eksbot_simulation/scripts/vision.py#L239-L268):

* **Merah (`RED`):** `H: 0–10` & `165–180`, `S: 50–255`, `V: 50–255`
* **Hijau (`GREEN`):** `H: 35–85`, `S: 45–255`, `V: 45–255`
* **Biru (`BLUE`):** `H: 95–130`, `S: 50–255`, `V: 50–255`
* **Kuning (`YELLOW`):** `H: 20–35`, `S: 70–255`, `V: 70–255`

> [!TIP]
> Jika bayangan atau lantai ikut terdeteksi sebagai kontur, naikkan nilai minimal **`S Min`** dan **`V Min`** ke kisaran `100–140`.

### B. EMA Smoothing & Deadzone (`vision.py`)
Pada [`VisionEngine.__init__`](catkin_ws/src/eksbot_simulation/scripts/vision.py#L233-L236):
* `alpha = 0.35`: memperhalus koordinat target (nilai kecil = lebih halus tapi agak *lag*; nilai besar = responsif tapi lebih sensitif noise).
* `deadzone = 15`: toleransi error horizontal (piksel) di sekitar crosshair agar robot tidak bergetar saat sudah lurus.
* `min_area = 150`: luas minimal kontur (piksel) agar noise kecil diabaikan.

### C. PID Tracking & Auto-Tilt (Live di Web HMI atau `robot_api.py`)
Ubah langsung lewat panel **PID Tuner (Tracking AUTO)** di Web HMI tanpa restart, atau atur nilai awal `PID_DEFAULT` di [`robot_api.py`](catkin_ws/src/eksbot_simulation/scripts/robot_api.py#L63-L69):

| Parameter | Default | Fungsi & Cara Tuning |
| :--- | :---: | :--- |
| **`Kp Belok`** | `2.20` | Kekuatan belok proporsional terhadap error X. Mulai dengan `Ki=0, Kd=0`; naikkan jika belok lambat, turunkan jika belok terlalu agresif. |
| **`Kd Belok`** | `0.25` | Peredam osilasi (*zig-zag*). Naikkan bertahap (`0.10 -> 0.25 -> 0.40`) hingga robot mengunci lurus tanpa *overshoot*. |
| **`Ki Belok`** | `0.10` | Koreksi selisih posisi sisa (*steady-state error*). Pakai nilai kecil saja bila robot masih meleset tipis karena gesekan roda tidak simetris. |
| **`Tilt Kp`** | `28` | Kecepatan kamera menunduk otomatis (hingga `30°`) mengikuti objek yang turun ke bawah layar. Naikkan (`35–50`) jika target keburu hilang sebelum kamera menunduk. |

### D. Kompensasi Deadzone Motor DC (`firmware_esp32_control.ino`)
Di [`applyMotorControl`](catkin_ws/src/eksbot_simulation/firmware/firmware_esp32_control/firmware_esp32_control.ino#L268-L271):
* `MIN_PWM = 60`: PWM minimum agar motor DC langsung mampu melawan gesekan statis saat mulai bergerak.
* Jika motor hanya mendengung saat perintah kecil $\rightarrow$ naikkan ke `70–80`. Jika gerak awal menyentak terlalu keras $\rightarrow$ turunkan ke `45–55`.

---

## 8. Histori Progres & Log Troubleshooting

* Laporan pengujian lapangan & plot telemetri lengkap tersedia di [`LAPORAN.md`](LAPORAN.md).
* Log perkembangan arsitektur dicatat di [`PROGRESS_REPORT.md`](PROGRESS_REPORT.md).

### Ringkasan Log Troubleshooting Lapangan

| ID | Komponen | Ringkasan Permasalahan | Status |
| :--- | :--- | :--- | :---: |
| **`LOG-01`** | `main.py` · `robot_api.py` | Servo kamera bergetar seperti ketahan padahal angka di HMI berubah | ✅ Solved |
| **`LOG-02`** | `ESP32-Control` · `Nano` · `robot_api.py` | Servo kamera kadang nyangkut lalu tiba-tiba gerak telat (*delay*) | ✅ Solved |
| **`LOG-03`** | `robot_api.py` (Auto-Grip) | Gripper tidak mau menutup saat mode `AUTO` padahal kubus sudah di capit | ✅ Solved |
| **`LOG-04`** | `ESP32-Control` (Encoder JGA25-370) | Angka Encoder `(L/R)` selalu makin besar minus baik maju maupun mundur | ✅ Solved |
| **`LOG-05`** | `ESP32-CAM` · `ROS` · `Gazebo` | Stream kamera lag/freeze, `RLException`, atau error `cv_bridge` | ✅ Solved |
| **`LOG-06`** | `Hardware PCB` (Skematik) | Suplai `5V` Nano di pin `VIN` & pin `EN+` encoder di `5V` (`IO12` strapping) | ⚠️ Hardware Note |

---

### Detail Log Troubleshooting (`Permasalahan · Penyebab · Akibat · Penyelesaian`)

<details open>
<summary><b><code>LOG-01</code> — Servo Kamera Bergetar Seperti Ketahan Padahal Angka HMI Berubah</b> <code>[✅ Solved]</code></summary>

* **Permasalahan:** Saat tombol kamera (`Q`/`E`) ditekan atau mode `AUTO` berjalan, angka derajat kamera di HUD HMI berubah normal, namun fisik servo SG90 kamera hanya bergetar di tempat seperti tertahan.
* **Penyebab:**
  1. Beberapa proses `main.py` lama masih aktif di background (karena server HMI otomatis menaikkan port `8000 → 8001 → 8002...`). Proses lama yang tidak kebagian `/stream` terus memanggil `idle()` dan mengirim paket UDP default (`cam=90, grip=0`) 20×/detik melawan proses aktif.
  2. Tombol `Q`/`E` sebelumnya tidak otomatis memutus mode `AUTO → MANUAL`, sehingga sudut kamera ditimpa ulang oleh autopilot di frame berikutnya.
  3. Batas tunduk `CAM_AUTO_MIN_DEG = 15°` terlalu rendah sehingga SG90 menabrak stopper mekanik (*stall*).
* **Akibat:** Target sudut pada Arduino Nano bolak-balik `15° ↔ 90°` puluhan kali per detik → servo hanya maju-mundur `±1°` di tempat (bergetar keras), arus *stall* melonjak, dan perintah tutup gripper ikut tertimpa.
* **Penyelesaian:**
  1. Menambahkan `ensure_single_instance()` (`/tmp/eksbot2_main.pid`) di [`main.py`](catkin_ws/src/eksbot_simulation/scripts/main.py#L105-L132) agar proses `main.py` lama otomatis dihentikan saat startup.
  2. Membatasi `idle()` di [`robot_api.py`](catkin_ws/src/eksbot_simulation/scripts/robot_api.py#L1284-L1295) agar hanya mengirim UDP bila ada tombol yang ditahan, serta memasukkan `cam_up`/`cam_down` (`Q`/`E`) ke daftar override manual.
  3. Menaikkan batas aman tunduk kamera `CAM_AUTO_MIN_DEG` ke **`20.0°`**.

</details>

<details open>
<summary><b><code>LOG-02</code> — Servo Kamera Kadang Nyangkut Lalu Tiba-Tiba Gerak Telat (Delay)</b> <code>[✅ Solved]</code></summary>

* **Permasalahan:** Video kamera lancar tanpa delay, tetapi fisik servo kamera kadang diam/nyangkut sesaat lalu tiba-tiba melompat bergerak beberapa saat kemudian.
* **Penyebab:**
  1. Di baudrate `115200` pada Arduino Nano (16 MHz), error clock UART (`~2,1%`) sesekali membuat 1 karakter korup sehingga ditolak validasi checksum; fungsi `sendActuatorToNano()` sebelumnya baru mengirim ulang tiap **`500 ms`**.
  2. Pembacaan UDP di ESP32 memakai `if (packetSize > 0)` (hanya mengambil 1 paket terlama per loop) sehingga paket perintah menumpuk di antrian saat telemetri encoder `10 Hz` dikirim balik melewati SoftAP ESP32-CAM.
  3. `set_keys()` di Python tidak mengirim perubahan `Q`/`E` secara instan (menunggu frame video berikutnya), ditambah `CAM_RAMP_MS = 18 ms` di Nano terlalu lambat.
* **Akibat:** Setiap ada 1 paket UART ter-drop atau antrian UDP padat, servo kamera berhenti setengah detik lalu tiba-tiba bergerak menyusul, dan klik singkat `Q`/`E` sering tidak terasa merespons.
* **Penyelesaian:**
  1. Mempercepat retry `sendActuatorToNano()` dari `500 ms` → **`80 ms`**, menguras antrian UDP dengan `while (udp.parsePacket() > 0)` agar hanya mengeksekusi perintah terbaru, dan menurunkan telemetri encoder dari `10 Hz` → **`4 Hz` (`250 ms`)** di [`firmware_esp32_control.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_esp32_control/firmware_esp32_control.ino#L396-L583).
  2. Menurunkan `CAM_RAMP_MS` dari `18 ms` → **`10 ms`** serta menambah guard `lastWrittenGrip` di [`firmware_nano_actuator.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_nano_actuator/firmware_nano_actuator.ino#L31-L125).
  3. Mengirim langkah `±5°` secara instan pada `set_keys()` di [`robot_api.py`](catkin_ws/src/eksbot_simulation/scripts/robot_api.py#L510-L526) begitu `Q`/`E` ditekan.

</details>

<details open>
<summary><b><code>LOG-03</code> — Gripper Tidak Mau Menutup Saat Mode AUTO Padahal Kubus Sudah di Capit</b> <code>[✅ Solved]</code></summary>

* **Permasalahan:** Robot berhasil mengunci, mendekati kubus, dan membuka gripper (`90°`), tetapi saat kubus sudah mentok di dalam mulut capit, gripper tetap terbuka dan robot terus maju mendorong kubus.
* **Penyebab:**
  1. Koordinat Y di OpenCV dihitung dari **atas (`0.0`) ke bawah (`1.0`)**. Mengubah `GRIP_Y_BOTTOM_RATIO` ke `0.70` justru memperketat syarat, padahal bodi dudukan gripper menutupi separuh bawah frame sehingga sisi bawah kubus mentok di **`~0.48`** (48% dari atas layar).
  2. Syarat `near_bottom` (`y_bottom >= 0.54`) untuk menurunkan kamera tahap terakhir masih lebih tinggi dari `0.48`.
* **Akibat:** Kamera tertahan di `30°` (`cam_at_bottom = False`) dan syarat `in_gripper_pocket` selalu `False` → state machine tidak pernah masuk ke fase `PICKUP`, sehingga perintah jepit (`0°`) dan angkat lift tidak pernah tereksekusi.
* **Penyelesaian:** Menurunkan `GRIP_Y_BOTTOM_RATIO` ke **`0.40`** (makin kecil = makin longgar) dan `near_bottom` ke **`0.38`** di [`robot_api.py`](catkin_ws/src/eksbot_simulation/scripts/robot_api.py#L75-L78), sehingga kamera tuntas turun ke `20°` lalu langsung menjepit (`0°`) dan mengangkat kubus.

</details>

<details open>
<summary><b><code>LOG-04</code> — Angka Encoder (L/R) Selalu Makin Besar Minus Baik Maju Maupun Mundur</b> <code>[✅ Solved]</code></summary>

* **Permasalahan:** Saat robot dijalankan maju maupun mundur, nilai `Encoder (L/R)` di HMI terus bertambah ke arah negatif (misal `-1568 / -317`) dan tidak pernah berkurang saat berbalik arah.
* **Penyebab:** ISR `isrEncL`/`isrEncR` pada ESP32 sebelumnya memakai `digitalRead()` di dalam `IRAM_ATTR` tanpa filter *debounce*, sehingga *noise* PWM motor L298N ikut terhitung sebagai pulsa dan pembacaan pin `B` selalu `LOW` (`dir = -1`).
* **Akibat:** Perhitungan jarak tempuh, heading (`θ`), dan jejak Minimap 2D melenceng jauh serta tidak membedakan gerak maju dan mundur.
* **Penyelesaian:** Menambahkan filter *debounce* **`500 µs`**, mengganti pembacaan pin dengan `gpio_get_level()` yang IRAM-safe, serta menyinkronkan tanda arah (`+` maju / `-` mundur) mengikuti arah motor aktif (`motorDirL`/`motorDirR`) di [`firmware_esp32_control.ino`](catkin_ws/src/eksbot_simulation/firmware/firmware_esp32_control/firmware_esp32_control.ino#L49-L91).

</details>

<details>
<summary><b><code>LOG-05</code> — ESP32-CAM Lag / Freeze, ROS <code>RLException</code>, &amp; Error <code>cv_bridge</code></b> <code>[✅ Solved]</code></summary>

* **Permasalahan:** Stream MJPEG patah-patah/freeze, `roslaunch` gagal dengan `RLException`, atau node simulasi gagal impor `cv_bridge` pada Python 3.
* **Penyebab:** Resolusi kamera dinaikkan melewati QVGA, lebih dari 1 klien membuka `/stream` bersamaan, environment ROS belum di-source, atau `catkin_make` memakai Python 2.
* **Akibat:** Latensi video tinggi, kamera gagal tampil di HMI, atau simulasi Gazebo tidak bisa dijalankan.
* **Penyelesaian:**
  * Pertahankan resolusi **`QVGA (320x240)`**, `jpeg_quality 10–12`, `xclk 10 MHz`, `fb_count 2`, dan pastikan hanya 1 klien membuka `/stream`.
  * Jalankan `source setup_env.sh` di setiap terminal ROS baru; rebuild `cv_bridge` dengan `cd catkin_ws && catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3`.
  * Jika Gazebo berat, turunkan `real_time_update_rate` di [`autostack_arena.world`](catkin_ws/src/eksbot_simulation/worlds/autostack_arena.world) dari `1000` ke `500`.

</details>

<details>
<summary><b><code>LOG-06</code> — Catatan Hardware PCB (Pencegahan Brownout &amp; Boot Strapping)</b> <code>[⚠️ Hardware Note]</code></summary>

* **Permasalahan:** Potensi Nano reset (*brownout*) saat servo stall dan ESP32 gagal boot acak saat posisi roda tertentu.
* **Penyebab:** Pada skematik PCB saat ini, jalur `5V` LM2596 masuk ke pin **`VIN`** Arduino Nano (butuh `≥ 7V` karena lewat regulator internal), serta `EN+` encoder terhubung ke `5V` dengan `ENC_L_B = GPIO 12` (*strapping pin* boot ESP32).
* **Akibat:** Tegangan kerja Nano bisa turun ke `~3,8V` saat beban puncak servo, dan jika `IO12` kebetulan `HIGH` saat power-on maka ESP32 gagal boot.
* **Penyelesaian:** Pada revisi wiring/PCB berikutnya, pindahkan suplai `5V` Nano ke pin **`+5V`** dan `EN+` encoder ke **`3V3`** ESP32. Bila ESP32 gagal boot saat menyala, putar sedikit roda kiri lalu tekan tombol `RST`.

</details>
