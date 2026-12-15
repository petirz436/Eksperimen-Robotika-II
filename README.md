# 🤖 Eksbot2 — AutoStack Challenge (Vision, Web HMI & Distributed ESP32)

> Dokumentasi resmi sistem robot **AutoStack Challenge**: deteksi & *tracking* kubus berwarna berbasis **OpenCV (HSV + CSRT)**, antarmuka pilot **Web HMI** dengan **PID Tuner & Blackbox Recorder**, serta arsitektur kontrol nirkabel terdistribusi menggunakan **ROS Noetic**, **ESP32-CAM**, **ESP32-Control**, dan **Arduino Nano**.

![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?style=flat-square&logo=ros)
![Python](https://img.shields.io/badge/Python-3%20%7C%20OpenCV-3776AB?style=flat-square&logo=python&logoColor=white)
![ESP32](https://img.shields.io/badge/MCU-ESP32%20%7C%20Nano-E7352C?style=flat-square&logo=espressif&logoColor=white)
![Control](https://img.shields.io/badge/Mode-Manual%20%7C%20AUTO%20PID-10B981?style=flat-square)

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
8. [Histori Progres & Troubleshooting](#8-histori-progres--troubleshooting)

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
| **ESP32-Control** | UART2 $\leftrightarrow$ Arduino Nano | `TX2: 22` $\rightarrow$ `D0`, `RX2: 23` $\leftarrow$ `D1` | Serial `115200` baud (`ACT:<cam>,<lift>,<grip>\n`) |
| **ESP32-Control** | Sensor Baterai | `GPIO 34` (ADC) | Divider `4.0x` untuk LiPo 3S (`9.9V – 12.6V`) |
| **Arduino Nano** | Servo Kamera (SG90) | `D2` | Sudut `0°–180°`, default `90°`, auto-tilt hingga `30°` |
| **Arduino Nano** | Servo Gripper Kiri & Kanan | `D3` (Kiri), `D4` (Kanan) | Default `0°` terbuka; kanan ter-invert (`180 - grip`) |
| **Arduino Nano** | Lifter Stepper (NEMA 17 + DRV8825) | `D10` (EN), `D8` (DIR), `D9` (STEP) | Mode Hybrid: `180` Jog Naik, `179` Jog Turun, `91` Stop/Hold, `0/90` Posisi AUTO |

> [!IMPORTANT]
> Pastikan **Common GND** antara ESP32-Control, Arduino Nano, dan catu daya driver motor/servo terhubung bersama, serta hindari pemakaian `GPIO 16/17` pada board **ESP32-CAM WROVER** karena bentrok dengan PSRAM.

---

## 3. Struktur Direktori Workspace

```text
eksbot2/
├── README.md                                  # Dokumentasi utama proyek
├── PROGRESS_REPORT.md                         # Laporan progres & histori log AI
├── setup_env.sh                               # Script setup ROS_IP & ROS_MASTER_URI
├── flash_ota.py                               # Tool 1-klik compile & flash OTA/USB (ESP32 & Nano)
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

## 8. Histori Progres & Troubleshooting

* Log perkembangan arsitektur dicatat di [`PROGRESS_REPORT.md`](PROGRESS_REPORT.md).

### Masalah Umum & Solusi
1. **`RLException` saat `roslaunch`:** jalankan `source setup_env.sh` di setiap terminal baru.
2. **Gazebo lambat / patah-patah:** turunkan `real_time_update_rate` di [`autostack_arena.world`](catkin_ws/src/eksbot_simulation/worlds/autostack_arena.world) dari `1000` ke `500`.
3. **Error `cv_bridge` pada Python 3:** rebuild dengan `cd catkin_ws && catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3`.
4. **ESP32-CAM *freeze* / *lag* / gagal muncul Wi-Fi:**
   * Pertahankan resolusi default **`QVGA (320x240)`**, `jpeg_quality 10–12`, `xclk 10 MHz`, `fb_count 2`. Jangan naikkan ke VGA lewat SoftAP karena bandwidth akan menumpuk latensi.
   * Pastikan hanya **satu klien** yang membuka `/stream` secara bersamaan (tutup tab stream langsung saat menjalankan `main.py`).
   * Pastikan suplai arus 5V untuk ESP32-CAM + servo memadai agar tidak *brownout* saat motor bergerak.
