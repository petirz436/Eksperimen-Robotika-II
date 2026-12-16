<div align="center">

<img src="assets/hero_banner.svg" alt="Eksbot2 AutoStack Telemetry Report Banner" width="100%"/>

<br/><br/>

# 📊 LAPORAN PENGUJIAN & ANALISIS TELEMETRI — EKSBOT2

<p>
  <img src="https://img.shields.io/badge/Tanggal_Uji-17_Des_2026-0EA5E9?style=for-the-badge" alt="Tanggal Uji"/>
  <img src="https://img.shields.io/badge/Misi-Full_Autonomous_OK-10B981?style=for-the-badge" alt="Status Misi"/>
  <img src="https://img.shields.io/badge/FPS_Rata--rata-14.2_--_16.0_FPS-8B5CF6?style=for-the-badge" alt="FPS"/>
  <img src="https://img.shields.io/badge/Firmware-ctrl--v2.5_%7C_cam--v2.1-F59E0B?style=for-the-badge" alt="Firmware"/>
</p>

<p>
  <a href="#-showcase-video--gif-uji-lapangan">🎬 Video &amp; GIF</a> •
  <a href="#-alur-state-machine-terverifikasi">🔄 Alur Misi</a> •
  <a href="#-ringkasan-metrik-telemetri">📋 Metrik</a> •
  <a href="#-plot-analisis-telemetri-4-panel">📈 Plot 4-Panel</a> •
  <a href="#-temuan--rekomendasi-tuning">💡 Rekomendasi</a> •
  <a href="README.md">📘 README</a> •
  <a href="PROGRESS_REPORT.md">📝 Progress Report</a>
</p>

</div>

---

> Dokumen ini menyajikan hasil pengujian lapangan sistem robot otonom **Eksbot2 AutoStack Challenge** secara kuantitatif berdasarkan data **Blackbox Telemetry CSV (47 kolom @ 10 Hz)** dan **rekaman video ber-overlay Computer Vision (640×480 MP4)**.

---

## 🎬 Showcase Video & GIF Uji Lapangan

<table>
  <tr>
    <th width="50%">🤖 Run 1 (00:36 WIB) — Misi Penuh (Lock → Pickup → Return Base)</th>
    <th width="50%">🏁 Run 2 (00:37 WIB) — Adaptive Return Base (68° → 20° → AT_BASE)</th>
  </tr>
  <tr>
    <td align="center">
      <img src="assets/demo_run1_full_mission.gif" alt="Demo Run 1 Full Mission" width="100%"/>
      <br/><br/>
      <a href="catkin_ws/src/eksbot_simulation/scripts/hmi/recordings/video/eksbot2_flight_20261217_003555.mp4">
        <img src="https://img.shields.io/badge/▶_Tonton_Video_MP4_Penuh-Run_1_(4.6_MB)-2563EB?style=flat-square" alt="Video Run 1"/>
      </a>
      <a href="catkin_ws/src/eksbot_simulation/scripts/hmi/recordings/telemetry/eksbot2_telemetry_2026-12-16T17-36-35-308Z.csv">
        <img src="https://img.shields.io/badge/📄_CSV_Blackbox-386_Baris-10B981?style=flat-square" alt="CSV Run 1"/>
      </a>
      <br/><sub><i>Mengunci kubus → auto-tilt 20° → jepit (85°) &amp; angkat NEMA 17 → pulang ke Home (jarak akhir 0,17 m)</i></sub>
    </td>
    <td align="center">
      <img src="assets/demo_run2_return_base.gif" alt="Demo Run 2 Return Base" width="100%"/>
      <br/><br/>
      <a href="catkin_ws/src/eksbot_simulation/scripts/hmi/recordings/video/eksbot2_flight_20261217_003709.mp4">
        <img src="https://img.shields.io/badge/▶_Tonton_Video_MP4_Penuh-Run_2_(2.1_MB)-2563EB?style=flat-square" alt="Video Run 2"/>
      </a>
      <a href="catkin_ws/src/eksbot_simulation/scripts/hmi/recordings/telemetry/eksbot2_telemetry_2026-12-16T17-37-28-634Z.csv">
        <img src="https://img.shields.io/badge/📄_CSV_Blackbox-186_Baris-10B981?style=flat-square" alt="CSV Run 2"/>
      </a>
      <br/><sub><i>Mendeteksi BASE BLUE (cyan) di 68° → full-lock meluncur PID → turun mulus ke 20° → berhenti aman di AT_BASE</i></sub>
    </td>
  </tr>
</table>

---

## 🔄 Alur State Machine Terverifikasi

```mermaid
flowchart LR
    IDLE["🟦 IDLE / MANUAL<br/>Set Home (0,0)"] -->|Klik Kubus| FOLLOW["🔵 FOLLOWING<br/>PID Steering + Smart Grip"]
    FOLLOW -->|Dekat / Cam ≤ 60°| INTAKE["🟣 INTAKE<br/>Buka Capit 5° · Auto-Tilt 15°"]
    INTAKE -->|Cam 20° + Area ≥ 4.5%| PICKUP["🟡 PICKUP<br/>Jepit 85° (Relax 1°) · Lift 90°"]
    PICKUP -->|Kamera 68°| RET["🟠 RETURN_BASE<br/>Peta Home + Full-Lock Base"]
    RET -->|Base Dekat · Cam 20°| ATBASE["🟢 AT_BASE<br/>Berhenti Aman · Siap Drop"]
```

---

## 📋 Ringkasan Metrik Telemetri

| Parameter Analisis | Run 1 (`00:36 WIB` · Full Mission) | Run 2 (`00:37 WIB` · Return Base) | Evaluasi |
| :--- | :---: | :---: | :--- |
| **Durasi & Jumlah Sampel** | `39,3 detik` (`386` baris) | `18,9 detik` (`186` baris) | ✅ Log 10 Hz kontinu, 0 paket hilang |
| **Transisi Fase** | `IDLE → FOLLOWING → INTAKE → PICKUP → RETURN_BASE` | `IDLE → RETURN_BASE → AT_BASE` | ✅ Seluruh siklus otonom sukses hingga `AT_BASE` |
| **Stabilitas Frame Rate** | **`16,0 FPS`** (`13,7 – 24,6 FPS`) | **`14,2 FPS`** (`13,3 – 17,9 FPS`) | ✅ Stabil, tidak ada *freeze* / *lag* stream |
| **Deteksi Base (`Base_Found`)** | `35` frame (`9,1%`) | **`96` frame (`51,6%`)** | ✅ Filter Base mendatar + mask zona capit akurat |
| **Rentang Sudut Kamera** | `20° – 90°` | `20° – 68°` | ✅ Auto-tilt adaptif mulus, bebas stall |
| **Aktuator Gripper & Lift** | Grip `5° / 85°` · Lift `90° / 91` | Grip `85°` · Lift `90°` | ✅ Toleransi 5° & kendur 1° berjalan aman |
| **Tracking `Error_X` (Kubus)** | Mean `-58,9 px` · RMSE `79,6 px` | — *(fokus tracking Base)* | ℹ️ Perlu geser `Crosshair Offset X` tipis ke kiri |
| **RPM Jalan Lurus (Kiri vs Kanan)** | `56,9` vs `54,2 RPM` (`Δ +2,7 RPM`) | **`76,1` vs `48,1 RPM` (`Δ +28,0 RPM`)** | ⚠️ Motor Kiri lebih cepat ~12–37% dari Kanan |
| **RPM Puncak (Absolut)** | Kiri `233,1` · Kanan `207,6 RPM` | Kiri `176,0` · Kanan `146,6 RPM` | ⚠️ Disarankan set `Trim PWM Kiri ≈ 0.85` |
| **Posisi Akhir Odometri vs Home** | `(0,12 m, -0,12 m)` — **`0,17 m`** dari Home | `(-0,60 m, -1,52 m)` — `1,63 m` | ✅ Akurasi pulang Run 1 sangat presisi (`17 cm`) |

---

## 📈 Plot Analisis Telemetri (4-Panel)

Setiap grafik di bawah memetakan 4 subsistem sekaligus secara tersinkronisasi terhadap waktu:
1. **Jejak Odometri 2D** (Encoder JGA25-370 · `234 tick/rev` · `HOME (0,0)` = kotak hijau).
2. **Error X Vision, Perintah Angular PID & Zona Deteksi Base**.
3. **Perbandingan RPM Roda Kiri vs Kanan** (deteksi ketidakseimbangan motor DC).
4. **Profil Aktuator (Sudut Kamera & Gripper) + Stabilitas FPS**.

### 🔹 Grafik 1 — Run 1 (`00:36 WIB`: Full Mission)
<p align="center">
  <img src="assets/plot_run1_full_mission.png" alt="Plot Telemetri 4-Panel Run 1" width="100%"/>
</p>

### 🔹 Grafik 2 — Run 2 (`00:37 WIB`: Adaptive Return Base → `AT_BASE`)
<p align="center">
  <img src="assets/plot_run2_return_base.png" alt="Plot Telemetri 4-Panel Run 2" width="100%"/>
</p>

---

## 💡 Temuan & Rekomendasi Tuning

> [!TIP]
> **1. Kalibrasi Balance Motor DC (`Trim PWM Kiri = 0.85`):**
> Berdasarkan Panel 3 pada kedua plot, motor **Kiri** konsisten berputar lebih cepat daripada motor **Kanan** (puncak `233 vs 208 RPM` pada Run 1; rata-rata lurus `76,1 vs 48,1 RPM` pada Run 2).
> * **Tindakan:** Gunakan kartu **Monitor RPM & Balance PWM** di Web HMI — turunkan **`Trim PWM Kiri` ke `0.85`** (atau tekan **`⚡ Auto-Imbang`** saat menahan `W`) agar robot melaju lurus alami tanpa membebani PID.

> [!NOTE]
> **2. Koreksi Bias Horizontal (`Error_X` rata-rata `-58,9 px` di Run 1):**
> Saat mengejar kubus di Run 1, target cenderung berada sedikit di sisi kiri crosshair.
> * **Tindakan:** Geser **`Crosshair Offset X`** sekitar `-15` s/d `-25 px` untuk mengompensasi sudut pemasangan kamera, dan naikkan **`Kp Belok`** tipis dari `1.25 → 1.45` jika ingin respons belok sedikit lebih tegas.

> [!IMPORTANT]
> **3. Validasi Stabilitas Hardware & Software:**
> * Pemindahan pin encoder ke **`27, 14, 25, 26`** (bebas *boot strapping pin* `IO12`) + filter *debounce* `500 µs` membuat ESP32-Control booting 100% stabil dan pembacaan RPM/odometri bersih.
> * Toleransi gripper **`5° – 175°`** (`BUKA = 5°/175°`, `JEPIT = 85°/95°` + kendur `1°` ke `84°/96°` tanpa `detach`) menjaga capit tetap kokoh memegang kubus sekaligus mencegah servo overheat.

---

<div align="center">
  <sub>Disusun otomatis dari data Blackbox Eksbot2 · <a href="README.md">Kembali ke README</a> · <a href="PROGRESS_REPORT.md">Lihat Progress Report</a></sub>
</div>

