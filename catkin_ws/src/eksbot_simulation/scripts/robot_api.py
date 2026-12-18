#!/usr/bin/env python3
"""
Eksbot2 Robot API & Controller Module (robot_api.py)
----------------------------------------------------
Modul penggabungan kendali perangkat keras (RobotAPI) dan logika state machine (Controller).

Komponen:
  - RobotAPI   : Antarmuka pengiriman instruksi gerak kecepatan (linear/angular) dan posisi servo
                 (gripper/lift) ke ROS Topic (/cmd_vel) atau langsung via Wi-Fi UDP ke ESP32 fisik.
                 Juga menangani pembacaan telemetri baterai ADC non-blocking dari ESP32.
  - Controller : Otak navigasi & autopilot (MANUAL/AUTO, FOLLOWING -> INTAKE -> PICKUP),
                 pemetaan kontrol keyboard (WSAD, E-STOP), manajemen crosshair dan titik bidik,
                 serta kompilasi data telemetri lengkap untuk HUD antarmuka pilot.
"""

import json
import os
import socket
import threading
import time
import urllib.request

import numpy as np

try:
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Int32, Bool
    HAS_ROS = True
except ImportError:
    HAS_ROS = False


# ======================================================================
# Konstanta Kontrol & Autopilot
# ======================================================================
MOVE_KEYS = {
    "KeyW": "fwd", "ArrowUp": "fwd",
    "KeyS": "back", "ArrowDown": "back",
    "KeyA": "right", "ArrowLeft": "right",  # Remap: Kiri (A) dibalik ke right agar motor fisik berbelok ke kiri
    "KeyD": "left", "ArrowRight": "left",   # Remap: Kanan (D) dibalik ke left agar motor fisik berbelok ke kanan
    "KeyQ": "cam_up", "KeyE": "cam_down",   # Tahan Q/E untuk naik/turun kamera perlahan
    "KeyU": "lift_up", "KeyI": "lift_down", # Tahan U/I untuk putar stepper lift terus hingga tombol dilepas
}
CAM_TILT_DEG_PER_SEC = 45.0  # Kecepatan gerak sudut kamera saat tombol Q/E ditahan
CAM_AUTO_MIN_DEG = 20.0      # Batas tunduk aman SG90 (20° masih lihat capit penuh tanpa mentok mekanik di 15°)
CAM_BASE_SEARCH_MIN_DEG = 30.0 # Batas minimal sudut kamera saat pivoting 360° mencari Base
CAM_BASE_INIT_DEG = 90.0     # Sudut kamera default tepat setelah grip berhasil untuk cari Base (60°)
CAM_AUTO_MAX_DEG = 90.0      # Batas netral/atas kamera saat AUTO tracking (derajat)
CAM_AUTO_STEP_DEG = 15.0     # Besar langkah turun kamera per tahap (90 -> 75 -> 60 -> 45 -> 30 -> 25)
CAM_STEP_SETTLE_SEC = 0.45   # Jeda diam (detik) menunggu servo selesai turun & frame stabil
CAM_GRIP_OPEN_DEG = 60.0     # Sudut kamera saat gripper otomatis MEMBUKA (saat > 60° gripper tetap TUTUP)
GRIP_OPEN_BACKUP_SEC = 0.35  # Jika objek sudah terlalu dekat saat gripper masih tutup, mundur singkat agar tidak ketahan

LOST_PAUSE_SEC = 0.30        # Fase 0: diam 0.3 detik saat target hilang agar tidak membanting
SEARCH_TILT_SEC = 1.10       # Fase 1: scan kamera naik-turun di tempat (jika tidak kabur ke pinggir)
SEARCH_LEG1_SEC = 1.40       # Fase 2a: sapu arah pertama (ke arah terakhir target terlihat)
SEARCH_LEG2_SEC = 2.40       # Fase 2b: sapu balik ke sisi berlawanan (cari kanan-kiri penuh)
SEARCH_BACKUP_SEC = 0.90     # Fase 3 (opsi terakhir): mundur pelan untuk buka jarak pandang
SEARCH_POST_SCAN_SEC = 3.80  # Fase 4: scan ulang kanan-kiri + kamera atas-bawah setelah mundur
SEARCH_DURATION_SEC = (
    LOST_PAUSE_SEC + SEARCH_TILT_SEC + SEARCH_LEG1_SEC + SEARCH_LEG2_SEC
    + SEARCH_BACKUP_SEC + SEARCH_POST_SCAN_SEC
)
SEARCH_EDGE_NORM_X = 0.35    # Jika |norm_x| > 0.35 saat hilang, langsung scan kiri-kanan dulu
SEARCH_SWEEP_ANG = 0.80      # Samakan dengan BASE_ANGULAR manual (2.0 rad/s) agar kuat spot-turn
RETURN_BASE_PIVOT_ANG = 0.80 # Samakan persis dengan BASE_ANGULAR manual (tanpa clamp 2.0 -> ikut speed_scale!)
SEARCH_BACKUP_LIN = -0.26    # Kecepatan mundur pelan saat opsi terakhir search (m/s)

STEER_DEADBAND_NORM = 0.08   # Deadband halus di tengah frame (|norm_x| <= 0.08 -> lurus)
ANG_SLEW_RATE = 2.5          # Batas laju perubahan belok (rad/s^2) agar tidak zigzag / menyentak
AUTO_FOLLOW_MIN_LIN = 0.22   # Kecepatan maju minimal AUTO FOLLOWING agar kuat membawa beban NEMA 17
AUTO_INTAKE_LIN = 0.20       # Kecepatan maju AUTO INTAKE agar tidak macet gesekan statis dari diam
AUTO_KICKSTART_LIN = 0.26    # Dorongan awal lembut (m/s) saat mulai jalan lagi setelah diam / re-lock
AUTO_KICKSTART_SEC = 0.18    # Durasi dorongan awal (detik) untuk menembus gesekan statis roda

GRIP_AREA_RATIO = 0.045      # Minimal luas bbox (~3450 px^2 @ 320x240); makin kecil = makin mudah jepit
GRIP_Y_BOTTOM_RATIO = 0.40   # Sisi bawah kubus >= 40% dari ATAS layar (0.0=atas, 1.0=bawah; makin KECIL = makin longgar!)
GRIP_MAX_NORM_X = 0.45       # Toleransi kelurusan horizontal kubus di dalam mulut capit
GRIP_CONFIRM_SEC = 0.15      # Konfirmasi stabil (~2-3 frame) sebelum menutup gripper agar tidak false-trigger

KEY_TIMEOUT = 0.8         # detik: tombol "ditahan" dianggap lepas jika heartbeat berhenti
MAX_LINEAR = 2.0         # m/s, sama dengan MAX_SPEED di firmware kontrol
BASE_LINEAR = 0.50        # m/s kecepatan maju mundur dasar (ditingkatkan dari 0.30)
BASE_ANGULAR = 2.0        # rad/s kecepatan belok dasar (ditingkatkan dari 1.2 agar bertenaga saat spot-turn)
REF_AREA = 320 * 240      # resolusi acuan ambang area (QVGA)
GRIP_AREA_REF = 12000     # luas bbox (QVGA) saat target dianggap sudah dalam jangkauan gripper

GRIP_CLOSE_ANGLE = 85     # Fisik robot: 85° = MENUTUP / JEPIT rapat (toleransi 5° dari 90°)
GRIP_OPEN_ANGLE = 5       # Fisik robot: 5° = MEMBUKA penuh (Kiri 5° / Kanan 175°, toleransi 5° dari 0°/180°)

LIFT_POS_DOWN = 0         # Mode posisi AUTO: posisi bawah (0 step)
LIFT_POS_UP = 90          # Mode posisi AUTO: posisi angkat (map 90/180 * STEPPER_MAX_STEPS)
LIFT_JOG_STOP = 91        # Mode Hybrid NEMA 17: hentikan jog & tahan posisi
LIFT_JOG_DOWN = 179       # Mode Hybrid NEMA 17: putar turun terus selama tombol I ditahan
LIFT_JOG_UP = 180         # Mode Hybrid NEMA 17: putar naik terus selama tombol U ditahan

PICKUP_STEPS = [          # (aksi, jeda setelah aksi dalam detik) — Mode Posisi NEMA 17
    ("stop", 0.15),       # Hentikan roda seketika
    ("grip_close", 0.9),  # Langsung jepit erat kubus (kirim UDP kontinu tiap frame)
    ("lift_up", 1.2),     # Angkat kubus ke posisi 90 (atas)
]

PID_DEFAULT = {
    "kp": 1.25,           # Proportional gain belok tracking (kalem untuk kamera Wi-Fi agar tidak zigzag)
    "ki": 0.00,           # Integral gain (mulai 0; naikkan tipis 0.05-0.15 jika ada offset tetap)
    "kd": 0.25,           # Derivative gain untuk redam osilasi / overshoot
    "i_max": 0.35,        # Batas anti-windup suku integral (rad/s)
    "cam_kp": 28.0,       # Disimpan untuk kompatibilitas HMI (auto-tilt memakai langkah 15°/tahap)
}

CROSSHAIR_DEFAULT = {
    "visible": True,
    "style": "cross",      # cross | gapcross | dot | circle
    "size": 24,            # panjang lengan / radius (px frame)
    "gap": 6,              # celah tengah (px frame)
    "thickness": 2,
    "color": "lime",       # lime | red | cyan | yellow | white | black
    "dx": 0,               # offset titik bidik terhadap tengah frame (px frame)
    "dy": 0,
}
CROSSHAIR_STYLES = ("cross", "gapcross", "dot", "circle")
CROSSHAIR_COLORS = ("lime", "red", "cyan", "yellow", "white", "black")

SETTINGS_PATH = os.path.join(os.path.expanduser("~"), ".config", "eksbot2", "hmi_settings.json")


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ======================================================================
# 1. RobotAPI: Antarmuka Komunikasi Hardware (UDP / ROS)
# ======================================================================
class RobotAPI:
    def __init__(self, esp_ip="192.168.4.10", esp_port=8888, use_ros=False):
        self.esp_ip = esp_ip
        self.esp_port = esp_port
        self.use_ros = use_ros and HAS_ROS

        # ROS Publishers & Subscribers
        self.cmd_pub = None
        self.servo_pub = None
        self.lift_pub = None
        self.vacuum_pub = None
        self.odom_sub = None

        # UDP Socket untuk pengiriman Wi-Fi langsung ke ESP32-Control (192.168.4.10)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setblocking(False)
        except Exception:
            pass

        # State Kecepatan, Servo & Baterai Terakhir
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        self.current_gripper = GRIP_CLOSE_ANGLE  # 90: CLOSED/JEPIT, 0: OPEN/BUKA (sesuai fisik servo)
        self.current_lift = LIFT_JOG_STOP  # 91: STOP/HOLD (Hybrid: 180=Jog Naik, 179=Jog Turun, 0/90=Posisi AUTO)
        self.current_camera = 90   # Sudut Servo Kamera (0 - 180, default 90 netral)
        self.battery_v = 12.0
        self.battery_pct = 95
        self.fw_ctrl = "-"
        self.fw_cam = "-"

        # ------------------------------------------------------------------
        # State Odometri Robot (Posisi 2D: X, Y dalam meter, Yaw dalam radian)
        # ------------------------------------------------------------------
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.wheel_radius = 0.033        # meter (~66mm diameter)
        self.wheel_base = 0.260          # meter (26 cm - sesuai WHEEL_BASE program_dimas & URDF)
        self.ticks_per_rev = 234.0       # JGA25-370 12V ~280-300 RPM (11 PPR x 21.3 gearbox, mode 1x RISING)
        self.enc_l = 0
        self.enc_r = 0
        self.rpm_l = 0.0
        self.rpm_r = 0.0
        self.motor_trim_l = 1.0          # Pengali PWM roda kiri (0.40 - 1.50) untuk imbangkan RPM
        self.motor_trim_r = 1.0          # Pengali PWM roda kanan (0.40 - 1.50) untuk imbangkan RPM
        self.has_encoder_data = False
        self._last_enc_l = None
        self._last_enc_r = None
        self._last_odom_ts = time.time()
        self._last_rpm_ts = time.time()

        if self.use_ros:
            self._init_ros()

    def _init_ros(self):
        """Menginisialisasi ROS node, publisher, & odometry subscriber."""
        try:
            if not rospy.core.is_initialized():
                return
            self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
            self.servo_pub = rospy.Publisher("/esp32/servo", Int32, queue_size=1)
            self.lift_pub = rospy.Publisher("/esp32/lift", Int32, queue_size=1)
            self.vacuum_pub = rospy.Publisher("/dummy_robot/gripper_switch", Bool, queue_size=1)
            self.odom_sub = rospy.Subscriber("/odom", Odometry, self._ros_odom_callback, queue_size=1)
            print("[ROBOT_API] ROS Publishers & Subscriber /odom aktif")
        except Exception as e:
            print(f"[ROBOT_API] ROS tidak aktif, fallback ke Wi-Fi UDP Socket: {e}")
            self.use_ros = False

    def _ros_odom_callback(self, msg):
        """Callback penerimaan odometri resmi dari ROS simulasi / node odometry."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self.pose_x = float(pos.x)
        self.pose_y = float(pos.y)

        # Hitung yaw dari quaternion (z, w)
        siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
        cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
        self.pose_yaw = float(np.arctan2(siny_cosp, cosy_cosp))

    def update_encoder_ticks(self, enc_l, enc_r):
        """
        Hitung integrasi dead reckoning dari akumulasi tick encoder (roda kiri & kanan).
        Sangat ringan dan tahan fluktuasi Wi-Fi karena berbasis total tick count.
        """
        now = time.time()
        dt = now - self._last_odom_ts
        self.enc_l = int(enc_l)
        self.enc_r = int(enc_r)
        self.has_encoder_data = True
        if self._last_enc_l is None or self._last_enc_r is None:
            self._last_enc_l = self.enc_l
            self._last_enc_r = self.enc_r
            self._last_odom_ts = now
            self._last_rpm_ts = now
            return

        d_ticks_l = self.enc_l - self._last_enc_l
        d_ticks_r = self.enc_r - self._last_enc_r
        self._last_enc_l = self.enc_l
        self._last_enc_r = self.enc_r

        # Hitung RPM aktual masing-masing roda (dengan EMA smoothing)
        if dt >= 0.04:
            inst_rpm_l = (d_ticks_l / self.ticks_per_rev) / (dt / 60.0)
            inst_rpm_r = (d_ticks_r / self.ticks_per_rev) / (dt / 60.0)
            self.rpm_l = 0.0 if (d_ticks_l == 0 and abs(self.rpm_l) < 3.0) else (0.45 * inst_rpm_l + 0.55 * self.rpm_l)
            self.rpm_r = 0.0 if (d_ticks_r == 0 and abs(self.rpm_r) < 3.0) else (0.45 * inst_rpm_r + 0.55 * self.rpm_r)
            self._last_rpm_ts = now

        # Jarak tempuh masing-masing roda dalam meter
        dist_per_tick = (2.0 * np.pi * self.wheel_radius) / self.ticks_per_rev
        dl = d_ticks_l * dist_per_tick
        dr = d_ticks_r * dist_per_tick

        # Integrasi pergerakan diferensial
        ds = (dr + dl) / 2.0
        dtheta = (dr - dl) / self.wheel_base

        # Update pose
        mid_theta = self.pose_yaw + (dtheta / 2.0)
        self.pose_x += ds * np.cos(mid_theta)
        self.pose_y += ds * np.sin(mid_theta)
        self.pose_yaw = (self.pose_yaw + dtheta + np.pi) % (2.0 * np.pi) - np.pi
        self._last_odom_ts = now

    def get_rpm(self):
        """Kembalikan (rpm_l, rpm_r), otomatis nol bila tidak ada update encoder > 0.65 detik."""
        if (time.time() - self._last_rpm_ts) > 0.65:
            self.rpm_l = 0.0
            self.rpm_r = 0.0
        return round(float(self.rpm_l), 1), round(float(self.rpm_r), 1)

    def update_cmd_odometry(self, lin, ang, dt):
        """Fallback estimasi odometri dari perintah (lin, ang) bila encoder fisik belum mengirim data."""
        if self.has_encoder_data or self.use_ros or dt <= 0.0 or dt > 0.25:
            return
        ds = float(lin) * dt
        # Konvensi fisik: ang > 0 belok kanan (yaw berkurang), ang < 0 belok kiri (yaw bertambah)
        dtheta = -float(ang) * dt
        mid_theta = self.pose_yaw + (dtheta / 2.0)
        self.pose_x += ds * np.cos(mid_theta)
        self.pose_y += ds * np.sin(mid_theta)
        self.pose_yaw = (self.pose_yaw + dtheta + np.pi) % (2.0 * np.pi) - np.pi
        self._last_odom_ts = time.time()

    def reset_odometry(self, x=0.0, y=0.0, yaw=0.0):
        """Reset pose odometri & counter encoder ke titik awal / Home (0, 0)."""
        self.pose_x = float(x)
        self.pose_y = float(y)
        self.pose_yaw = float(yaw)
        self.enc_l = 0
        self.enc_r = 0
        self._last_enc_l = None
        self._last_enc_r = None
        self._send_udp_esp({"cmd": "reset_odom"})

    def move(self, linear_x, angular_z):
        """Mengirimkan instruksi kecepatan maju/mundur (linear_x) dan belok (angular_z)."""
        self.current_linear_x = float(linear_x)
        self.current_angular_z = float(angular_z)

        # 1. Kirim via ROS jika aktif
        if self.use_ros and self.cmd_pub is not None:
            twist = Twist()
            twist.linear.x = self.current_linear_x
            twist.angular.z = self.current_angular_z
            self.cmd_pub.publish(twist)

        # 2. Kirim via Wi-Fi UDP Socket ke ESP32 fisik
        payload = {
            "cmd": "move",
            "lin": round(self.current_linear_x, 2),
            "ang": round(self.current_angular_z, 2),
            "grip": self.current_gripper,
            "lift": self.current_lift,
            "cam": self.current_camera,
            "tl": round(float(self.motor_trim_l), 2),
            "tr": round(float(self.motor_trim_r), 2),
        }
        self._send_udp_esp(payload)

    def set_camera(self, angle):
        """Mengatur sudut servo kamera (0 - 180 derajat)."""
        self.current_camera = max(0, min(int(angle), 180))
        self.move(self.current_linear_x, self.current_angular_z)

    def set_gripper(self, angle_or_state):
        """Mengatur posisi servo gripper (Fisik robot: 0° = JEPIT/CLOSE, 90° = BUKA/OPEN)."""
        if isinstance(angle_or_state, str):
            angle = GRIP_CLOSE_ANGLE if angle_or_state.upper() in ["CLOSE", "GRAB", "JEPIT"] else GRIP_OPEN_ANGLE
        else:
            angle = int(angle_or_state)

        self.current_gripper = max(0, min(angle, 180))

        if self.use_ros and self.servo_pub is not None:
            self.servo_pub.publish(Int32(data=self.current_gripper))
            if self.vacuum_pub is not None:
                is_closed = self.current_gripper > 45
                self.vacuum_pub.publish(Bool(data=is_closed))

        self.move(self.current_linear_x, self.current_angular_z)

    def set_lift(self, angle_or_state):
        """Mengatur stepper lift Mode Hybrid NEMA 17 (POS: 0/90; JOG: 180=UP, 179=DOWN, 91=STOP)."""
        if isinstance(angle_or_state, str):
            s = angle_or_state.strip().upper()
            if s in ["JOG_UP"]:
                angle = LIFT_JOG_UP
            elif s in ["JOG_DOWN"]:
                angle = LIFT_JOG_DOWN
            elif s in ["STOP", "JOG_STOP", "HOLD"]:
                angle = LIFT_JOG_STOP
            elif s in ["UP", "NAIK"]:
                angle = LIFT_POS_UP
            elif s in ["DOWN", "TURUN"]:
                angle = LIFT_POS_DOWN
            else:
                angle = LIFT_JOG_STOP
        else:
            angle = int(angle_or_state)

        self.current_lift = max(0, min(angle, 180))

        if self.use_ros and self.lift_pub is not None:
            self.lift_pub.publish(Int32(data=self.current_lift))

        self.move(self.current_linear_x, self.current_angular_z)

    def stop(self):
        """Menghentikan semua gerakan robot."""
        self.move(0.0, 0.0)

    def _send_udp_esp(self, payload_dict):
        """Mengirimkan JSON string payload via UDP ke ESP32-CAM dan membaca telemetri jika ada."""
        try:
            msg_bytes = json.dumps(payload_dict).encode('utf-8')
            self.sock.sendto(msg_bytes, (self.esp_ip, self.esp_port))
            # Kuras seluruh paket telemetri UDP di buffer (cegah penumpukan paket lama)
            for _ in range(16):
                try:
                    data, _ = self.sock.recvfrom(512)
                except (BlockingIOError, socket.error):
                    break
                if not data:
                    break
                try:
                    res = json.loads(data.decode('utf-8', errors='ignore'))
                    if "batt" in res:
                        self.battery_v = float(res["batt"])
                    if "pct" in res:
                        self.battery_pct = int(res["pct"])
                    if "fw" in res:
                        self.fw_ctrl = str(res["fw"])
                    # Telemetri encoder dari ESP32 fisik
                    if "enc_l" in res and "enc_r" in res:
                        self.update_encoder_ticks(int(res["enc_l"]), int(res["enc_r"]))
                    elif "ticks_l" in res and "ticks_r" in res:
                        self.update_encoder_ticks(int(res["ticks_l"]), int(res["ticks_r"]))
                    # Jika ESP32 mengirim koordinat jadi (opsional)
                    if "odom_x" in res and "odom_y" in res:
                        self.pose_x = float(res["odom_x"])
                        self.pose_y = float(res["odom_y"])
                        if "odom_yaw" in res:
                            self.pose_yaw = float(res["odom_yaw"])
                except ValueError:
                    pass
        except Exception:
            pass


# ======================================================================
# 2. Controller: Logika Navigasi, Autopilot & State Machine
# ======================================================================
class Controller:
    def __init__(self, robot=None, vision=None, draw_overlay=False, settings_path=SETTINGS_PATH):
        self.robot = robot if robot is not None else RobotAPI()
        self.vision = vision
        self.draw_overlay = draw_overlay      # True hanya untuk mode jendela OpenCV
        self.settings_path = settings_path
        self._lock = threading.RLock()

        self.mode = "MANUAL"                  # MANUAL | AUTO
        self.phase = "IDLE"                   # IDLE | FOLLOWING | INTAKE | PICKUP | SEARCHING
        self.speed_scale = 1.0
        self.crosshair = dict(CROSSHAIR_DEFAULT)
        self.pid = dict(PID_DEFAULT)

        self._held = set()
        self._held_ts = 0.0
        self._lift_jogging = False
        self._cam_f = float(getattr(self.robot, "current_camera", 90))
        self._cam_ts = time.time()
        self._auto_cam_ts = time.time()
        self._cam_settle_until = 0.0          # Jeda settle setelah kamera turun 15°
        self._pending_lock = None             # (nx, ny) ternormalisasi 0..1
        self._pickup_idx = -1
        self._pickup_next = 0.0
        self._cmd = (0.0, 0.0)
        self._events = []                     # pesan singkat untuk HUD
        self._last_vis = {}
        self._fps = 0.0
        self._last_t = time.time()
        self.link_ok = False
        self.source_name = "-"

        # State pelacakan memori target (untuk diam 0.3s, auto re-lock, & sweep pelan)
        self._last_seen_norm_x = 0.0
        self._last_seen_cx = 160.0
        self._last_seen_cy = 120.0
        self._lost_at = 0.0
        self._lost_from_phase = "IDLE"
        self._lost_bottom_handled = False
        self._search_start_cam = 90.0
        self._search_until = 0.0

        # State PID tracking & slew-rate limiter (reset otomatis saat target baru / lepas / ganti mode)
        self._pid_integral = 0.0
        self._pid_prev_err = None
        self._pid_d_filt = 0.0
        self._pid_last_ts = time.time()
        self._pid_terms = (0.0, 0.0, 0.0, 0.0)  # (P, I, D, out)
        self._prev_ang_cmd = 0.0
        self._prev_ang_ts = time.time()
        self._was_stopped = True
        self._kickstart_until = 0.0
        self._grip_ready_since = 0.0
        self._grip_opened_for_target = False
        self._grip_open_backup_until = 0.0

        # Plot jejak (trajectory) & navigasi pulang ke Base (Landmark + Reverse Breadcrumbs + Optical Flow)
        self._trail = [[0.0, 0.0, "IDLE"]]
        self._pickup_points = []
        self._last_base_pose = None
        self._return_waypoints = []
        self._return_stage = "INIT_PIVOT"   # INIT_PIVOT | BREADCRUMB | AREA_SCAN
        self._return_started = 0.0
        self._return_sweep_rad = 0.0
        self._return_prev_yaw = 0.0
        self._return_prev_ts = 0.0
        self._return_base_locked = False
        self._return_base_lost_at = 0.0
        self._return_last_base_cy = 0.0
        self._return_last_base_norm_x = 0.0
        self._return_turn_sign = 1.0
        self._return_map_turning = False
        self._return_search_done = False
        self._pivot_stuck_since = 0.0
        self._pivot_boost_active = False

        self._load_settings()

    # ------------------------------------------------------------------
    # Persistensi pengaturan
    # ------------------------------------------------------------------
    def _load_settings(self):
        try:
            with open(self.settings_path) as f:
                data = json.load(f)
            self.set_crosshair(data.get("crosshair", {}), save=False)
            self.set_pid(data.get("pid", {}), save=False)
            self.set_motor_trim(data.get("motor_trim", {}), save=False)
            self.speed_scale = _clamp(float(data.get("speed_scale", 1.0)), 0.3, 1.5)
        except Exception:
            pass

    def _save_settings(self):
        try:
            os.makedirs(os.path.dirname(self.settings_path), exist_ok=True)
            with open(self.settings_path, "w") as f:
                json.dump({
                    "crosshair": self.crosshair,
                    "speed_scale": self.speed_scale,
                    "pid": self.pid,
                    "motor_trim": self.get_motor_trim(),
                }, f, indent=2)
        except Exception:
            pass

    def _reset_pid_state(self):
        now = time.time()
        self._pid_integral = 0.0
        self._pid_prev_err = None
        self._pid_d_filt = 0.0
        self._pid_last_ts = now
        self._pid_terms = (0.0, 0.0, 0.0, 0.0)
        self._prev_ang_cmd = 0.0
        self._prev_ang_ts = now
        self._grip_ready_since = 0.0

    def get_pid(self):
        with self._lock:
            return dict(self.pid)

    def set_pid(self, data, save=True):
        with self._lock:
            limits = {
                "kp": (0.0, 10.0),
                "ki": (0.0, 5.0),
                "kd": (0.0, 5.0),
                "i_max": (0.0, 2.0),
                "cam_kp": (0.0, 90.0),
            }
            for key, (lo, hi) in limits.items():
                if key in data:
                    try:
                        self.pid[key] = round(_clamp(float(data[key]), lo, hi), 3)
                    except (TypeError, ValueError):
                        pass
            if save:
                self._save_settings()
            return dict(self.pid)

    def reset_pid(self):
        with self._lock:
            self.pid = dict(PID_DEFAULT)
            self._reset_pid_state()
            self._save_settings()
            self._event("PID direset ke default")
            return dict(self.pid)

    def get_motor_trim(self):
        with self._lock:
            return {
                "l": round(float(getattr(self.robot, "motor_trim_l", 1.0)), 2),
                "r": round(float(getattr(self.robot, "motor_trim_r", 1.0)), 2),
            }

    def set_motor_trim(self, data, save=True):
        with self._lock:
            if "l" in data:
                try:
                    self.robot.motor_trim_l = round(_clamp(float(data["l"]), 0.40, 1.50), 2)
                except (TypeError, ValueError):
                    pass
            if "r" in data:
                try:
                    self.robot.motor_trim_r = round(_clamp(float(data["r"]), 0.40, 1.50), 2)
                except (TypeError, ValueError):
                    pass
            self.robot._send_udp_esp({
                "cmd": "motor_trim",
                "tl": self.robot.motor_trim_l,
                "tr": self.robot.motor_trim_r,
            })
            if save:
                self._save_settings()
            return self.get_motor_trim()

    def reset_motor_trim(self):
        res = self.set_motor_trim({"l": 1.0, "r": 1.0}, save=True)
        self._event("Balance PWM direset (1.00 / 1.00)")
        return res

    # ------------------------------------------------------------------
    # Input: keyboard & aksi
    # ------------------------------------------------------------------
    def set_keys(self, codes):
        """Daftar kode tombol gerak yang SEDANG ditahan (heartbeat dari browser)."""
        with self._lock:
            prev_held = self._held
            self._held = {MOVE_KEYS[c] for c in codes if c in MOVE_KEYS}
            now = time.time()
            self._held_ts = now
            if (self._held & {"fwd", "back", "left", "right", "cam_up", "cam_down"}) and self.mode == "AUTO":
                self._set_mode("MANUAL", "Override manual")
            self._sync_held_lift(send_now=True)
            # Respons instan saat Q/E baru ditekan atau diklik singkat (tanpa menunggu frame kamera berikutnya)
            cam_pressed = (self._held & {"cam_up", "cam_down"}) - prev_held
            if cam_pressed:
                step = (5.0 if "cam_up" in cam_pressed else 0.0) - (5.0 if "cam_down" in cam_pressed else 0.0)
                self._cam_f = _clamp(self._cam_f + step, 0.0, 180.0)
                self._cam_ts = now
                self.robot.set_camera(int(round(self._cam_f)))

    def press_gui(self, direction):
        """Untuk jendela OpenCV GUI."""
        with self._lock:
            self._held = {direction}
            self._held_ts = time.time()

    def do_action(self, name, value=None):
        """Aksi sekali tekan. Mengembalikan True bila dikenali."""
        with self._lock:
            if name == "estop":
                self.estop()
            elif name == "toggle_mode":
                self._set_mode("AUTO" if self.mode == "MANUAL" else "MANUAL")
            elif name == "mode":
                self._set_mode("AUTO" if str(value).upper() == "AUTO" else "MANUAL")
            elif name == "color":
                if self.vision and self.vision.set_color_mode(str(value)):
                    self._cancel_pickup()
                    self.robot.stop()
                    self.phase = "IDLE" if self.mode == "MANUAL" else "FOLLOWING"
            elif name == "cycle_color":
                if self.vision:
                    order = ["RED", "GREEN", "BLUE", "YELLOW"]
                    curr = self.vision.active_color
                    nxt = order[(order.index(curr) + 1) % len(order)] if curr in order else "RED"
                    self.vision.set_color_mode(nxt)
                    self._cancel_pickup()
                    self.robot.stop()
                    self.phase = "IDLE" if self.mode == "MANUAL" else "FOLLOWING"
            elif name == "cancel_target":
                self.cancel_target()
            elif name == "grip":
                self.robot.set_gripper("CLOSE" if str(value).lower() in ("close", "1", "true") else "OPEN")
            elif name == "lift":
                val = str(value).lower()
                if val in ("jog_up", "180"):
                    self._lift_jogging = True
                    self.robot.set_lift("JOG_UP")
                elif val in ("jog_down", "179"):
                    self._lift_jogging = True
                    self.robot.set_lift("JOG_DOWN")
                elif val in ("up", "naik", "90", "1"):
                    self._lift_jogging = False
                    self.robot.set_lift("UP")
                elif val in ("down", "turun", "0"):
                    self._lift_jogging = False
                    self.robot.set_lift("DOWN")
                else:
                    self._lift_jogging = False
                    self.robot.set_lift("STOP")
            elif name == "cam":
                self.robot.set_camera(int(value))
                self._cam_f = float(self.robot.current_camera)
                self._event(f"Kamera: {self.robot.current_camera}°")
            elif name == "cam_up":
                self.robot.set_camera(self.robot.current_camera + int(value or 5))
                self._cam_f = float(self.robot.current_camera)
                self._event(f"Kamera: {self.robot.current_camera}°")
            elif name == "cam_down":
                self.robot.set_camera(self.robot.current_camera - int(value or 5))
                self._cam_f = float(self.robot.current_camera)
                self._event(f"Kamera: {self.robot.current_camera}°")
            elif name == "speed":
                step = 0.1 if float(value) > 0 else -0.1
                self.speed_scale = round(_clamp(self.speed_scale + step, 0.2, 1.5), 2)
                self._event(f"Kecepatan: {int(self.speed_scale * 100)}%")
                self._save_settings()
            elif name == "crosshair_toggle":
                self.crosshair["visible"] = not self.crosshair["visible"]
                self._save_settings()
            elif name == "crosshair_reset":
                self.crosshair = dict(CROSSHAIR_DEFAULT)
                self._save_settings()
            elif name == "crosshair_nudge":
                self.set_crosshair({"dx": self.crosshair["dx"] + int(value[0]),
                                    "dy": self.crosshair["dy"] + int(value[1])})
            elif name == "reset_odom":
                self.robot.reset_odometry(0.0, 0.0, 0.0)
                self._trail = [[0.0, 0.0, self.phase]]
                self._pickup_points = []
                self._last_base_pose = None
                self._event("Home diset (0, 0)")
            elif name == "return_base":
                already_sees_base = bool(self._last_vis.get("base_found"))
                self._start_return_base(
                    time.time(),
                    "Base terlihat -> langsung LOCK!" if already_sees_base else "Mode Cari Base (adaptif)",
                    keep_cam=already_sees_base,
                )
            else:
                return False
            return True

    def estop(self):
        """Henti darurat: stop motor, hentikan lift, batalkan semua, kembali ke MANUAL."""
        self._held = set()
        self._cancel_pickup()
        self._reset_pid_state()
        if self.vision:
            self.vision.reset_tracker()
        self._pending_lock = None
        self.mode = "MANUAL"
        self.phase = "IDLE"
        self._cmd = (0.0, 0.0)
        self._cam_settle_until = 0.0
        self._grip_open_backup_until = 0.0
        self._grip_opened_for_target = False
        self._search_until = 0.0
        self._lift_jogging = False
        self.robot.current_lift = LIFT_JOG_STOP
        self.robot.stop()
        self._event("E-STOP")

    def cancel_target(self):
        self._cancel_pickup()
        self._reset_pid_state()
        if self.vision:
            self.vision.reset_tracker()
        self._pending_lock = None
        self._cmd = (0.0, 0.0)
        self._cam_settle_until = 0.0
        self._grip_open_backup_until = 0.0
        self._grip_opened_for_target = False
        self._search_until = 0.0
        self._lift_jogging = False
        self.robot.current_lift = LIFT_JOG_STOP
        self.robot.current_camera = int(CAM_AUTO_MAX_DEG)
        self._cam_f = float(CAM_AUTO_MAX_DEG)
        self.robot.stop()
        self.phase = "IDLE" if self.mode == "MANUAL" else "FOLLOWING"
        self._event("Target dibatalkan")

    def request_lock(self, nx, ny):
        """Klik pada video (koordinat ternormalisasi) -> lock target & pindah ke AUTO."""
        with self._lock:
            self._pending_lock = (_clamp(float(nx), 0.0, 1.0), _clamp(float(ny), 0.0, 1.0))

    def set_crosshair(self, data, save=True):
        with self._lock:
            c = self.crosshair
            if "visible" in data:
                c["visible"] = bool(data["visible"])
            if data.get("style") in CROSSHAIR_STYLES:
                c["style"] = data["style"]
            if data.get("color") in CROSSHAIR_COLORS:
                c["color"] = data["color"]
            for key, lo, hi in (("size", 4, 120), ("gap", 0, 60), ("thickness", 1, 6),
                                ("dx", -160, 160), ("dy", -120, 120)):
                if key in data:
                    try:
                        c[key] = int(_clamp(int(data[key]), lo, hi))
                    except (TypeError, ValueError):
                        pass
            if save:
                self._save_settings()

    # ------------------------------------------------------------------
    # Internal helper
    # ------------------------------------------------------------------
    def _event(self, text):
        self._events.append((time.time(), text))
        self._events = self._events[-5:]

    def _set_mode(self, mode, reason=None):
        if mode == self.mode:
            return
        self.mode = mode
        self._cancel_pickup()
        self._reset_pid_state()
        self._auto_cam_ts = time.time()
        self.robot.stop()
        self._cmd = (0.0, 0.0)
        self.phase = "FOLLOWING" if mode == "AUTO" else "IDLE"
        self._event(reason or f"Mode {mode}")
        print(f"[MODE SWITCH] Mode berganti ke: {'MANUAL WSAD' if mode == 'MANUAL' else 'AUTO VISION NAVIGASI'}")

    def _cancel_pickup(self):
        if self._pickup_idx >= 0:
            self.robot.set_lift("STOP")
        self._pickup_idx = -1

    def _sync_held_lift(self, send_now=False):
        """Mode Hybrid NEMA 17: tahan U/I = jog (180/179), lepas = stop/hold (91) tanpa timpa mode posisi."""
        if self.phase == "PICKUP":
            return
        if self._held and time.time() - self._held_ts > KEY_TIMEOUT:
            self._held = set()
        lift_dir = ("lift_up" in self._held) - ("lift_down" in self._held)
        if lift_dir > 0:
            self._lift_jogging = True
            desired = LIFT_JOG_UP
        elif lift_dir < 0:
            self._lift_jogging = True
            desired = LIFT_JOG_DOWN
        elif self._lift_jogging or self.robot.current_lift in (LIFT_JOG_UP, LIFT_JOG_DOWN):
            self._lift_jogging = False
            desired = LIFT_JOG_STOP
        else:
            return

        if self.robot.current_lift != desired:
            if send_now:
                self.robot.set_lift(desired)
            else:
                self.robot.current_lift = desired
                if self.robot.use_ros and self.robot.lift_pub is not None:
                    self.robot.lift_pub.publish(Int32(data=desired))

    def _aim(self, frame_w, frame_h):
        return (frame_w // 2 + self.crosshair["dx"], frame_h // 2 + self.crosshair["dy"])

    def _manual_command(self, now):
        if self._held and now - self._held_ts > KEY_TIMEOUT:
            self._held = set()
        dt = min(max(now - self._cam_ts, 0.0), 0.1)
        self._cam_ts = now
        cam_dir = ("cam_up" in self._held) - ("cam_down" in self._held)
        if cam_dir != 0:
            self._cam_f = _clamp(self._cam_f + cam_dir * CAM_TILT_DEG_PER_SEC * dt, 0.0, 180.0)
            self.robot.current_camera = int(round(self._cam_f))
        fwd = ("fwd" in self._held) - ("back" in self._held)
        turn = ("left" in self._held) - ("right" in self._held)
        v_lin = min(BASE_LINEAR * self.speed_scale, MAX_LINEAR)
        v_ang = BASE_ANGULAR * self.speed_scale
        lin = fwd * v_lin
        ang = turn * v_ang * (0.7 if fwd else 1.0)
        return lin, ang

    def _run_pickup(self, now):
        if now >= self._pickup_next:
            self._pickup_idx += 1
            if self._pickup_idx >= len(PICKUP_STEPS):
                if self.vision:
                    self.vision.reset_tracker()
                self._pickup_idx = -1
                self._lift_jogging = False
                self._grip_opened_for_target = False
                # Catat titik pickup pada minimap & langsung masuk mode pulang cari Base (cam 90°)
                col = self.vision.active_color if self.vision else "RED"
                self._pickup_points.append([
                    round(float(self.robot.pose_x), 3),
                    round(float(self.robot.pose_y), 3),
                    col,
                ])
                self._pickup_points = self._pickup_points[-20:]
                self._start_return_base(now, "Pickup OK -> cari Base", keep_cam=False)
                return 0.0, 0.0
            action, delay = PICKUP_STEPS[self._pickup_idx]
            if action == "stop":
                self.robot.stop()
            elif action == "lift_down":
                self.robot.set_lift("DOWN")
            elif action == "grip_close":
                self.robot.set_gripper("CLOSE")
                self._event("Gripper JEPIT (90°)")
                print(f"[PICKUP] Eksekusi grip_close -> grip={GRIP_CLOSE_ANGLE}")
            elif action == "lift_up":
                self.robot.set_lift("UP")
                self._event("Lift NAIK (90°)")
                print("[PICKUP] Eksekusi lift_up -> lift=90")
            elif action == "lift_stop":
                self.robot.set_lift("STOP")
            self._pickup_next = now + delay
        return 0.0, 0.0

    def _compute_pid_angular(self, raw_norm_x, now, max_out, scale=1.0):
        """Hitung kecepatan belok (rad/s) berbasis PID murni + deadband halus + slew-rate limiter."""
        dt = _clamp(now - self._pid_last_ts, 0.005, 0.2)
        self._pid_last_ts = now

        # Deadband kontinu di tengah frame agar robot jalan lurus tanpa zigzag
        if abs(raw_norm_x) <= STEER_DEADBAND_NORM:
            err = 0.0
        else:
            sign = 1.0 if raw_norm_x > 0 else -1.0
            err = sign * (abs(raw_norm_x) - STEER_DEADBAND_NORM) / (1.0 - STEER_DEADBAND_NORM)

        kp = float(self.pid["kp"]) * scale
        ki = float(self.pid["ki"]) * scale
        kd = float(self.pid["kd"]) * scale
        i_max = float(self.pid["i_max"])

        p_term = kp * err

        if ki > 0.0 and i_max > 0.0:
            if abs(err) > 1e-6:
                max_int = i_max / ki
                self._pid_integral = _clamp(self._pid_integral + err * dt, -max_int, max_int)
            else:
                self._pid_integral *= 0.90
        else:
            self._pid_integral = 0.0
        i_term = ki * self._pid_integral

        if self._pid_prev_err is None:
            d_raw = 0.0
        else:
            d_raw = (err - self._pid_prev_err) / dt
        self._pid_prev_err = err
        self._pid_d_filt = 0.30 * d_raw + 0.70 * self._pid_d_filt
        d_term = kd * self._pid_d_filt

        raw_out = float(np.clip(p_term + i_term + d_term, -max_out, max_out))

        # Slew-rate limiter: cegah lonjakan belok mendadak antar frame
        dt_slew = _clamp(now - self._prev_ang_ts, 0.005, 0.2)
        self._prev_ang_ts = now
        max_delta = ANG_SLEW_RATE * dt_slew
        out = float(_clamp(raw_out, self._prev_ang_cmd - max_delta, self._prev_ang_cmd + max_delta))
        self._prev_ang_cmd = out

        self._pid_terms = (round(p_term, 3), round(i_term, 3), round(d_term, 3), round(out, 3))
        return out

    def _step_camera_down(self, now, reason=None):
        """Turunkan kamera 1 tahap (15°) menuju CAM_AUTO_MIN_DEG (15°) dan beri jeda settle."""
        if self._cam_f > CAM_AUTO_MIN_DEG + 1.0:
            self._cam_f = max(CAM_AUTO_MIN_DEG, self._cam_f - CAM_AUTO_STEP_DEG)
            self.robot.current_camera = int(round(self._cam_f))
            self._cam_settle_until = now + CAM_STEP_SETTLE_SEC
            self._reset_pid_state()
            self._event(reason or f"Kamera turun 15° -> {self.robot.current_camera}°")
            return True
        return False

    def _try_auto_relock(self, frame, v, now):
        """Auto re-lock ke kandidat warna terdekat jika target baru hilang/setelah kamera turun."""
        if not self.vision or self.mode != "AUTO" or self.phase != "SEARCHING":
            return False
        if v.get("tracking") or now < self._cam_settle_until or now >= self._search_until:
            return False
        candidates = v.get("detected_targets") or []
        if not candidates:
            return False

        frame_w = float(v.get("frame_w", frame.shape[1]) or frame.shape[1])
        last_cx = self._last_seen_cx
        last_cy = self._last_seen_cy
        # Prioritaskan kandidat yang dekat secara horizontal (karena Y naik saat kamera turun 15°)
        best = min(
            candidates,
            key=lambda t: abs(t["center"][0] - last_cx) + 0.45 * abs(t["center"][1] - last_cy)
        )
        # Saat masih fase diam (0.3s awal), hindari melompat ke kubus lain yang sangat jauh di sisi berlawanan
        sweeping = (now - self._lost_at) >= LOST_PAUSE_SEC
        if not sweeping and len(candidates) > 1 and abs(best["center"][0] - last_cx) > frame_w * 0.55:
            return False

        if self.vision.lock_target_bbox(frame, best["bbox"]):
            self._reset_pid_state()
            self._search_until = 0.0
            self._was_stopped = True
            self.phase = "FOLLOWING"
            self._event("Auto re-lock target")
            return True
        return False

    def _apply_kickstart(self, lin, now):
        """Beri dorongan awal singkat saat mulai maju dari posisi diam agar tidak macet."""
        if lin <= 0.0:
            self._was_stopped = True
            return 0.0
        if self._was_stopped:
            self._was_stopped = False
            self._kickstart_until = now + AUTO_KICKSTART_SEC
        if now < self._kickstart_until:
            return float(max(lin, AUTO_KICKSTART_LIN * self.speed_scale))
        return lin

    def _step_camera_up(self, now, reason=None):
        """Naikkan kamera 1 tahap (15°) menuju CAM_AUTO_MAX_DEG (90°) bila objek/Base terlalu di atas frame."""
        if self._cam_f < CAM_AUTO_MAX_DEG - 1.0:
            self._cam_f = min(CAM_AUTO_MAX_DEG, self._cam_f + CAM_AUTO_STEP_DEG)
            self.robot.current_camera = int(round(self._cam_f))
            self._cam_settle_until = now + CAM_STEP_SETTLE_SEC
            self._reset_pid_state()
            self._event(reason or f"Kamera naik 15° -> {self.robot.current_camera}°")
            return True
        return False

    def _home_heuristic(self, target_xy=None):
        """Peta odometri menuju target (x, y) atau Home (0,0): kembalikan (dist_m, yaw_err_rad, turn_sign)."""
        px = float(getattr(self.robot, "pose_x", 0.0))
        py = float(getattr(self.robot, "pose_y", 0.0))
        yaw = float(getattr(self.robot, "pose_yaw", 0.0))
        tx, ty = (0.0, 0.0) if target_xy is None else (float(target_xy[0]), float(target_xy[1]))
        dx, dy = tx - px, ty - py
        dist = float(np.hypot(dx, dy))
        if dist < 0.12:
            return dist, 0.0, 1.0
        target_yaw = float(np.arctan2(dy, dx))
        err = float((target_yaw - yaw + np.pi) % (2.0 * np.pi) - np.pi)
        # Sinkron dengan firmware ESP32 & update_encoder_ticks:
        # ang > 0 -> v_right > v_left -> dtheta = (dr - dl)/WB > 0 (yaw NAIK)
        turn_sign = 1.0 if err > 0.0 else -1.0
        return dist, err, turn_sign

    def _build_return_waypoints(self):
        """Bangun jalur balik (reverse breadcrumbs) dari _trail menuju _last_base_pose / Home (0,0)."""
        goal = self._last_base_pose if self._last_base_pose is not None else (0.0, 0.0)
        wps = []
        if len(self._trail) >= 2:
            # Ambil titik dari jejak secara terbalik tiap jarak >= 0.30 m agar jalur halus & bebas rintangan
            last_pt = (float(getattr(self.robot, "pose_x", 0.0)), float(getattr(self.robot, "pose_y", 0.0)))
            for pt in reversed(self._trail[:-1]):
                tx, ty = float(pt[0]), float(pt[1])
                if np.hypot(tx - last_pt[0], ty - last_pt[1]) >= 0.30:
                    wps.append((tx, ty))
                    last_pt = (tx, ty)
        if not wps or np.hypot(wps[-1][0] - goal[0], wps[-1][1] - goal[1]) >= 0.20:
            wps.append(goal)
        return wps

    def _best_turn_sign_to_home(self):
        """Hitung arah putar tercepat (+1 kanan / -1 kiri) menuju Home (0,0) berbasis odometri."""
        _, _, turn_sign = self._home_heuristic()
        return turn_sign

    def _record_trail(self):
        """Simpan jejak (x, y) tiap robot bergeser >= 3 cm untuk minimap HMI."""
        px = round(float(getattr(self.robot, "pose_x", 0.0)), 3)
        py = round(float(getattr(self.robot, "pose_y", 0.0)), 3)
        if not self._trail:
            self._trail.append([px, py, self.phase])
            return
        lx, ly = self._trail[-1][0], self._trail[-1][1]
        if np.hypot(px - lx, py - ly) >= 0.03:
            self._trail.append([px, py, self.phase])
            if len(self._trail) > 600:
                self._trail = self._trail[-600:]

    def _start_return_base(self, now, event_msg="Mode Cari Base", keep_cam=False):
        """
        Inisialisasi mode pulang cari Base (adaptif, tidak memaksa 90° jika Base sudah terlihat):
        - Jika Base sudah terlihat di sudut kamera saat ini (keep_cam=True): pertahankan sudut kamera
          & langsung LOCK tanpa jeda settle!
        - Jika kamera masih menunduk rendah (< 45°, misal baru selesai PICKUP 20°): angkat ke sudut
          lantai ideal CAM_BASE_INIT_DEG (68°).
        """
        self._cancel_pickup()
        if self.vision:
            self.vision.reset_tracker()
        self._reset_pid_state()
        self.mode = "AUTO"
        if keep_cam:
            self._cam_settle_until = 0.0
        elif self._cam_f < 45.0:
            self._cam_f = float(CAM_BASE_INIT_DEG)
            self.robot.set_camera(int(CAM_BASE_INIT_DEG))
            self._cam_settle_until = now + 0.50
        else:
            # Kamera sudah di posisi horizon (45°..90°): jangan dipaksa ke 90° agar tidak kehilangan Base!
            self._cam_settle_until = 0.0
        self._return_started = now
        self._return_sweep_rad = 0.0
        self._return_prev_yaw = float(getattr(self.robot, "pose_yaw", 0.0))
        self._return_prev_ts = now
        self._return_base_locked = bool(keep_cam)
        self._return_base_lost_at = 0.0
        self._return_last_base_cy = 0.0
        self._return_last_base_norm_x = 0.0
        self._return_turn_sign = 1.0
        self._return_waypoints = []
        self._return_stage = "PIVOT_SCAN"
        self._return_map_turning = False
        self._return_search_done = False
        self._pivot_stuck_since = 0.0
        self._pivot_boost_active = False
        self.phase = "RETURN_BASE"
        self._event(event_msg)

    def _return_base_command(self, v, now):
        """
        Mode Pulang ke Base (Full Lock Autonomous + Adaptif Dangak/Nunduk + Peta Home Anti-Osilasi):
        1. Begitu Base terdeteksi di sudut kamera mana pun -> LANGSUNG LOCK & meluncur PID ke Base!
           Kamera adaptif menyesuaikan posisi Base (bisa dangak +15° jika Base terlalu di atas, atau
           nunduk -15° jika Base mendekat ke bawah hingga mentok di 20°), lalu berhenti aman (AT_BASE).
        2. Anti-flicker 0.8s saat Base sudah terkunci: kedipan 1-3 frame tidak memutus laju robot.
        3. Selama Base belum terlihat: navigasi peta menuju Home (0,0) dengan hysteresis (25°/12°)
           agar tidak tengok kanan-kiri, lalu pivoting 360° per level kamera (hingga 30°) di area Home.
        """
        if now < self._cam_settle_until:
            self._prev_ang_cmd = 0.0
            self._was_stopped = True
            self._return_prev_yaw = float(getattr(self.robot, "pose_yaw", 0.0))
            self._return_prev_ts = now
            return 0.0, 0.0

        cam_at_bottom = self._cam_f <= (CAM_AUTO_MIN_DEG + 1.5)
        frame_h = float(v.get("frame_h", 240) or 240)

        # 1. BASE TERDETEKSI -> LANGSUNG FULL LOCK & MELUNCUR (kamera adaptif dangak/nunduk)
        if v.get("base_found") and v.get("base_bbox"):
            bx, by, bw, bh = v["base_bbox"]
            y_bottom = by + bh
            base_cy = by + (bh / 2.0)
            base_area = float(v.get("base_area_ratio", 0.0))
            base_norm_x = float(v.get("base_norm_x", 0.0))

            if not self._return_base_locked:
                self._return_base_locked = True
                self._reset_pid_state()
                self._event(f"Base LOCKED (cam {int(round(self._cam_f))}°) -> meluncur")
            self._return_base_lost_at = 0.0
            self._return_last_base_cy = base_cy
            self._return_last_base_norm_x = base_norm_x
            self._return_sweep_rad = 0.0
            self._return_map_turning = False
            self._return_search_done = False

            # Adaptif kamera: jika Base terlalu di ATAS frame -> dangak (+15°) agar masuk tengah
            if base_cy < (frame_h * 0.22) and self._cam_f < (CAM_AUTO_MAX_DEG - 1.0):
                self._step_camera_up(
                    now,
                    f"Base di atas -> cam naik {int(min(CAM_AUTO_MAX_DEG, self._cam_f + CAM_AUTO_STEP_DEG))}°"
                )
                self._was_stopped = True
                return 0.0, 0.0

            # Adaptif kamera: jika Base sudah mendekati tepi BAWAH frame -> nunduk (-15°) hingga 20°
            near_bottom = (
                (y_bottom >= frame_h - 14)
                or (base_cy >= frame_h * 0.74)
            )
            if near_bottom and not cam_at_bottom:
                self._step_camera_down(
                    now,
                    f"Base dekat -> kamera {int(max(CAM_AUTO_MIN_DEG, self._cam_f - CAM_AUTO_STEP_DEG))}°"
                )
                self._was_stopped = True
                return 0.0, 0.0

            # Syarat sampai di Base (AT_BASE): kamera sudah mentok di CAM_AUTO_MIN_DEG (20°)
            if cam_at_bottom and ((base_area >= 0.16 and y_bottom >= frame_h * 0.62) or base_area >= 0.30):
                self._reset_pid_state()
                self._was_stopped = True
                self.phase = "AT_BASE"
                self._event(f"Sampai di Base (cam {int(round(self._cam_f))}°)! Siap drop")
                print(f"[RETURN-BASE] Robot sampai di Base (cam {int(round(self._cam_f))}°, area={base_area*100:.1f}%)! Berhenti aman siap drop.")
                return 0.0, 0.0

            # Langsung meluncur maju ke Base dengan PID steering (kiri/kanan sesuai posisi Base)
            lin = self._apply_kickstart(float(0.26 * self.speed_scale), now)
            ang = self._compute_pid_angular(base_norm_x, now, max_out=1.0, scale=0.85)
            return lin, ang

        # 2. ANTI-FLICKER (0.8s) SAAT BASE SUDAH TERKUNCI
        if self._return_base_locked:
            if self._return_base_lost_at <= 0.0:
                self._return_base_lost_at = now
                if self._return_last_base_cy > (frame_h * 0.62) and not cam_at_bottom:
                    self._reset_pid_state()
                    self._was_stopped = True
                    self._step_camera_down(
                        now,
                        f"Base bawah -> kamera {int(max(CAM_AUTO_MIN_DEG, self._cam_f - CAM_AUTO_STEP_DEG))}°"
                    )
                    return 0.0, 0.0
            lost_elapsed = now - self._return_base_lost_at
            if lost_elapsed < 0.80:
                # Jaga tetap meluncur pelan lurus selama flicker singkat (tidak membanting kanan-kiri)
                return float(0.14 * self.speed_scale), 0.0
            # Hilang >= 0.8s -> lepas lock & cari ke arah terakhir Base terlihat
            self._reset_pid_state()
            self._was_stopped = True
            self._return_base_locked = False
            self._return_turn_sign = 1.0 if self._return_last_base_norm_x >= 0.0 else -1.0
            self._return_sweep_rad = 0.0
            self._return_prev_yaw = float(getattr(self.robot, "pose_yaw", 0.0))
            self._return_prev_ts = now

        # 3. PENCARIAN BASE MURNI BERBASIS VISI (TANPA PETA ENCODER — kebal slip & beda RPM!)
        #    Pivoting bertenaga (RETURN_BASE_PIVOT_ANG = 1.85 rad/s) 360° per level kamera:
        #    68° -> 53° -> 38° -> 30° (batas minimal cari Base), diukur dengan Optical Flow + timer.
        self._reset_pid_state()
        self._was_stopped = True
        if self._return_search_done:
            return 0.0, 0.0

        self._return_stage = "PIVOT_SCAN"
        dt = _clamp(now - self._return_prev_ts, 0.0, 0.25)
        self._return_prev_ts = now

        flow_dx = float(v.get("flow_dx", 0.0))
        flow_dyaw = abs(float(v.get("flow_dyaw_rad", 0.0)))
        flow_resp = float(v.get("flow_response", 0.0))

        # Anti-stuck via Optical Flow: jika latar belakang tidak bergeser > 0.45s -> boost penuh ke 2.0 rad/s!
        if abs(flow_dx) < 0.6:
            if self._pivot_stuck_since <= 0.0:
                self._pivot_stuck_since = now
            elif (now - self._pivot_stuck_since) >= 0.45:
                self._pivot_boost_active = True
        else:
            self._pivot_stuck_since = 0.0
            self._pivot_boost_active = False

        # Samakan persis dengan torsi putar MANUAL (BASE_ANGULAR * speed_scale, tanpa dipotong di 2.0!)
        base_ang = float(self._return_turn_sign * RETURN_BASE_PIVOT_ANG * self.speed_scale)
        eff_ang = float(_clamp(base_ang * (1.15 if self._pivot_boost_active else 1.0), -3.5, 3.5))

        # Ukur progres putaran 360° memakai Optical Flow kamera (fallback estimasi waktu ~4.5s/360°)
        if flow_resp >= 0.15 and flow_dyaw > 1e-4:
            self._return_sweep_rad += flow_dyaw
        else:
            # ~1.40 rad/s laju putar fisik aktual rata-rata saat pivot 1.85 rad/s berbeban
            self._return_sweep_rad += 1.40 * dt

        if self._return_sweep_rad >= (2.0 * np.pi):
            self._return_sweep_rad = 0.0
            self._pivot_stuck_since = 0.0
            self._pivot_boost_active = False
            if self._cam_f > (CAM_BASE_SEARCH_MIN_DEG + 1.0):
                next_cam = max(CAM_BASE_SEARCH_MIN_DEG, self._cam_f - CAM_AUTO_STEP_DEG)
                self._cam_f = next_cam
                self.robot.current_camera = int(round(next_cam))
                self._cam_settle_until = now + CAM_STEP_SETTLE_SEC
                self._event(f"360° belum ketemu -> cam {self.robot.current_camera}°")
                return 0.0, 0.0
            else:
                self._return_search_done = True
                self._event("Base tidak ditemukan (30° 360°) -> STOP")
                return 0.0, 0.0

        return 0.0, eff_ang

    def _auto_command(self, v, now):
        if self.phase == "PICKUP" and self._pickup_idx >= -1:
            self._was_stopped = True
            return self._run_pickup(now)

        if self.phase == "RETURN_BASE":
            return self._return_base_command(v, now)

        if self.phase == "AT_BASE":
            self._was_stopped = True
            return 0.0, 0.0

        # Jika sedang mundur singkat untuk memberi ruang gripper terbuka bebas dari kubus
        if now < self._grip_open_backup_until:
            self._prev_ang_cmd = 0.0
            self._was_stopped = True
            return float(SEARCH_BACKUP_LIN * self.speed_scale), 0.0

        # Jika kamera baru saja turun 15°, tahan roda diam sebentar sampai servo & frame stabil
        if now < self._cam_settle_until:
            self._prev_ang_cmd = 0.0
            self._was_stopped = True
            return 0.0, 0.0

        cam_at_bottom = self._cam_f <= (CAM_AUTO_MIN_DEG + 1.5)

        # 1. JIKA TARGET SEDANG TERKUNCI (TRACKING AKTIF)
        if v.get("tracking"):
            norm_x = float(v["norm_x"])
            frame_w = float(v.get("frame_w", 320) or 320)
            frame_h = float(v.get("frame_h", 240) or 240)
            target_cx = float(v.get("target_cx", frame_w / 2.0))
            target_cy = float(v.get("target_cy", frame_h / 2.0))
            bbox = v.get("bbox") or (0, 0, 10, 10)
            bx, by, bw, bh = bbox
            y_bottom = by + bh
            y_top = by

            self._last_seen_norm_x = norm_x
            self._last_seen_cx = target_cx
            self._last_seen_cy = target_cy
            self._lost_bottom_handled = False
            self._search_until = 0.0          # Reset waktu pencarian
        else:
            # 2. JIKA TARGET HILANG / TERGELINCIR DARI FRAME:
            self._reset_pid_state()
            self._was_stopped = True
            frame_h = float(v.get("frame_h", 240) or 240)
            last_cy = getattr(self, "_last_seen_cy", 0.0)
            from_track = self._lost_from_phase in ("INTAKE", "FOLLOWING", "DRIVING")

            # Jika objek hilang di bagian bawah TAPI kamera belum sampai 25° -> turunkan kamera 1x saja!
            # (Dicegah berulang agar tidak bentrok dengan scan kamera SEARCHING / dangak-nunduk!)
            if from_track and not self._lost_bottom_handled and last_cy > (frame_h * 0.65) and not cam_at_bottom:
                self._lost_bottom_handled = True
                if self._step_camera_down(now, f"Objek bawah -> kamera {int(max(CAM_AUTO_MIN_DEG, self._cam_f - CAM_AUTO_STEP_DEG))}°"):
                    self._lost_at = now + CAM_STEP_SETTLE_SEC
                    self._search_start_cam = self._cam_f
                    self._search_until = now + CAM_STEP_SETTLE_SEC + SEARCH_DURATION_SEC
                    self.phase = "SEARCHING"
                    return 0.0, 0.0

            # Fail-safe blind-spot PICKUP hanya aktif jika kamera SUDAH di 25° dan baru saja hilang (bukan saat search lama)
            if from_track and not self._lost_bottom_handled and cam_at_bottom and last_cy > (frame_h * 0.72):
                self._lost_bottom_handled = True
                self._event("Target di gripper (cam 25°) -> pickup")
                print("[AUTO-GRIP] Target masuk blind spot jepitan (kamera 25°)! Eksekusi jepit dan angkat...")
                self.phase = "PICKUP"
                self._pickup_idx = -1
                self._pickup_next = now
                return 0.0, 0.0

            self.phase = "SEARCHING"
            elapsed_lost = now - self._lost_at
            # Fase 0 (0 - 0.3s): diam tenang dulu agar tidak membanting saat flicker 1-2 frame
            if elapsed_lost < LOST_PAUSE_SEC:
                return 0.0, 0.0

            if now >= self._search_until:
                return 0.0, 0.0

            # Tandai handled agar tidak memicu ulang "Objek bawah" saat kamera naik-turun di SEARCHING
            self._lost_bottom_handled = True

            t_s = elapsed_lost - LOST_PAUSE_SEC
            first_sign = 1.0 if self._last_seen_norm_x >= 0.0 else -1.0
            skip_tilt = abs(self._last_seen_norm_x) > SEARCH_EDGE_NORM_X
            t_tilt_end = 0.0 if skip_tilt else SEARCH_TILT_SEC
            t_lr1_end = t_tilt_end + SEARCH_LEG1_SEC
            t_lr2_end = t_lr1_end + SEARCH_LEG2_SEC
            t_back_end = t_lr2_end + SEARCH_BACKUP_SEC
            t_post1_end = t_back_end + 1.40

            # Fase 1: Scan kamera naik-turun di tempat (atas -> bawah)
            if t_s < t_tilt_end:
                if t_s < (SEARCH_TILT_SEC * 0.5):
                    cam_target = min(CAM_AUTO_MAX_DEG, max(75.0, self._search_start_cam + 25.0))
                else:
                    cam_target = max(CAM_AUTO_MIN_DEG, min(45.0, self._search_start_cam - 25.0))
                self._cam_f = cam_target
                self.robot.current_camera = int(round(cam_target))
                return 0.0, 0.0

            # Fase 2: Scan kiri-kanan (ke arah terakhir dulu, lalu balik arah ke sisi berlawanan)
            if t_s < t_lr2_end:
                cam_scan = 75.0 if last_cy < (frame_h * 0.55) else 55.0
                self._cam_f = cam_scan
                self.robot.current_camera = int(round(cam_scan))
                turn_sign = first_sign if t_s < t_lr1_end else -first_sign
                return 0.0, float(turn_sign * SEARCH_SWEEP_ANG * self.speed_scale)

            # Fase 3 (opsi terakhir): Mundur pelan untuk memperluas sudut pandang kamera
            if t_s < t_back_end:
                self._cam_f = 60.0
                self.robot.current_camera = 60
                return float(SEARCH_BACKUP_LIN * self.speed_scale), 0.0

            # Fase 4: Setelah mundur, scan ulang kanan-kiri sambil kamera atas (75°) & bawah (45°)
            if t_s < t_post1_end:
                self._cam_f = 75.0
                self.robot.current_camera = 75
                return 0.0, float(first_sign * SEARCH_SWEEP_ANG * self.speed_scale)
            else:
                self._cam_f = 45.0
                self.robot.current_camera = 45
                return 0.0, float(-first_sign * SEARCH_SWEEP_ANG * self.speed_scale)

        # MANAJEMEN BUKA-TUTUP GRIPPER CERDAS (Fisik: 0° = TUTUP/JEPIT, 90° = BUKA):
        # - Saat masih jauh (cam > 60°): tutup gripper (0°) agar objek lain di arena tidak tersangkut.
        # - Saat sudah mendekat (cam <= 60° atau area >= 2.5%): buka gripper (90°) sebelum menyentuh kubus!
        # - Jika kubus terlanjur sangat dekat (area >= 3.5% atau cam <= 45°) saat gripper masih tertutup,
        #   mundur pelan 0.35s sambil membuka gripper agar tidak tertahan kubus!
        frame_area = max(1.0, frame_w * frame_h)
        area_ratio = float(bw * bh) / frame_area
        near_for_open = (self._cam_f <= CAM_GRIP_OPEN_DEG + 1.0) or (area_ratio >= 0.025)
        too_close_for_closed = (self._cam_f <= 46.0) or (area_ratio >= 0.035)

        if not self._grip_opened_for_target:
            if near_for_open:
                was_closed = self.robot.current_gripper > 45
                self.robot.current_gripper = GRIP_OPEN_ANGLE
                self._grip_opened_for_target = True
                if was_closed and too_close_for_closed:
                    # Kubus sudah terlalu dekat di depan capit tertutup -> mundur sebentar agar capit bebas buka!
                    self._grip_open_backup_until = now + GRIP_OPEN_BACKUP_SEC
                    self._cam_settle_until = max(self._cam_settle_until, now + GRIP_OPEN_BACKUP_SEC + 0.15)
                    self._reset_pid_state()
                    self._was_stopped = True
                    self._event("Mundur singkat -> buka gripper")
                    return float(SEARCH_BACKUP_LIN * self.speed_scale), 0.0
                elif was_closed:
                    # Jarak masih aman (~25-35 cm): jeda singkat agar servo gripper selesai membuka penuh
                    self._cam_settle_until = max(self._cam_settle_until, now + 0.35)
                    self._was_stopped = True
                    self._event("Dekat objek -> buka gripper")
                    return 0.0, 0.0
            else:
                # Masih jauh di perjalanan (cam > 60° & objek kecil): jaga gripper tertutup agar tidak menyangkut
                if self.robot.current_gripper <= 45:
                    self.robot.current_gripper = GRIP_CLOSE_ANGLE

        # CEK TILT KAMERA BERTAHAP 15° (90 -> 75 -> 60 -> 45 -> 30 -> 25):
        # Turunkan kamera bila objek mendekati bawah frame ATAU kubus sudah cukup besar di separuh bawah
        # agar kamera tidak nyangkut di 30°/45°/90° sebelum mencapai batas grip 25°!
        near_bottom = (
            (y_bottom >= frame_h - 18)
            or (target_cy >= frame_h * 0.68)
            or (area_ratio >= 0.038 and y_bottom >= frame_h * 0.38)
        )
        if near_bottom and not cam_at_bottom:
            self._step_camera_down(now)
            # Jika langkah turun ini mencapai <= 60°, langsung buka gripper bersamaan selama jeda settle 0.45s!
            if not self._grip_opened_for_target and self._cam_f <= CAM_GRIP_OPEN_DEG + 1.0:
                self.robot.current_gripper = GRIP_OPEN_ANGLE
                self._grip_opened_for_target = True
                self._event(f"Kamera {int(round(self._cam_f))}° -> buka gripper")
            self._was_stopped = True
            return 0.0, 0.0

        # CEK SYARAT GRIP / PICKUP (WAJIB kamera sudah di 25°):
        in_lower_half = target_cy > (frame_h * 0.52)
        in_intake_zone = (target_cy > (frame_h * 0.65)) or cam_at_bottom
        in_gripper_pocket = (
            (area_ratio >= GRIP_AREA_RATIO)
            and (y_bottom >= frame_h * GRIP_Y_BOTTOM_RATIO)
            and (abs(norm_x) <= GRIP_MAX_NORM_X)
        )
        sinking_at_bottom = (y_bottom >= frame_h - 4) and (target_cy >= frame_h * 0.75) and (y_top >= frame_h * 0.48)

        if cam_at_bottom and (in_gripper_pocket or (in_lower_half and sinking_at_bottom)):
            if self._grip_ready_since <= 0.0:
                self._grip_ready_since = now
            if (now - self._grip_ready_since) >= GRIP_CONFIRM_SEC or sinking_at_bottom:
                self._event(f"Kubus di dalam capit (cam {int(round(self._cam_f))}°) -> pickup")
                print(f"[AUTO-GRIP] Kubus terdeteksi di capit (cam {int(round(self._cam_f))}°, area={area_ratio*100:.1f}%)! Eksekusi jepit & angkat...")
                self._reset_pid_state()
                self._was_stopped = True
                self.phase = "PICKUP"
                self._pickup_idx = -1
                self._pickup_next = now
                return 0.0, 0.0
            # Tahan pelan selama jeda konfirmasi 0.18s agar tidak mendorong kubus pergi
            return 0.0, 0.0
        else:
            self._grip_ready_since = 0.0

        # ==============================================================
        # CONTINUOUS ARC STEERING + PID TRACKING ANTI-ZIGZAG
        # (Memakai norm_x murni tanpa lead_time agar tidak bentrok dengan Kd)
        # ==============================================================

        if in_intake_zone:
            # FASE INTAKE: Target sudah sangat dekat di depan sela capit
            self.phase = "INTAKE"
            lin = self._apply_kickstart(float(AUTO_INTAKE_LIN * self.speed_scale), now)
            ang = self._compute_pid_angular(norm_x, now, max_out=0.95, scale=0.85)
            return lin, ang

        # FASE FOLLOWING (Pursuit Kontinu):
        self.phase = "FOLLOWING"

        # 1. Base Linear Speed berdasarkan perkiraan jarak (posisi Y target di frame):
        dist_ratio = max(0.0, float(frame_h - target_cy) / float(frame_h))
        v_base = 0.24 + (0.18 * dist_ratio)

        # 2. Curvature Modulation:
        steer_factor = max(0.60, 1.0 - 0.45 * abs(norm_x))
        lin = float(np.clip(v_base * steer_factor, AUTO_FOLLOW_MIN_LIN, MAX_LINEAR)) * self.speed_scale
        lin = self._apply_kickstart(lin, now)

        # 3. Angular Speed dengan PID murni + slew-rate limiter (dapat di-tuning di HMI):
        ang = self._compute_pid_angular(norm_x, now, max_out=1.2, scale=1.0)

        return lin, ang

    # ------------------------------------------------------------------
    # Siklus utama (dipanggil tiap frame dari main.py)
    # ------------------------------------------------------------------
    def update(self, frame):
        """Memproses satu frame -> (frame_untuk_tampil, telemetri). Juga mengirim perintah ke robot."""
        now = time.time()
        with self._lock:
            h, w = frame.shape[:2]

            # Lock via klik dilakukan pada frame BERSIH (sebelum overlay apa pun)
            if self._pending_lock is not None:
                nx, ny = self._pending_lock
                self._pending_lock = None
                px_click, py_click = int(nx * w), int(ny * h)
                # Cek dulu apakah pengguna mengklik langsung kotak cyan BASE yang sedang terdeteksi
                clicked_base = False
                if self._last_vis.get("base_found") and self._last_vis.get("base_bbox"):
                    bx, by, bw, bh = self._last_vis["base_bbox"]
                    if (bx - 10) <= px_click <= (bx + bw + 10) and (by - 10) <= py_click <= (by + bh + 10):
                        clicked_base = True
                if clicked_base:
                    self._held = set()
                    self._start_return_base(now, f"Base diklik (cam {int(round(self._cam_f))}°) -> LOCK!", keep_cam=True)
                elif self.vision and self.vision.lock_at_point(frame, px_click, py_click):
                    self._held = set()
                    self._cancel_pickup()
                    self._reset_pid_state()
                    self._auto_cam_ts = now
                    self._cam_settle_until = 0.0
                    self._grip_open_backup_until = 0.0
                    self._grip_opened_for_target = False
                    self._search_until = 0.0
                    self._last_seen_cx = float(nx * w)
                    self._last_seen_cy = float(ny * h)
                    # Jika kamera masih jauh (> 60°), tutup gripper (0°) saat mulai perjalanan agar objek lain tidak tersangkut
                    if self._cam_f > CAM_GRIP_OPEN_DEG + 1.0:
                        self.robot.current_gripper = GRIP_CLOSE_ANGLE
                    if self.mode != "AUTO":
                        self.mode = "AUTO"
                    self.phase = "FOLLOWING"
                    self._event("Target terkunci")
                else:
                    self._event("Lock gagal")

            if self.vision:
                frame_out, v = self.vision.process_frame(
                    frame, manual_mode=(self.mode == "MANUAL"),
                    aim=self._aim(w, h), draw=self.draw_overlay,
                    find_base=(self.mode == "AUTO" and self.phase in ("RETURN_BASE", "AT_BASE")),
                    cam_deg=self._cam_f)
                # Landmark Memory: catat koordinat Base jika terlihat jelas (terutama terverifikasi RGB+Kuning)
                if v.get("base_found") and (v.get("base_yellow_verified") or float(v.get("base_area_ratio", 0.0)) >= 0.06):
                    self._last_base_pose = (
                        round(float(getattr(self.robot, "pose_x", 0.0)), 3),
                        round(float(getattr(self.robot, "pose_y", 0.0)), 3),
                    )
            else:
                frame_out, v = frame, {}

            if v.get("lost"):
                self._event("TARGET LOST - SEARCHING")
                self._reset_pid_state()
                self._was_stopped = True
                self._lost_at = now
                self._lost_bottom_handled = False
                self._search_start_cam = self._cam_f
                if self.phase != "SEARCHING":
                    self._lost_from_phase = self.phase
                if self.mode == "AUTO":
                    self._search_until = now + SEARCH_DURATION_SEC
                else:
                    self.robot.stop()

                if self.phase != "PICKUP":
                    self.phase = "SEARCHING" if self.mode == "AUTO" else "IDLE"

            # Coba auto re-lock pada frame bersih jika sedang SEARCHING & kamera sudah stabil
            relocked = self._try_auto_relock(frame, v, now)

            self._sync_held_lift(send_now=False)

            if self.mode == "MANUAL":
                lin, ang = self._manual_command(now)
            elif relocked:
                lin, ang = 0.0, 0.0
            else:
                lin, ang = self._auto_command(v, now)

            self._cmd = (lin, ang)
            # Kirim UDP terus tiap frame termasuk saat PICKUP agar perintah grip/lift tidak pernah hilang
            self.robot.move(lin, ang)

            dt = now - self._last_t
            self._last_t = now
            if dt > 0:
                self._fps = 0.9 * self._fps + 0.1 * (1.0 / dt) if self._fps else 1.0 / dt
                # Fallback estimasi odometri jika encoder fisik belum mengirim data
                self.robot.update_cmd_odometry(lin, ang, dt)
            self._record_trail()
            self._last_vis = v
            return frame_out, self.telemetry()

    def idle(self):
        """Dipanggil saat TIDAK ada frame baru: MANUAL tetap bisa jalan saat tombol ditahan, tanpa spam UDP bila idle."""
        with self._lock:
            self._sync_held_lift(send_now=False)
            if self.mode == "MANUAL":
                was_moving = (self._cmd != (0.0, 0.0)) or (self.robot.current_lift in (LIFT_JOG_UP, LIFT_JOG_DOWN))
                lin, ang = self._manual_command(time.time())
                self._cmd = (lin, ang)
                # Hanya kirim UDP bila sedang ada tombol ditahan ATAU transisi berhenti (cegah proses zombie spam cam=90!)
                if self._held or was_moving or (lin != 0.0 or ang != 0.0):
                    self.robot.move(lin, ang)
                return
            self._cmd = (0.0, 0.0)
            self._held = set()
            self._cancel_pickup()
            self._reset_pid_state()
            if self.phase == "PICKUP":
                self.phase = "FOLLOWING"
            self._lift_jogging = False
            if self.robot.current_lift in (LIFT_JOG_UP, LIFT_JOG_DOWN):
                self.robot.current_lift = LIFT_JOG_STOP
            self.robot.stop()

    # ------------------------------------------------------------------
    # Telemetri untuk HUD
    # ------------------------------------------------------------------
    def telemetry(self):
        with self._lock:
            v = self._last_vis or {}
            now = time.time()
            targets = [{"id": t["id"], "bbox": list(t["bbox"])} for t in v.get("detected_targets", [])]
            bbox = list(v["bbox"]) if v.get("bbox") else None
            base_bbox = list(v["base_bbox"]) if v.get("base_bbox") else None
            fw = int(v.get("frame_w", 320))
            fh = int(v.get("frame_h", 240))
            area = int(v.get("target_area", 0))
            area_ratio = round(float(area) / float(max(1, fw * fh)), 4)
            rpm_l, rpm_r = self.robot.get_rpm() if hasattr(self.robot, "get_rpm") else (0.0, 0.0)
            active_col = self.vision.active_color if self.vision else "RED"
            return {
                "mode": self.mode,
                "phase": self.phase,
                "color": active_col,
                "tracking": bool(v.get("tracking")),
                "lost": bool(v.get("lost")),
                "norm_x": round(float(v.get("norm_x", 0.0)), 3),
                "err_x": round(float(v.get("error_x", 0.0)), 1),
                "err_y": round(float(v.get("error_y", 0.0)), 1),
                "area": area,
                "area_ratio": area_ratio,
                "bbox": bbox,
                "base_found": bool(v.get("base_found")),
                "base_bbox": base_bbox,
                "base_aspect": float(v.get("base_aspect", 0.0)),
                "base_yellow_verified": bool(v.get("base_yellow_verified")),
                "flow_dx": float(v.get("flow_dx", 0.0)),
                "pivot_boost": bool(self._pivot_boost_active),
                "return_stage": self._return_stage if self.phase == "RETURN_BASE" else "-",
                "targets": targets,
                "target_center": [round(float(v.get("target_cx", 0)), 1), round(float(v.get("target_cy", 0)), 1)],
                "frame": [fw, fh],
                "aim": list(v.get("aim", (160, 120))),
                "lin": round(self._cmd[0], 2),
                "ang": round(self._cmd[1], 2),
                "grip": int(getattr(self.robot, "current_gripper", 0)),
                "lift": int(getattr(self.robot, "current_lift", 0)),
                "cam": int(getattr(self.robot, "current_camera", 90)),
                "speed_scale": self.speed_scale,
                "keys": sorted(self._held),
                "fps": round(self._fps, 1),
                "fw_ctrl": str(getattr(self.robot, "fw_ctrl", "-")),
                "fw_cam": str(getattr(self.robot, "fw_cam", "-")),
                "link": bool(self.link_ok),
                "source": self.source_name,
                "battery_v": round(float(getattr(self.robot, "battery_v", 12.0)), 2),
                "battery_pct": int(getattr(self.robot, "battery_pct", 95)),
                "odom_x": round(float(getattr(self.robot, "pose_x", 0.0)), 3),
                "odom_y": round(float(getattr(self.robot, "pose_y", 0.0)), 3),
                "odom_deg": round(float(np.degrees(getattr(self.robot, "pose_yaw", 0.0))), 1),
                "enc_l": int(getattr(self.robot, "enc_l", 0)),
                "enc_r": int(getattr(self.robot, "enc_r", 0)),
                "rpm_l": rpm_l,
                "rpm_r": rpm_r,
                "motor_trim": self.get_motor_trim(),
                "has_encoder": bool(getattr(self.robot, "has_encoder_data", False)),
                "trail": self._trail[-250:],
                "pickup_points": list(self._pickup_points),
                "obj_vel_x": round(float(v.get("vel_x", 0.0)), 1),
                "obj_vel_y": round(float(v.get("vel_y", 0.0)), 1),
                "obj_speed": round(float(v.get("speed", 0.0)), 1),
                "obj_dir": str(v.get("move_dir", "STILL")),
                "pred_target": list(v.get("pred_target", [0, 0])),
                "crosshair": dict(self.crosshair),
                "pid": dict(self.pid),
                "pid_terms": list(self._pid_terms),
                "events": [{"t": round(now - t, 1), "text": s} for t, s in self._events if now - t < 4.0],
            }
