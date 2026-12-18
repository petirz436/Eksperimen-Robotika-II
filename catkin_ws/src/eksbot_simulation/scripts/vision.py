#!/usr/bin/env python3
"""
Eksbot2 Vision Engine Module (vision.py)
----------------------------------------
Modul pengolahan citra OpenCV modular untuk deteksi dan tracking kubus RGB (Red, Green, Blue).

Alur (mirip "lock-on" rudal/drone):
  1. FILTER WARNA : HSV mask + morphology + contour -> kandidat target.
  2. LOCK         : operator memilih kandidat (klik) -> CSRT Tracker diinisialisasi pada bbox.
  3. TRACK        : CSRT memperbarui bbox tiap frame (tahan terhadap perubahan warna/cahaya
                    ringan karena memakai fitur tampilan, bukan hanya mask warna).
  4. ERROR        : galat posisi target terhadap TITIK BIDIK (aim point / crosshair), bukan
                    sekadar tengah frame. Titik bidik bisa digeser (boresight kamera).

process_frame(draw=False) tidak menggambar apa pun pada frame sehingga HUD dapat dirender
oleh antarmuka web; draw=True mempertahankan overlay OpenCV lama untuk mode jendela (--gui).
"""

import time
import threading
import urllib.request

import cv2 as cv
import numpy as np

try:
    import rospy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge, CvBridgeError
    HAS_ROS = True
except ImportError:
    HAS_ROS = False


# ======================================================================
# Sumber Kamera (Kamera ESP32-CAM, ROS Gazebo, atau Webcam)
# ======================================================================
class ROSImageSub:
    name = "ROS /camera/image_raw"

    def __init__(self, topic="/camera/image_raw"):
        self.name = f"ROS {topic}"
        self.bridge = CvBridge()
        self.frame = None
        self._seq = 0
        self._last_seq = 0
        self._stamp = 0.0
        self._lock = threading.Lock()
        self.sub = rospy.Subscriber(topic, Image, self._callback, queue_size=1)

    def _callback(self, data):
        try:
            frame = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError:
            return
        with self._lock:
            self.frame = frame
            self._seq += 1
            self._stamp = time.time()

    @property
    def connected(self):
        return self.frame is not None and (time.time() - self._stamp) < 2.0

    def read(self):
        with self._lock:
            if self.frame is None or self._seq == self._last_seq:
                return False, None
            self._last_seq = self._seq
            return True, self.frame.copy()

    def release(self):
        try:
            self.sub.unregister()
        except Exception:
            pass


class WebcamSource:
    def __init__(self, index=0):
        self.name = f"Webcam {index}"
        self.cap = cv.VideoCapture(index)
        self._ok_time = 0.0

    @property
    def connected(self):
        return self.cap.isOpened() and (time.time() - self._ok_time) < 2.0

    def read(self):
        ok, frame = self.cap.read()
        if ok:
            self._ok_time = time.time()
            return True, frame
        return False, None

    def release(self):
        self.cap.release()


class ESPCamReader:
    """
    Pembaca stream MJPEG ESP32-CAM berbasis thread latar belakang.
    - Thread terus menguras socket dan HANYA menyimpan frame terbaru (tidak ada antrean basi).
    - Reconnect otomatis jika stream putus/timeout.
    - read() tidak memblokir: (False, None) bila belum ada frame baru.
    """

    def __init__(self, url, timeout=3.0, retry_delay=1.5):
        self.url = url
        self.name = f"ESP32-CAM {url}"
        self.timeout = timeout
        self.retry_delay = retry_delay
        self.stream = None
        self._opened = False
        self._running = True
        self._paused = False
        self._pause_until = 0.0
        self._lock = threading.Lock()
        self._latest_jpg = None
        self._seq = 0
        self._last_seq = 0
        self._stamp = 0.0
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    @property
    def connected(self):
        return self._opened and (time.time() - self._stamp) < 2.0

    def _connect(self):
        try:
            req = urllib.request.Request(self.url, headers={'User-Agent': 'Mozilla/5.0'})
            self.stream = urllib.request.urlopen(req, timeout=self.timeout)
            self._opened = True
            print(f"[CAM_READER] Terhubung ke stream ESP32-CAM: {self.url}")
        except Exception as e:
            print(f"[CAM_READER] Gagal membuka stream ({self.url}): {e}")
            self.stream = None
            self._opened = False

    def _close_stream(self):
        if self.stream is not None:
            try:
                self.stream.close()
            except Exception:
                pass
        self.stream = None
        self._opened = False

    def set_paused(self, paused, duration=None):
        """Pause/resume koneksi MJPEG sementara (mis. agar port 80 ESP32-CAM bebas untuk OTA)."""
        self._paused = bool(paused)
        self._pause_until = (time.time() + float(duration)) if (paused and duration) else 0.0
        if self._paused:
            self._close_stream()
            print("[CAM_READER] Stream di-pause sementara untuk OTA...")
        else:
            print("[CAM_READER] Stream dilanjutkan kembali.")

    def _reader_loop(self):
        buf = bytearray()
        while self._running:
            if self._paused:
                if self._pause_until > 0.0 and time.time() >= self._pause_until:
                    self._paused = False
                    self._pause_until = 0.0
                    print("[CAM_READER] Pause OTA selesai, menyambung ulang stream...")
                else:
                    if self.stream is not None:
                        self._close_stream()
                    time.sleep(0.1)
                    continue
            if self.stream is None:
                self._connect()
                buf = bytearray()
                if self.stream is None:
                    time.sleep(self.retry_delay)
                continue
            try:
                chunk = self.stream.read1(4096) if hasattr(self.stream, 'read1') else self.stream.read(1024)
                if not chunk:
                    raise EOFError("Stream ditutup oleh ESP32-CAM")
                buf += chunk
                end = buf.rfind(b'\xff\xd9')
                if end != -1:
                    start = buf.rfind(b'\xff\xd8', 0, end)
                    if start != -1:
                        with self._lock:
                            self._latest_jpg = bytes(buf[start:end + 2])
                            self._seq += 1
                            self._stamp = time.time()
                    del buf[:end + 2]
                if len(buf) > 512 * 1024:
                    buf = bytearray()
            except Exception as e:
                if self._running:
                    print(f"[CAM_READER] Stream terputus ({e}), mencoba reconnect...")
                self._close_stream()

    def read(self):
        with self._lock:
            if self._latest_jpg is None or self._seq == self._last_seq:
                return False, None
            jpg = self._latest_jpg
            self._last_seq = self._seq
        frame = cv.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv.IMREAD_COLOR)
        if frame is None:
            return False, None
        return True, frame

    def release(self):
        self._running = False
        self._close_stream()


def open_source(kind, esp_ip="192.168.4.1", esp_url=None, ros_topic="/camera/image_raw", webcam_index=0):
    """Factory pembuat objek sumber kamera: kind in {'esp', 'sim', 'webcam'}."""
    if kind == "esp":
        return ESPCamReader(esp_url or f"http://{esp_ip}/stream")
    if kind == "sim":
        if not HAS_ROS:
            raise RuntimeError("Mode sim membutuhkan ROS (rospy/cv_bridge) tetapi tidak ditemukan.")
        return ROSImageSub(ros_topic)
    if kind == "webcam":
        return WebcamSource(webcam_index)
    raise ValueError(f"Sumber kamera tidak dikenal: {kind}")


# ======================================================================
# Vision Engine (Filter Warna HSV + Kontur + CSRT Tracker)
# ======================================================================
class VisionEngine:
    def __init__(self, deadzone=15, alpha=0.35, min_area=35):
        self.deadzone = deadzone
        self.alpha = alpha
        self.min_area = min_area

        # Preset HSV Color Ranges (R, G, B, Y) - Toleran terhadap warna pudar & objek kecil dari jauh
        self.color_presets = {
            "RED": {
                "lower1": np.array([0, 35, 35]),
                "upper1": np.array([10, 255, 255]),
                "lower2": np.array([165, 35, 35]),
                "upper2": np.array([180, 255, 255]),
                "color_bgr": (0, 0, 255)
            },
            "GREEN": {
                "lower1": np.array([35, 35, 35]),
                "upper1": np.array([85, 255, 255]),
                "lower2": None,
                "upper2": None,
                "color_bgr": (0, 255, 0)
            },
            "BLUE": {
                "lower1": np.array([92, 35, 35]),
                "upper1": np.array([132, 255, 255]),
                "lower2": None,
                "upper2": None,
                "color_bgr": (255, 100, 0)
            },
            "YELLOW": {
                "lower1": np.array([18, 50, 50]),
                "upper1": np.array([36, 255, 255]),
                "lower2": None,
                "upper2": None,
                "color_bgr": (0, 230, 255)
            }
        }

        self.default_presets = {k: {
            "lower1": v["lower1"].copy() if v["lower1"] is not None else None,
            "upper1": v["upper1"].copy() if v["upper1"] is not None else None,
            "lower2": v["lower2"].copy() if v["lower2"] is not None else None,
            "upper2": v["upper2"].copy() if v["upper2"] is not None else None,
            "color_bgr": v["color_bgr"]
        } for k, v in self.color_presets.items()}

        self.active_color = "RED"
        self.tracker = None
        self.tracking = False
        self.smooth_cx = None
        self.smooth_cy = None
        self.last_targets = []     # Kandidat kontur frame terakhir (untuk lock via klik)
        self._kernel = np.ones((3, 3), np.uint8)
        self._kernel_close = np.ones((3, 3), np.uint8)
        self._bad_color_frames = 0
        self._last_reinit_ts = 0.0
        # Optical flow ringan (phaseCorrelate pada strip atas 160x72) untuk koreksi yaw & deteksi selip/stuck
        self._prev_flow_gray = None
        self._flow_hann = cv.createHanningWindow((160, 72), cv.CV_32F)
        self.flow_dx = 0.0
        self.flow_dyaw_rad = 0.0
        self.flow_response = 0.0

        # ------------------------------------------------------------------
        # Estimasi Kecepatan & Arah Gerak Objek (Velocity & Trajectory Prediction)
        # ------------------------------------------------------------------
        self.last_cx = None
        self.last_cy = None
        self.last_t = None
        self.vel_x = 0.0          # pixel / second (kecepatan horizontal)
        self.vel_y = 0.0          # pixel / second (kecepatan vertikal)
        self.speed = 0.0          # total pixel / second
        self.pred_cx = None       # prediksi posisi X (misal 0.5 detik ke depan)
        self.pred_cy = None       # prediksi posisi Y (misal 0.5 detik ke depan)
        self.heading_deg = 0.0    # arah vektor gerak objek (derajat: 0=kanan, 90=bawah, 180=kiri, -90=atas)
        self.move_dir = "STILL"   # "LEFT", "RIGHT", "TOWARDS", "AWAY", "STILL"

    # ------------------------------------------------------------------
    # Konfigurasi
    # ------------------------------------------------------------------
    def set_color_mode(self, color_name):
        """Mengganti mode target warna aktif ('RED', 'GREEN', 'BLUE', 'YELLOW')."""
        color_name = color_name.upper()
        if color_name in self.color_presets:
            self.active_color = color_name
            self.reset_tracker()
            self.last_targets = []
            print(f"[VISION] Mode warna diubah ke: {self.active_color}")
            return True
        return False

    def get_hsv_ranges(self):
        """Mengembalikan dictionary range HSV seluruh preset (untuk Web HMI tuner)."""
        res = {}
        for c, p in self.color_presets.items():
            l1, u1 = p["lower1"], p["upper1"]
            res[c] = {
                "h_min": int(l1[0]), "s_min": int(l1[1]), "v_min": int(l1[2]),
                "h_max": int(u1[0]), "s_max": int(u1[1]), "v_max": int(u1[2])
            }
        return {"active": self.active_color, "ranges": res}

    def set_hsv_range(self, color_name, h_min, h_max, s_min, s_max, v_min, v_max):
        """Mengatur batas HSV warna aktif secara dinamis."""
        color_name = color_name.upper()
        if color_name not in self.color_presets:
            return False
        h_min = max(0, min(179, int(h_min)))
        h_max = max(0, min(179, int(h_max)))
        s_min = max(0, min(255, int(s_min)))
        s_max = max(0, min(255, int(s_max)))
        v_min = max(0, min(255, int(v_min)))
        v_max = max(0, min(255, int(v_max)))

        p = self.color_presets[color_name]
        p["lower1"] = np.array([h_min, s_min, v_min])
        p["upper1"] = np.array([h_max, s_max, v_max])
        return True

    def reset_hsv_presets(self):
        """Mereset seluruh preset warna kembali ke standar."""
        for k, v in self.default_presets.items():
            self.color_presets[k] = {
                "lower1": v["lower1"].copy() if v["lower1"] is not None else None,
                "upper1": v["upper1"].copy() if v["upper1"] is not None else None,
                "lower2": v["lower2"].copy() if v["lower2"] is not None else None,
                "upper2": v["upper2"].copy() if v["upper2"] is not None else None,
                "color_bgr": v["color_bgr"]
            }
        return True

    def create_tracker(self):
        """Membuat instance CSRT Tracker."""
        if hasattr(cv, "TrackerCSRT_create"):
            return cv.TrackerCSRT_create()
        if hasattr(cv, "legacy") and hasattr(cv.legacy, "TrackerCSRT_create"):
            return cv.legacy.TrackerCSRT_create()
        raise RuntimeError("CSRT Tracker tidak tersedia pada instalasi OpenCV ini.")

    def reset_tracker(self):
        """Mereset tracker kembali ke deteksi multi-target kontur."""
        self.tracker = None
        self.tracking = False
        self.smooth_cx = None
        self.smooth_cy = None
        self.last_cx = None
        self.last_cy = None
        self.last_t = None
        self.vel_x = 0.0
        self.vel_y = 0.0
        self.speed = 0.0
        self.pred_cx = None
        self.pred_cy = None
        self.heading_deg = 0.0
        self.move_dir = "STILL"
        self._bad_color_frames = 0
        self._last_reinit_ts = 0.0
        # Optical flow ringan (phaseCorrelate pada strip atas 160x72) untuk koreksi yaw & deteksi selip/stuck
        self._prev_flow_gray = None
        self._flow_hann = cv.createHanningWindow((160, 72), cv.CV_32F)
        self.flow_dx = 0.0
        self.flow_dyaw_rad = 0.0
        self.flow_response = 0.0

    # ------------------------------------------------------------------
    # Lock target
    # ------------------------------------------------------------------
    def lock_target_bbox(self, frame, bbox):
        """Lock target berdasarkan Bounding Box (x, y, w, h)."""
        h_f, w_f = frame.shape[:2]
        x, y, w, h = [int(v) for v in bbox]
        x = max(0, min(x, w_f - 1))
        y = max(0, min(y, h_f - 1))
        w = max(10, min(w, w_f - x))
        h = max(10, min(h, h_f - y))

        try:
            self.tracker = self.create_tracker()
            self.tracker.init(frame, (x, y, w, h))
            self.tracking = True
            cx = x + w / 2.0
            cy = y + h / 2.0
            self.smooth_cx = cx
            self.smooth_cy = cy
            self.last_cx = cx
            self.last_cy = cy
            self.last_t = time.time()
            self.vel_x = 0.0
            self.vel_y = 0.0
            self.speed = 0.0
            self.pred_cx = cx
            self.pred_cy = cy
            self.move_dir = "STILL"
            self._bad_color_frames = 0
            self._last_reinit_ts = time.time()
            print(f"[VISION] Target Bounding Box Locked: {(x, y, w, h)}")
            return True
        except Exception as e:
            print(f"[ERROR] Gagal menginisialisasi tracker: {e}")
            self.reset_tracker()
            return False

    def lock_at_point(self, frame, px, py, roi=28):
        """
        Lock target pada titik (px, py) piksel.
        1. Snap ke kontur warna yang mencakup klik (toleransi 15px).
        2. Jika klik sedikit meleset, snap ke kontur terdekat dalam radius 45px.
        3. Jika tidak ada kontur warna sama sekali, buat ROI ukuran kubus proporsional (50x50).
        """
        # 1. Hit test langsung dengan toleransi 15px
        for t in self.last_targets:
            x, y, w, h = t["bbox"]
            if (x - 15) <= px <= (x + w + 15) and (y - 15) <= py <= (y + h + 15):
                print(f"[VISION] Lock snap ke kontur Kubus #{t['id']} {t['bbox']}")
                return self.lock_target_bbox(frame, t["bbox"])

        # 2. Cari kontur terdekat dalam radius 45px
        best_t = None
        best_dist = 45.0
        for t in self.last_targets:
            cx, cy = t["center"]
            dist = float(np.hypot(px - cx, py - cy))
            if dist < best_dist:
                best_dist = dist
                best_t = t

        if best_t is not None:
            print(f"[VISION] Lock snap radius ke Kubus #{best_t['id']} {best_t['bbox']}")
            return self.lock_target_bbox(frame, best_t["bbox"])

        # 3. Fallback jika tidak ada kontur: buat ROI ukuran kubus (50x50 bukan 100x100)
        h_f, w_f = frame.shape[:2]
        roi_w = min(roi, w_f // 4)
        roi_h = min(roi, h_f // 4)
        return self.lock_target_bbox(frame, (px - roi_w // 2, py - roi_h // 2, roi_w, roi_h))

    # ------------------------------------------------------------------
    # Pemrosesan frame & Fusi Simultan
    # ------------------------------------------------------------------
    def _color_mask(self, frame):
        """
        Mask warna HSV adaptif untuk blok jauh (kecil & pudar) sekaligus blok dekat (menempel):
        1. Mask warna HSV + pembersihan ringan 3x3 (tidak menghapus blok kecil dari jauh).
        2. Pemotongan celah Canny HANYA diterapkan pada blob besar (>= 400 px^2) agar dua kubus
           yang menempel tetap terpisah tanpa menghapus kubus kecil di kejauhan.
        """
        preset = self.color_presets[self.active_color]
        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        mask = cv.inRange(hsv, preset["lower1"], preset["upper1"])
        if preset["lower2"] is not None and preset["upper2"] is not None:
            mask = cv.bitwise_or(mask, cv.inRange(hsv, preset["lower2"], preset["upper2"]))

        # Bersihkan noise titik tunggal tanpa menghapus blok kecil (6x6 - 12x12 px) dari jauh
        base_mask = cv.morphologyEx(mask, cv.MORPH_OPEN, self._kernel)
        base_mask = cv.morphologyEx(base_mask, cv.MORPH_CLOSE, self._kernel_close)

        # Pisahkan kontur kecil (jauh) vs besar (dekat / berpotensi 2 balok menempel)
        contours, _ = cv.findContours(base_mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        small_mask = np.zeros_like(base_mask)
        large_mask = np.zeros_like(base_mask)
        has_large = False
        for c in contours:
            area = cv.contourArea(c)
            if area < self.min_area:
                continue
            if area >= 400:
                cv.drawContours(large_mask, [c], -1, 255, -1)
                has_large = True
            else:
                cv.drawContours(small_mask, [c], -1, 255, -1)

        if not has_large:
            return small_mask

        # Canny edge split hanya pada kontur besar
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        masked_gray = cv.bitwise_and(gray, gray, mask=large_mask)
        blurred_gray = cv.GaussianBlur(masked_gray, (3, 3), 0)
        edges = cv.Canny(blurred_gray, 40, 120)
        edges_dilated = cv.dilate(edges, self._kernel, iterations=1)
        split_large = cv.bitwise_and(large_mask, cv.bitwise_not(edges_dilated))
        split_large = cv.morphologyEx(split_large, cv.MORPH_OPEN, self._kernel)

        return cv.bitwise_or(small_mask, split_large)

    def _compute_optical_flow(self, frame):
        """
        Optical flow ultra-ringan (<0.5 ms) berbasis cv.phaseCorrelate pada 60% bagian atas frame (160x72).
        Mengukur pergeseran latar belakang horizontal (flow_dx) untuk memverifikasi rotasi fisik robot
        dan mendeteksi selip / macet saat pivoting tanpa memerlukan IMU tambahan.
        """
        try:
            small = cv.resize(frame, (160, 120), interpolation=cv.INTER_AREA)
            gray = cv.cvtColor(small[:72, :], cv.COLOR_BGR2GRAY).astype(np.float32)
            if self._prev_flow_gray is None or self._prev_flow_gray.shape != gray.shape:
                self._prev_flow_gray = gray
                self.flow_dx = 0.0
                self.flow_dyaw_rad = 0.0
                self.flow_response = 0.0
                return 0.0, 0.0, 0.0
            (dx, _dy), resp = cv.phaseCorrelate(self._prev_flow_gray, gray, self._flow_hann)
            self._prev_flow_gray = gray
            if resp < 0.12 or abs(dx) > 45.0:
                dx = 0.0
            # Konversi piksel geser -> estimasi perubahan yaw radian (HFOV OV2640 ~60° ≈ 1.05 rad)
            dyaw = float(dx) * (1.05 / 160.0)
            self.flow_dx = round(float(dx), 2)
            self.flow_dyaw_rad = round(dyaw, 4)
            self.flow_response = round(float(resp), 2)
            return self.flow_dx, self.flow_dyaw_rad, self.flow_response
        except Exception:
            return 0.0, 0.0, 0.0

    def detect_base(self, frame, aim=None, color_name=None, cam_deg=90.0):
        """
        Mendeteksi Base tim dengan VERIFIKASI GANDA (Warna Aktif RGB + Kuning di sekitarnya):
        - Jika warna aktif RED/GREEN/BLUE dan terdeteksi warna YELLOW di sekeliling kontur ->
          terverifikasi sebagai BASE (base_yellow_verified=True), skor dinaikkan 2.5x!
        - Mengabaikan zona capit bawah-tengah saat kamera >= 40° agar kubus di gripper tidak dianggap Base.
        - Tetap punya fallback geometri lebar-mendatar bila warna kuning sedang kurang terang.
        """
        frame_h, frame_w = frame.shape[:2]
        aim_x, _ = (frame_w // 2, frame_h // 2) if aim is None else (int(aim[0]), int(aim[1]))
        cname = (color_name or self.active_color).upper()
        preset = self.color_presets.get(cname, self.color_presets[self.active_color])

        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        mask = cv.inRange(hsv, preset["lower1"], preset["upper1"])
        if preset["lower2"] is not None and preset["upper2"] is not None:
            mask = cv.bitwise_or(mask, cv.inRange(hsv, preset["lower2"], preset["upper2"]))

        # Mask warna KUNING untuk verifikasi ganda (RGB + YELLOW = Base)
        y_preset = self.color_presets.get("YELLOW")
        mask_yellow = None
        if cname in ("RED", "GREEN", "BLUE") and y_preset is not None:
            mask_yellow = cv.inRange(hsv, y_preset["lower1"], y_preset["upper1"])
            mask_yellow = cv.morphologyEx(mask_yellow, cv.MORPH_OPEN, self._kernel)

        # Mask out zona kubus yang sedang dipegang di dalam capit (bawah-tengah frame)
        if float(cam_deg) >= 40.0:
            y_cut = int(frame_h * 0.72)
            x_lo = int(frame_w * 0.24)
            x_hi = int(frame_w * 0.76)
            mask[y_cut:frame_h, x_lo:x_hi] = 0

        k_close = np.ones((7, 7), np.uint8)
        k_open = np.ones((5, 5), np.uint8)
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, k_close)
        mask = cv.morphologyEx(mask, cv.MORPH_OPEN, k_open)

        contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = 0.0
        for c in contours:
            area = cv.contourArea(c)
            if area < 300:
                continue
            x, y, w, h = cv.boundingRect(c)
            aspect = float(w) / float(max(1, h))

            # Cek keberadaan warna KUNING di sekeliling kontur RGB sebagai assist verifikasi Base
            yellow_verified = False
            if mask_yellow is not None:
                pad_x = max(24, int(w * 0.40))
                pad_y = max(20, int(h * 0.55))
                rx1, ry1 = max(0, x - pad_x), max(0, y - pad_y)
                rx2, ry2 = min(frame_w, x + w + pad_x), min(frame_h, y + h + pad_y)
                roi_y = mask_yellow[ry1:ry2, rx1:rx2]
                y_px = int(cv.countNonZero(roi_y))
                roi_area = max(1, (rx2 - rx1) * (ry2 - ry1))
                if y_px >= 60 or (float(y_px) / float(roi_area)) >= 0.018:
                    yellow_verified = True

            # Filter Base:
            # 1) Terverifikasi RGB + Kuning -> cukup lebar >= 18% frame & aspect >= 1.20 (tetap tolak kubus kecil)
            # 2) Fallback tanpa Kuning -> wajib lebar & mendatar ketat (aspect >= 1.75, w >= 26%, area >= 700)
            # 3) Sangat dekat (kamera <= 38°) -> hamparan >= 62% lebar frame
            is_yellow_base = (yellow_verified and aspect >= 1.20 and w >= (frame_w * 0.18) and (y + h) >= (frame_h * 0.25))
            is_wide_flat = (area >= 700 and aspect >= 1.75 and w >= (frame_w * 0.26) and (y + h) >= (frame_h * 0.30))
            is_close_floor_base = (float(cam_deg) <= 38.0 and w >= (frame_w * 0.62) and area >= 6500)
            if not (is_yellow_base or is_wide_flat or is_close_floor_base):
                continue

            score = area * min(aspect, 4.0) * (2.5 if yellow_verified else 1.0)
            if score > best_score:
                best_score = score
                best = (x, y, w, h, area, aspect, yellow_verified)

        if best is None:
            return {
                "base_found": False,
                "base_bbox": None,
                "base_cx": aim_x,
                "base_cy": frame_h // 2,
                "base_norm_x": 0.0,
                "base_area_ratio": 0.0,
                "base_aspect": 0.0,
                "base_yellow_verified": False,
            }

        x, y, w, h, area, aspect, yellow_verified = best
        cx = x + w / 2.0
        cy = y + h / 2.0
        err_x = cx - aim_x
        err_x_ctrl = 0.0 if abs(err_x) < self.deadzone else err_x
        norm_x = float(np.clip(err_x_ctrl / (frame_w / 2.0), -1.0, 1.0))
        area_ratio = float(w * h) / float(max(1, frame_w * frame_h))
        return {
            "base_found": True,
            "base_bbox": (x, y, w, h),
            "base_cx": round(cx, 1),
            "base_cy": round(cy, 1),
            "base_norm_x": round(norm_x, 3),
            "base_area_ratio": round(area_ratio, 4),
            "base_aspect": round(aspect, 2),
            "base_yellow_verified": bool(yellow_verified),
        }

    def process_frame(self, frame, manual_mode=False, aim=None, draw=True, find_base=False, cam_deg=90.0):
        """
        Memproses frame gambar.
        Param:
            aim  : (x, y) titik bidik dalam piksel; default tengah frame.
            draw : True -> gambar overlay OpenCV pada frame; False -> frame tidak diubah.
        Returns:
            frame (beranotasi bila draw=True), result_data (dict telemetri vision)
        """
        if frame is None:
            return None, {}

        frame_h, frame_w = frame.shape[:2]
        aim_x, aim_y = (frame_w // 2, frame_h // 2) if aim is None else (int(aim[0]), int(aim[1]))
        preset = self.color_presets[self.active_color]
        color_bgr = preset["color_bgr"]

        flow_dx, flow_dyaw, flow_resp = self._compute_optical_flow(frame)
        result_data = {
            "tracking": False,
            "lost": False,
            "error_x": 0.0,
            "error_y": 0.0,
            "norm_x": 0.0,
            "target_cx": aim_x,
            "target_cy": aim_y,
            "target_area": 0,
            "bbox": None,
            "active_color": self.active_color,
            "frame_w": frame_w,
            "frame_h": frame_h,
            "aim": (aim_x, aim_y),
            "detected_targets": [],
            "base_found": False,
            "base_bbox": None,
            "base_cx": aim_x,
            "base_cy": aim_y,
            "base_norm_x": 0.0,
            "base_area_ratio": 0.0,
            "base_aspect": 0.0,
            "base_yellow_verified": False,
            "flow_dx": flow_dx,
            "flow_dyaw_rad": flow_dyaw,
            "flow_response": flow_resp,
        }

        if draw:
            cv.drawMarker(frame, (aim_x, aim_y), (255, 255, 255), cv.MARKER_CROSS, 20, 1)

        # 0. MODE DETEKSI BASE MENDATAR (saat pulang membawa kubus)
        if find_base:
            binfo = self.detect_base(frame, aim=(aim_x, aim_y), cam_deg=cam_deg)
            result_data.update(binfo)
            if draw and binfo["base_found"] and binfo["base_bbox"]:
                bx, by, bw, bh = binfo["base_bbox"]
                cv.rectangle(frame, (bx, by), (bx + bw, by + bh), (255, 255, 0), 2)
                cv.putText(frame, f"BASE {self.active_color} ({binfo['base_aspect']}x)", (bx, max(16, by - 6)),
                           cv.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
            return frame, result_data

        # 1. TRACKING MODE (HYBRID COLOR-GUIDED CSRT)
        # Memverifikasi & menyinkronkan bbox CSRT dengan mask warna HSV aktif agar:
        # - Bbox tidak mengecil saat mendekat
        # - Tracker tidak melenceng ke objek/latar dengan warna yang salah
        # - Jika CSRT gagal karena kubus polos membesar cepat, otomatis recover via kontur HSV
        if self.tracking and self.tracker is not None:
            success, bbox = self.tracker.update(frame)
            x, y, w, h = [int(v) for v in bbox] if success else (0, 0, 0, 0)
            valid = success and (w > 4 and h > 4 and (x + w) > 4 and (y + h) > 4)

            now_trk = time.time()
            color_mask = self._color_mask(frame)
            contours, _ = cv.findContours(color_mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

            # Jika CSRT gagal/hilang tapi kontur warna aktif masih ada di dekat posisi terakhir -> recover mulus!
            if not valid and self.last_cx is not None and self.last_cy is not None:
                best_rec = None
                best_rec_dist = 70.0
                for c in contours:
                    if cv.contourArea(c) < self.min_area:
                        continue
                    cx_b, cy_b, cw_b, ch_b = cv.boundingRect(c)
                    bcx = cx_b + cw_b / 2.0
                    bcy = cy_b + ch_b / 2.0
                    dist = float(np.hypot(bcx - self.last_cx, bcy - self.last_cy))
                    if dist < best_rec_dist:
                        best_rec_dist = dist
                        best_rec = (cx_b, cy_b, cw_b, ch_b)
                if best_rec is not None:
                    x, y, w, h = best_rec
                    valid = True
                    self._bad_color_frames = 0
                    try:
                        new_trk = self.create_tracker()
                        new_trk.init(frame, (x, y, w, h))
                        self.tracker = new_trk
                        self._last_reinit_ts = now_trk
                    except Exception:
                        pass

            if valid:
                x1 = max(0, min(x, frame_w - 1))
                y1 = max(0, min(y, frame_h - 1))
                x2 = max(x1 + 1, min(x + w, frame_w))
                y2 = max(y1 + 1, min(y + h, frame_h))
                roi_area = max(1, (x2 - x1) * (y2 - y1))
                color_ratio = float(cv.countNonZero(color_mask[y1:y2, x1:x2])) / float(roi_area)

                # Cari kontur warna aktif yang beririsan / sangat dekat dengan bbox CSRT
                csrt_cx = x + w / 2.0
                csrt_cy = y + h / 2.0
                margin = 18
                best_box = None
                best_score = 1e9
                for c in contours:
                    if cv.contourArea(c) < self.min_area:
                        continue
                    cx_b, cy_b, cw_b, ch_b = cv.boundingRect(c)
                    overlaps = not (
                        (cx_b + cw_b) < (x - margin) or cx_b > (x + w + margin) or
                        (cy_b + ch_b) < (y - margin) or cy_b > (y + h + margin)
                    )
                    bcx = cx_b + cw_b / 2.0
                    bcy = cy_b + ch_b / 2.0
                    dist = float(np.hypot(bcx - csrt_cx, bcy - csrt_cy))
                    if overlaps or dist <= max(36.0, max(w, h) * 0.9):
                        if dist < best_score:
                            best_score = dist
                            best_box = (cx_b, cy_b, cw_b, ch_b)

                if best_box is not None:
                    self._bad_color_frames = 0
                    bx_c, by_c, bw_c, bh_c = best_box
                    csrt_area = max(1, w * h)
                    hsv_area = max(1, bw_c * bh_c)
                    # Sinkronkan ukuran & pusat bbox ke kontur HSV asli agar tidak mengecil
                    x, y, w, h = bx_c, by_c, bw_c, bh_c
                    area_mismatch = (csrt_area < 0.62 * hsv_area) or (csrt_area > 1.75 * hsv_area)
                    center_drift = best_score > max(12.0, 0.25 * max(bw_c, bh_c))
                    if (area_mismatch or center_drift) and (now_trk - self._last_reinit_ts) >= 0.45:
                        try:
                            new_trk = self.create_tracker()
                            new_trk.init(frame, (x, y, w, h))
                            self.tracker = new_trk
                            self._last_reinit_ts = now_trk
                        except Exception:
                            pass
                elif color_ratio < 0.08:
                    self._bad_color_frames += 1
                    if self._bad_color_frames >= 4:
                        print(f"[VISION] Drift warna terdeteksi (ratio={color_ratio:.2f}) -> reset tracker & re-search")
                        self.reset_tracker()
                        result_data["lost"] = True
                        valid = False
                else:
                    self._bad_color_frames = 0

            if valid:
                raw_cx = max(0, min(x + w / 2.0, float(frame_w)))
                raw_cy = max(0, min(y + h / 2.0, float(frame_h)))

                if self.smooth_cx is None:
                    self.smooth_cx = raw_cx
                if self.smooth_cy is None:
                    self.smooth_cy = raw_cy

                # Exponential Moving Average (EMA) Smoothing
                self.smooth_cx = self.alpha * raw_cx + (1.0 - self.alpha) * self.smooth_cx
                self.smooth_cy = self.alpha * raw_cy + (1.0 - self.alpha) * self.smooth_cy

                # --- ESTIMASI KECEPATAN & ARAH GERAK OBJEK (VELOCITY & TRAJECTORY) ---
                now = time.time()
                if self.last_cx is not None and self.last_t is not None:
                    dt = max(1e-3, now - self.last_t)
                    inst_vx = (self.smooth_cx - self.last_cx) / dt
                    inst_vy = (self.smooth_cy - self.last_cy) / dt
                    self.vel_x = 0.3 * inst_vx + 0.7 * self.vel_x
                    self.vel_y = 0.3 * inst_vy + 0.7 * self.vel_y
                else:
                    self.vel_x = 0.0
                    self.vel_y = 0.0

                self.last_cx = self.smooth_cx
                self.last_cy = self.smooth_cy
                self.last_t = now
                self.speed = float(np.hypot(self.vel_x, self.vel_y))

                lookahead = 0.4
                self.pred_cx = float(np.clip(self.smooth_cx + self.vel_x * lookahead, 0, frame_w))
                self.pred_cy = float(np.clip(self.smooth_cy + self.vel_y * lookahead, 0, frame_h))

                if self.speed > 18.0:
                    self.heading_deg = float(np.degrees(np.arctan2(self.vel_y, self.vel_x)))
                    if abs(self.vel_x) > abs(self.vel_y) * 1.2:
                        self.move_dir = "RIGHT" if self.vel_x > 0 else "LEFT"
                    elif abs(self.vel_y) > abs(self.vel_x) * 1.2:
                        self.move_dir = "TOWARDS" if self.vel_y > 0 else "AWAY"
                    else:
                        horiz = "RIGHT" if self.vel_x > 0 else "LEFT"
                        vert = "TOWARDS" if self.vel_y > 0 else "AWAY"
                        self.move_dir = f"{vert}-{horiz}"
                else:
                    self.move_dir = "STILL"

                error_x = self.smooth_cx - aim_x
                error_y = self.smooth_cy - aim_y
                error_x_ctrl = 0.0 if abs(error_x) < self.deadzone else error_x
                norm_x = float(np.clip(error_x_ctrl / (frame_w / 2.0), -1.0, 1.0))

                result_data.update({
                    "tracking": True,
                    "error_x": error_x_ctrl,
                    "error_y": error_y,
                    "norm_x": norm_x,
                    "target_cx": self.smooth_cx,
                    "target_cy": self.smooth_cy,
                    "target_area": w * h,
                    "bbox": (x, y, w, h),
                    "vel_x": round(self.vel_x, 1),
                    "vel_y": round(self.vel_y, 1),
                    "speed": round(self.speed, 1),
                    "heading_deg": round(self.heading_deg, 1),
                    "move_dir": self.move_dir,
                    "pred_target": [round(self.pred_cx, 1), round(self.pred_cy, 1)],
                })

                if draw:
                    cv.rectangle(frame, (x, y), (x + w, y + h), color_bgr, 2)
                    cv.circle(frame, (int(self.smooth_cx), int(self.smooth_cy)), 6, (0, 0, 255), -1)
                    cv.line(frame, (aim_x, aim_y), (int(self.smooth_cx), int(self.smooth_cy)), (0, 255, 0), 2)
                    if self.speed > 18.0:
                        cv.arrowedLine(frame, (int(self.smooth_cx), int(self.smooth_cy)),
                                       (int(self.pred_cx), int(self.pred_cy)), (0, 255, 255), 2, tipLength=0.25)
                    cv.putText(frame, f"MODE: VISION AUTO NAV ({self.active_color})", (20, 35),
                               cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                    cv.putText(frame, f"ErrX: {error_x_ctrl:.1f} | Speed: {self.speed:.0f}px/s | Dir: {self.move_dir}", (20, 65),
                               cv.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
            else:
                result_data["lost"] = True
                if draw:
                    cv.putText(frame, "TARGET LOST! (Tekan 'R' untuk Reset)", (20, 35),
                               cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
                self.reset_tracker()

        # 2. DETEKSI KONTOUR (UNLOCKED)
        else:
            mask = self._color_mask(frame)
            contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
            detected_targets = []

            # Deteksi Base secara paralel dulu agar kontur Base (termasuk RGB+Kuning)
            # benar-benar dipisahkan dari kandidat Kubus #1, #2, #3...
            binfo = self.detect_base(frame, aim=(aim_x, aim_y), cam_deg=cam_deg)
            result_data.update(binfo)
            bb_base = binfo.get("base_bbox") if binfo.get("base_found") else None

            for c in contours:
                area = cv.contourArea(c)
                if area < self.min_area:
                    continue
                x, y, w, h = cv.boundingRect(c)
                aspect = float(w) / float(max(1, h))
                # Pisahkan Base mendatar (lebar & pipih) atau kontur yang sudah terverifikasi sebagai BASE
                if aspect >= 1.85 and w >= (frame_w * 0.26) and area >= 700:
                    continue
                if bb_base is not None:
                    bx, by, bw, bh = bb_base
                    cx_c, cy_c = x + w * 0.5, y + h * 0.5
                    if (bx - 6) <= cx_c <= (bx + bw + 6) and (by - 6) <= cy_c <= (by + bh + 6):
                        continue
                M = cv.moments(c)
                cx_t = int(M["m10"] / M["m00"]) if M["m00"] != 0 else x + w // 2
                cy_t = int(M["m01"] / M["m00"]) if M["m00"] != 0 else y + h // 2
                detected_targets.append({
                    "id": len(detected_targets) + 1,
                    "bbox": (x, y, w, h),
                    "center": (cx_t, cy_t),
                    "area": area
                })

            # Urutkan: Balok paling dekat (posisi vertikal / dasar kotak paling bawah di POV)
            # didahulukan. Jika jarak mirip, pilih area terbesar.
            detected_targets.sort(key=lambda t: (t["bbox"][1] + t["bbox"][3], t["area"]), reverse=True)
            detected_targets = detected_targets[:8]
            for i, t in enumerate(detected_targets):
                t["id"] = i + 1

            self.last_targets = detected_targets
            result_data["detected_targets"] = detected_targets

            if draw:
                for t in detected_targets:
                    x, y, w, h = t["bbox"]
                    cx_t, cy_t = t["center"]
                    cv.rectangle(frame, (x, y), (x + w, y + h), color_bgr, 2)
                    cv.circle(frame, (cx_t, cy_t), 4, (0, 255, 255), -1)
                    cv.putText(frame, f"Kubus #{t['id']} [{self.active_color}]", (x, max(20, y - 8)),
                               cv.FONT_HERSHEY_SIMPLEX, 0.5, color_bgr, 2)
                if manual_mode:
                    cv.putText(frame, f"MODE: MANUAL - Found ({len(detected_targets)})", (20, 35),
                               cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
                    cv.putText(frame, f"WARNA TERPILIH: {self.active_color} (Tekan 1:Red, 2:Green, 3:Blue, 'M':Auto)", (20, 65),
                               cv.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                else:
                    cv.putText(frame, f"MODE: AUDIT VISION [{self.active_color}] - Found ({len(detected_targets)})", (20, 35),
                               cv.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
                    cv.putText(frame, "Klik Target atau Tekan '1':Red '2':Green '3':Blue 'M':Manual", (20, 65),
                               cv.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return frame, result_data
