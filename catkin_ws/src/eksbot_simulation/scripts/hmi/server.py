#!/usr/bin/env python3
"""
Eksbot2 HMI Web Server (hmi/server.py)
--------------------------------------
Server HTTP berbasis library standar Python (tanpa Flask) untuk HMI pilot di browser laptop.

Endpoint:
  GET  /               -> halaman HMI (index.html)
  GET  /stream.mjpg    -> video MJPEG (frame kamera BERSIH; HUD digambar di browser)
  GET  /api/state      -> telemetri JSON (dipolling browser ~10 Hz)
  GET  /api/hsv        -> range threshold warna HSV untuk kalibrasi
  GET  /api/pid        -> parameter PID tracking & auto-tilt kamera
  GET  /api/health     -> status singkat untuk diagnosa developer
  POST /api/keys       -> {"codes": ["KeyW", ...]} tombol gerak yang ditahan (heartbeat)
  POST /api/action     -> {"name": "...", "value": ...}
  POST /api/lock       -> {"x": 0..1, "y": 0..1} klik target pada video
  POST /api/crosshair  -> {"style","color","size","gap","thickness","dx","dy","visible"}
  POST /api/hsv        -> set batas threshold HSV real-time tanpa restart
  POST /api/pid        -> set parameter PID real-time tanpa restart
"""

import json
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2 as cv

WEB_DIR = os.path.dirname(os.path.abspath(__file__))


class FrameHub:
    """Menyimpan JPEG terbaru dan membangunkan klien stream saat ada frame baru."""

    def __init__(self, quality=80):
        self.quality = quality
        self._cond = threading.Condition()
        self._jpg = None
        self._seq = 0

    def publish(self, frame):
        ok, buf = cv.imencode(".jpg", frame, [cv.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        with self._cond:
            self._jpg = buf.tobytes()
            self._seq += 1
            self._cond.notify_all()

    def wait_next(self, last_seq, timeout=1.0):
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            return self._seq, self._jpg


RECORDINGS_DIR = os.path.join(WEB_DIR, "recordings")


class VideoRecorder:
    """Perekam video sisi server (OpenCV VideoWriter) untuk flight recording tanpa membebani browser."""

    def __init__(self, record_dir=RECORDINGS_DIR):
        self.record_dir = record_dir
        os.makedirs(self.record_dir, exist_ok=True)
        self.is_recording = False
        self.writer = None
        self.filename = None
        self.filepath = None
        self.start_time = 0.0
        self.frames_written = 0
        self.frame_size = None
        self._lock = threading.Lock()

    def start(self, frame_size=(320, 240), fps=20.0):
        with self._lock:
            if self.is_recording:
                return self.filename
            ts = time.strftime("%Y%m%d_%H%M%S")
            self.filename = f"eksbot2_flight_{ts}.mp4"
            self.filepath = os.path.join(self.record_dir, self.filename)
            self.frame_size = frame_size
            fourcc = cv.VideoWriter_fourcc(*"mp4v")
            self.writer = cv.VideoWriter(self.filepath, fourcc, float(fps), frame_size)
            self.start_time = time.time()
            self.frames_written = 0
            self.is_recording = True
            print(f"[RECORDER] Mulai merekam video: {self.filepath} ({frame_size[0]}x{frame_size[1]} @ {fps:.1f}fps)")
            return self.filename

    def _draw_cv_overlay(self, img, t, sx, sy):
        """Gambar seluruh overlay ComVi & HUD ke frame rekaman agar hasil analisis lengkap."""
        H, W = img.shape[:2]
        tcol_map = {"RED": (90, 90, 255), "GREEN": (100, 217, 76), "BLUE": (255, 168, 74), "YELLOW": (0, 215, 255)}
        xcol_map = {"lime": (0, 252, 124), "red": (64, 64, 255), "cyan": (255, 229, 0),
                    "yellow": (0, 230, 255), "white": (255, 255, 255), "black": (0, 0, 0)}
        col_name = str(t.get("color", "RED"))
        tc = tcol_map.get(col_name, (255, 255, 255))

        def draw_lbl(txt, x, y, color=(255, 255, 255), align="left"):
            font = cv.FONT_HERSHEY_SIMPLEX
            scale = 0.44
            (tw, th), _ = cv.getTextSize(txt, font, scale, 1)
            lx = int(x - tw - 8) if align == "right" else (int(x - (tw + 8) // 2) if align == "center" else int(x))
            lx = max(2, min(lx, W - tw - 10))
            ly = max(2, min(int(y), H - th - 8))
            cv.rectangle(img, (lx, ly), (lx + tw + 8, ly + th + 6), (0, 0, 0), -1)
            cv.putText(img, txt, (lx + 4, ly + th + 2), font, scale, color, 1, cv.LINE_AA)

        aim = t.get("aim", [160, 120])
        ax, ay = int(round(aim[0] * sx)), int(round(aim[1] * sy))

        # 1. Kandidat warna (saat belum lock)
        if not t.get("tracking"):
            for tg in t.get("targets", []):
                bx, by, bw, bh = tg["bbox"]
                p1 = (int(bx * sx), int(by * sy))
                p2 = (int((bx + bw) * sx), int((by + bh) * sy))
                cv.rectangle(img, p1, p2, tc, 1)
                draw_lbl(f"#{tg['id']}", p1[0], max(4, p1[1] - 18), tc)

        # 2. Target Base mendatar (saat RETURN_BASE / AT_BASE)
        if t.get("base_found") and t.get("base_bbox"):
            bx, by, bw, bh = t["base_bbox"]
            p1 = (int(bx * sx), int(by * sy))
            p2 = (int((bx + bw) * sx), int((by + bh) * sy))
            cv.rectangle(img, p1, p2, (255, 255, 0), 2)
            draw_lbl(f"BASE {col_name} ({t.get('base_aspect', 0):.1f}x)", p1[0], max(4, p1[1] - 18), (255, 255, 0))

        # 3. Target terkunci (bracket merah + garis aim + vektor gerak)
        if t.get("tracking") and t.get("bbox"):
            bx, by, bw, bh = t["bbox"]
            x1, y1 = int(bx * sx), int(by * sy)
            x2, y2 = int((bx + bw) * sx), int((by + bh) * sy)
            ln = max(8, min(20, (x2 - x1) // 3))
            red = (59, 59, 255)
            for cx_k, cy_k, dx_k, dy_k in ((x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)):
                cv.line(img, (cx_k, cy_k), (cx_k + dx_k * ln, cy_k), red, 2)
                cv.line(img, (cx_k, cy_k), (cx_k, cy_k + dy_k * ln), red, 2)
            tcx, tcy = t.get("target_center", [160, 120])
            tx, ty = int(tcx * sx), int(tcy * sy)
            cv.line(img, (ax, ay), (tx, ty), (80, 80, 255), 1, cv.LINE_AA)
            cv.circle(img, (tx, ty), 4, red, -1)
            if float(t.get("obj_speed", 0)) > 18 and t.get("pred_target"):
                px, py = int(t["pred_target"][0] * sx), int(t["pred_target"][1] * sy)
                cv.arrowedLine(img, (tx, ty), (px, py), (0, 204, 255), 2, tipLength=0.25)
            draw_lbl(f"LOCK {col_name} A:{t.get('area', 0)}", x1, max(4, y1 - 18), (107, 107, 255))

        # 4. Crosshair
        xh = t.get("crosshair") or {}
        if xh.get("visible", True):
            xc = xcol_map.get(xh.get("color", "lime"), (0, 252, 124))
            sz = int(round(xh.get("size", 24) * sx))
            gp = int(round(xh.get("gap", 6) * sx)) if xh.get("style") == "gapcross" else 0
            th = max(1, int(xh.get("thickness", 2)))
            st = xh.get("style", "cross")
            if st == "circle":
                cv.circle(img, (ax, ay), sz, xc, th, cv.LINE_AA)
                cv.circle(img, (ax, ay), max(2, th), xc, -1)
            elif st == "dot":
                cv.circle(img, (ax, ay), max(3, th * 2), xc, -1)
            else:
                cv.line(img, (ax - sz, ay), (ax - gp, ay), xc, th)
                cv.line(img, (ax + gp, ay), (ax + sz, ay), xc, th)
                cv.line(img, (ax, ay - sz), (ax, ay - gp), xc, th)
                cv.line(img, (ax, ay + gp), (ax, ay + sz), xc, th)

        # 5. HUD Header & Footer (status, PID, aktuator, odometri)
        mode = t.get("mode", "MANUAL")
        phase = t.get("phase", "IDLE")
        fps = float(t.get("fps", 0.0))
        bv = float(t.get("battery_v", 12.0))
        bp = int(t.get("battery_pct", 95))
        draw_lbl(f"{mode} | {phase} | {col_name}", 6, 6, (0, 204, 255) if mode == "AUTO" else (255, 211, 159))
        draw_lbl(f"{fps:.1f} FPS | {bv:.1f}V ({bp}%)", W - 6, 6, (100, 217, 76), "right")

        grip_v = int(t.get("grip", 0))
        grip_s = "JEPIT" if grip_v > 45 else "BUKA"
        lift_v = int(t.get("lift", 91))
        lift_s = "JOG+" if lift_v == 180 else ("JOG-" if lift_v == 179 else ("HOLD" if lift_v == 91 else ("UP" if lift_v > 45 else "DN")))
        pid_t = t.get("pid_terms") or [0, 0, 0, 0]
        line1 = f"LIN {t.get('lin', 0):.2f}  ANG {t.get('ang', 0):.2f}  CAM {t.get('cam', 90)}deg  GRIP {grip_s}  LIFT {lift_s}"
        line2 = (f"ERR {t.get('err_x', 0):.0f}px  PID {pid_t[0]:.2f}/{pid_t[1]:.2f}/{pid_t[2]:.2f}  "
                 f"ODOM ({t.get('odom_x', 0):.2f},{t.get('odom_y', 0):.2f}m {t.get('odom_deg', 0):.0f}deg)  {time.strftime('%H:%M:%S')}")
        draw_lbl(line1, 6, H - 40, (255, 255, 255))
        draw_lbl(line2, 6, H - 20, (0, 255, 255))

    def write(self, frame, telemetry=None):
        with self._lock:
            if not self.is_recording:
                return
            h, w = frame.shape[:2]
            # Upscale 2x (320x240 -> 640x480) agar teks & overlay CV tajam pada rekaman MP4
            scale = 2 if w <= 360 else 1
            out_w, out_h = w * scale, h * scale
            if self.writer is None or (out_w, out_h) != self.frame_size:
                if self.writer:
                    self.writer.release()
                self.frame_size = (out_w, out_h)
                fourcc = cv.VideoWriter_fourcc(*"mp4v")
                self.writer = cv.VideoWriter(self.filepath, fourcc, 20.0, (out_w, out_h))

            frame_to_write = cv.resize(frame, (out_w, out_h), interpolation=cv.INTER_LINEAR) if scale > 1 else frame.copy()
            if telemetry:
                self._draw_cv_overlay(frame_to_write, telemetry, float(out_w) / float(w), float(out_h) / float(h))

            self.writer.write(frame_to_write)
            self.frames_written += 1

    @staticmethod
    def convert_to_h264(filepath):
        """Konversi pasca-rekam MP4 ke H.264 (yuv420p + faststart) agar bisa langsung dikirim di WA & preview Google Drive."""
        ffmpeg_bin = shutil.which("ffmpeg")
        if not ffmpeg_bin or not filepath or not os.path.isfile(filepath):
            return False
        tmp_path = f"{filepath}.h264.mp4"
        try:
            res = subprocess.run(
                [
                    ffmpeg_bin, "-y", "-i", filepath,
                    "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    "-an", tmp_path,
                ],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=90,
            )
            if res.returncode == 0 and os.path.isfile(tmp_path) and os.path.getsize(tmp_path) > 1000:
                os.replace(tmp_path, filepath)
                return True
        except Exception:
            pass
        if os.path.isfile(tmp_path):
            try:
                os.remove(tmp_path)
            except OSError:
                pass
        return False

    def stop(self):
        with self._lock:
            if not self.is_recording:
                return None
            self.is_recording = False
            if self.writer:
                self.writer.release()
                self.writer = None
            dur = round(time.time() - self.start_time, 1)
            ok_h264 = self.convert_to_h264(self.filepath)
            tag = " [H.264/WA+Drive OK]" if ok_h264 else ""
            print(f"[RECORDER] Selesai merekam: {self.filename} ({self.frames_written} frame, {dur}s){tag}")
            return {
                "filename": self.filename,
                "filepath": self.filepath,
                "duration_s": dur,
                "frames": self.frames_written,
                "h264": ok_h264,
            }


class HMIServer:
    def __init__(self, controller, cam=None, host="0.0.0.0", port=8000, max_port_tries=10):
        self.controller = controller
        self.cam = cam
        self.hub = FrameHub()
        self.recorder = VideoRecorder(RECORDINGS_DIR)
        self.started = time.time()
        self.httpd = None
        self.port = None

        handler = self._make_handler()
        last_err = None
        for p in range(port, port + max_port_tries):
            try:
                self.httpd = ThreadingHTTPServer((host, p), handler)
                self.httpd.daemon_threads = True
                self.port = p
                break
            except OSError as e:
                last_err = e
        if self.httpd is None:
            raise RuntimeError(f"Tidak ada port kosong {port}-{port + max_port_tries - 1}: {last_err}")

        self._thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self.recorder.stop()
        if self.httpd:
            self.httpd.shutdown()
            self.httpd.server_close()

    def publish(self, frame, telemetry=None):
        self.hub.publish(frame)
        if self.recorder.is_recording:
            self.recorder.write(frame, telemetry)

    def urls(self):
        urls = [f"http://localhost:{self.port}"]
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.connect(("192.168.4.1", 80))
            except Exception:
                s.connect(("192.168.4.10", 80))
            ip = s.getsockname()[0]
            s.close()
            if not ip.startswith("127."):
                urls.append(f"http://{ip}:{self.port}")
        except Exception:
            pass
        return urls

    # ------------------------------------------------------------------
    def _make_handler(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt, *args):
                pass   # Jangan banjiri terminal pilot

            # ---------------- helpers ----------------
            def _send(self, code, body, ctype="application/json"):
                if isinstance(body, (dict, list)):
                    body = json.dumps(body).encode()
                elif isinstance(body, str):
                    body = body.encode()
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _json_body(self):
                n = int(self.headers.get("Content-Length") or 0)
                if n <= 0 or n > 65536:
                    return {}
                try:
                    return json.loads(self.rfile.read(n) or b"{}")
                except Exception:
                    return {}

            # ---------------- GET ----------------
            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    return self._static("index.html", "text/html; charset=utf-8")
                if path == "/stream.mjpg":
                    return self._stream()
                if path == "/api/state":
                    return self._send(200, server.controller.telemetry())
                if path == "/api/hsv":
                    if hasattr(server.controller, "vision") and server.controller.vision:
                        return self._send(200, server.controller.vision.get_hsv_ranges())
                    return self._send(200, {"active": "RED", "ranges": {}})
                if path == "/api/pid":
                    return self._send(200, server.controller.get_pid())
                if path == "/api/motor_trim":
                    return self._send(200, server.controller.get_motor_trim())
                if path == "/api/fw_versions":
                    def _fetch_ver(url):
                        try:
                            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                            with opener.open(url, timeout=1.2) as r:
                                d = json.loads(r.read().decode("utf-8", errors="ignore"))
                                fw = str(d.get("fw", "")).strip()
                                bld = str(d.get("build", "")).strip()
                                return f"{fw} ({bld})" if bld else (fw or "OK")
                        except Exception:
                            return None

                    cam_v = _fetch_ver("http://192.168.4.1/version")
                    ctrl_v = _fetch_ver("http://192.168.4.10/version")
                    robot = getattr(server.controller, "robot", None)
                    if robot is not None:
                        if cam_v:
                            robot.fw_cam = cam_v
                        if ctrl_v:
                            robot.fw_ctrl = ctrl_v
                        elif getattr(robot, "fw_ctrl", "-") not in ("-", ""):
                            ctrl_v = robot.fw_ctrl
                    return self._send(200, {
                        "cam": cam_v or (getattr(robot, "fw_cam", "-") if robot else "-"),
                        "control": ctrl_v or "-",
                    })
                if path == "/api/ota_info":
                    return self._send(200, {
                        "targets": [
                            {
                                "id": "esp32_cam",
                                "name": "ESP32-CAM",
                                "role": "Kamera & AP Utama",
                                "ip": "192.168.4.1",
                                "port": 80,
                                "update_url": "http://192.168.4.1/update",
                                "stream_url": "http://192.168.4.1/stream"
                            },
                            {
                                "id": "esp32_control",
                                "name": "ESP32-Control",
                                "role": "Sistem Motor & Nano Aktuator",
                                "ip": "192.168.4.10",
                                "port": 80,
                                "update_url": "http://192.168.4.10/update",
                                "status_url": "http://192.168.4.10/"
                            }
                        ]
                    })
                if path.startswith("/recordings/"):
                    fname = os.path.basename(path)
                    fpath = os.path.join(RECORDINGS_DIR, fname)
                    if os.path.isfile(fpath):
                        return self._send_file(fpath, "video/mp4", fname)
                    return self._send(404, {"error": "file not found"})
                if path == "/api/record/status":
                    return self._send(200, {
                        "recording": server.recorder.is_recording,
                        "file": server.recorder.filename,
                        "duration_s": round(time.time() - server.recorder.start_time, 1) if server.recorder.is_recording else 0.0,
                        "frames": server.recorder.frames_written,
                    })
                if path == "/api/health":
                    t = server.controller.telemetry()
                    return self._send(200, {
                        "uptime_s": round(time.time() - server.started, 1),
                        "link": t["link"], "source": t["source"], "fps": t["fps"],
                        "mode": t["mode"], "phase": t["phase"],
                    })
                self._send(404, {"error": "not found"})

            def _send_file(self, filepath, ctype, download_name=None):
                try:
                    size = os.path.getsize(filepath)
                    self.send_response(200)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Content-Length", str(size))
                    self.send_header("Access-Control-Allow-Origin", "*")
                    if download_name:
                        self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with open(filepath, "rb") as f:
                        while True:
                            chunk = f.read(65536)
                            if not chunk:
                                break
                            self.wfile.write(chunk)
                except Exception:
                    pass

            def _static(self, name, ctype):
                try:
                    with open(os.path.join(WEB_DIR, name), "rb") as f:
                        data = f.read()
                except OSError:
                    return self._send(500, f"File HMI {name} tidak ditemukan di {WEB_DIR}", "text/plain")
                self._send(200, data, ctype)

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                seq = -1
                try:
                    while True:
                        new_seq, jpg = server.hub.wait_next(seq, timeout=1.0)
                        if jpg is None or new_seq == seq:
                            continue
                        seq = new_seq
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                self.close_connection = True

            # ---------------- POST ----------------
            def do_POST(self):
                path = self.path.split("?")[0]
                body = self._json_body()
                ctrl = server.controller
                if path == "/api/keys":
                    codes = body.get("codes", [])
                    ctrl.set_keys(codes if isinstance(codes, list) else [])
                    return self._send(200, {"ok": True})
                if path == "/api/action":
                    ok = ctrl.do_action(str(body.get("name", "")), body.get("value"))
                    return self._send(200 if ok else 400, {"ok": ok})
                if path == "/api/record":
                    action = body.get("action", "toggle")
                    if action == "start":
                        t = ctrl.telemetry() if hasattr(ctrl, "telemetry") else {}
                        fps = float(t.get("fps", 20.0) or 20.0)
                        fw, fh = t.get("frame", (320, 240))
                        fname = server.recorder.start(frame_size=(fw, fh), fps=fps)
                        return self._send(200, {"ok": True, "recording": True, "file": fname})
                    elif action == "stop":
                        res = server.recorder.stop()
                        if res:
                            return self._send(200, {
                                "ok": True, "recording": False,
                                "file": res["filename"],
                                "duration_s": res["duration_s"],
                                "frames": res["frames"],
                                "download_url": f"/recordings/{res['filename']}"
                            })
                        return self._send(200, {"ok": True, "recording": False})
                    elif action == "toggle":
                        if server.recorder.is_recording:
                            res = server.recorder.stop()
                            return self._send(200, {
                                "ok": True, "recording": False,
                                "file": res["filename"] if res else None,
                                "download_url": f"/recordings/{res['filename']}" if res else None
                            })
                        else:
                            t = ctrl.telemetry() if hasattr(ctrl, "telemetry") else {}
                            fps = float(t.get("fps", 20.0) or 20.0)
                            fw, fh = t.get("frame", (320, 240))
                            fname = server.recorder.start(frame_size=(fw, fh), fps=fps)
                            return self._send(200, {"ok": True, "recording": True, "file": fname})
                if path == "/api/lock":
                    try:
                        ctrl.request_lock(float(body["x"]), float(body["y"]))
                    except (KeyError, TypeError, ValueError):
                        return self._send(400, {"ok": False})
                    return self._send(200, {"ok": True})
                if path == "/api/crosshair":
                    ctrl.set_crosshair(body)
                    return self._send(200, {"ok": True, "crosshair": ctrl.crosshair})
                if path == "/api/pid":
                    if body.get("reset"):
                        return self._send(200, {"ok": True, "pid": ctrl.reset_pid()})
                    return self._send(200, {"ok": True, "pid": ctrl.set_pid(body)})
                if path == "/api/motor_trim":
                    if body.get("reset"):
                        return self._send(200, {"ok": True, "motor_trim": ctrl.reset_motor_trim()})
                    return self._send(200, {"ok": True, "motor_trim": ctrl.set_motor_trim(body)})
                if path == "/api/stream_pause":
                    paused = bool(body.get("paused", True))
                    duration = body.get("duration")
                    if server.cam and hasattr(server.cam, "set_paused"):
                        server.cam.set_paused(paused, duration=duration)
                        return self._send(200, {"ok": True, "paused": paused})
                    return self._send(200, {"ok": False, "paused": False})
                if path == "/api/flash_ota":
                    target = str(body.get("target", "control")).lower()
                    if target not in ("control", "cam", "nano"):
                        return self._send(400, {"ok": False, "error": f"Target OTA tidak valid: {target}"})
                    use_usb = bool(body.get("usb", False))
                    script_path = os.path.abspath(os.path.join(WEB_DIR, "../../../../flash_ota.py"))
                    if not os.path.isfile(script_path):
                        script_path = "/home/fathir/eksbot2/flash_ota.py"
                    if not os.path.isfile(script_path):
                        return self._send(500, {"ok": False, "error": f"Script flash_ota.py tidak ditemukan di {script_path}"})
                    cmd = [sys.executable, script_path, target]
                    if use_usb and target != "nano":
                        cmd.append("--usb")
                    paused_for_cam = False
                    if target == "cam" and not use_usb and server.cam and hasattr(server.cam, "set_paused"):
                        server.cam.set_paused(True)
                        paused_for_cam = True
                        time.sleep(0.4)
                    try:
                        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=120)
                        out = ((res.stdout or "") + "\n" + (res.stderr or "")).strip()
                        err_lines = [ln.strip() for ln in out.splitlines() if "❌" in ln or "Error" in ln or "GAGAL" in ln]
                        err_summary = " | ".join(err_lines[-3:]) if err_lines else (out[-240:] if res.returncode != 0 else "")
                        return self._send(200 if res.returncode == 0 else 500, {
                            "ok": res.returncode == 0,
                            "error": err_summary if res.returncode != 0 else "",
                            "output": out
                        })
                    except subprocess.TimeoutExpired:
                        return self._send(504, {"ok": False, "error": "Timeout compile/upload (>120 detik)."})
                    except Exception as e:
                        return self._send(500, {"ok": False, "error": str(e)})
                    finally:
                        if paused_for_cam:
                            server.cam.set_paused(False)
                if path == "/api/hsv":
                    if not hasattr(ctrl, "vision") or not ctrl.vision:
                        return self._send(400, {"ok": False})
                    if body.get("reset"):
                        ctrl.vision.reset_hsv_presets()
                        return self._send(200, ctrl.vision.get_hsv_ranges())
                    c = body.get("color")
                    if c:
                        ok = ctrl.vision.set_hsv_range(
                            c, body.get("h_min", 0), body.get("h_max", 179),
                            body.get("s_min", 0), body.get("s_max", 255),
                            body.get("v_min", 0), body.get("v_max", 255)
                        )
                        return self._send(200 if ok else 400, {"ok": ok, "data": ctrl.vision.get_hsv_ranges()})
                    return self._send(400, {"ok": False})
                self._send(404, {"error": "not found"})

        return Handler
