from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import time
import urllib.parse

import cv2 as cv


class WarehouseApiHub:
    """Thread-safe bridge between the 30 FPS control loop and the App HTTP/UDP server."""

    def __init__(self, initial_auto_dispatch=True, mode_label="real"):
        self._lock = threading.Lock()
        self._state = {
            "timestamp": time.time(),
            "mode": mode_label,
            "server_state": "STARTING",
            "auto_dispatch": bool(initial_auto_dispatch),
            "paused": False,
            "fps": 0.0,
            "vision_latency_ms": None,
            "sandbox": {"width_mm": 2000, "height_mm": 1500, "buffer_percent": 0.1},
            "robots": [],
            "pallets": [],
            "goals": [],
            "corners": [],
            "orders": {"tasks": [], "counts": {"pending": 0, "assigned": 0, "delivered": 0, "failed": 0}},
            "events": [],
        }
        self._events = deque(maxlen=40)
        self._commands = deque()
        self._raw_frame_bgr = None
        self._raw_frame_ts = 0.0
        self._cached_jpeg = None
        self._cached_jpeg_ts = 0.0
        self._last_cam_request_t = 0.0
        self._start_t = time.monotonic()

    def add_event(self, message, level="info"):
        with self._lock:
            self._events.appendleft({
                "ts": round(time.monotonic() - self._start_t, 2),
                "level": str(level),
                "msg": str(message),
            })

    def update_snapshot(self, snapshot):
        with self._lock:
            merged = dict(snapshot)
            merged["timestamp"] = time.time()
            merged["events"] = list(self._events)
            self._state = merged

    def get_state_json(self):
        with self._lock:
            return json.dumps(self._state).encode("utf-8")

    def should_capture_camera_frame(self):
        with self._lock:
            return (time.monotonic() - self._last_cam_request_t) < 3.0

    def update_camera_frame(self, frame_bgr):
        if frame_bgr is None:
            return
        now = time.monotonic()
        with self._lock:
            if now - self._last_cam_request_t >= 3.0 and self._raw_frame_bgr is not None:
                return
            self._raw_frame_bgr = frame_bgr.copy()
            self._raw_frame_ts = now

    def get_camera_jpeg(self):
        now = time.monotonic()
        with self._lock:
            self._last_cam_request_t = now
            if (
                self._cached_jpeg is not None
                and self._cached_jpeg_ts >= self._raw_frame_ts
                and (now - self._cached_jpeg_ts) < 0.25
            ):
                return self._cached_jpeg
            frame = self._raw_frame_bgr
        if frame is None:
            return None
        ok, buf = cv.imencode(".jpg", frame, [int(cv.IMWRITE_JPEG_QUALITY), 65])
        if not ok:
            return None
        jpg = buf.tobytes()
        with self._lock:
            self._cached_jpeg = jpg
            self._cached_jpeg_ts = now
        return jpg

    def submit_command(self, cmd_type, payload=None, wait_reply=False, timeout=0.6):
        entry = {
            "type": cmd_type,
            "payload": payload or {},
            "event": threading.Event() if wait_reply else None,
            "ok": True,
            "error": None,
            "result": None,
        }
        with self._lock:
            self._commands.append(entry)
        if not wait_reply:
            return True, None, None
        finished = entry["event"].wait(timeout=timeout)
        if not finished:
            return False, "Server loop busy; try again", None
        return entry["ok"], entry["error"], entry["result"]

    def pop_commands(self):
        with self._lock:
            items = list(self._commands)
            self._commands.clear()
            return items


class WarehouseApiServer:
    """Runs background REST HTTP API + UDP LAN discovery without external dependencies."""

    def __init__(self, hub: WarehouseApiHub, host="0.0.0.0", port=8000, discovery_port=50555):
        self.hub = hub
        self.host = host
        self.port = int(port)
        self.discovery_port = int(discovery_port)
        self._httpd = None
        self._http_thread = None
        self._udp_sock = None
        self._udp_thread = None
        self._running = False

    def start(self):
        hub = self.hub

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format, *args):
                return

            def _send_cors_headers(self):
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")

            def _send_json(self, code, data_bytes):
                self.send_response(code)
                self._send_cors_headers()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data_bytes)))
                self.end_headers()
                self.wfile.write(data_bytes)

            def _send_obj(self, code, obj):
                self._send_json(code, json.dumps(obj).encode("utf-8"))

            def _read_json_body(self):
                length = int(self.headers.get("Content-Length", "0") or 0)
                if length <= 0:
                    return {}
                raw = self.rfile.read(min(length, 65536))
                try:
                    return json.loads(raw.decode("utf-8"))
                except (ValueError, UnicodeDecodeError):
                    return None

            def do_OPTIONS(self):
                self.send_response(204)
                self._send_cors_headers()
                self.send_header("Content-Length", "0")
                self.end_headers()

            def do_GET(self):
                path = urllib.parse.urlparse(self.path).path
                if path == "/api/ping":
                    self._send_obj(200, {"ok": True, "service": "multi-robot-server", "port": self.server.server_port})
                elif path == "/api/state":
                    self._send_json(200, hub.get_state_json())
                elif path == "/api/camera.jpg":
                    jpg = hub.get_camera_jpeg()
                    if jpg is None:
                        self._send_obj(503, {"ok": False, "error": "Camera frame not ready"})
                        return
                    self.send_response(200)
                    self._send_cors_headers()
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                else:
                    self._send_obj(404, {"ok": False, "error": f"Unknown endpoint {path}"})

            def do_POST(self):
                path = urllib.parse.urlparse(self.path).path
                body = self._read_json_body()
                if body is None:
                    self._send_obj(400, {"ok": False, "error": "Invalid JSON body"})
                    return

                if path == "/api/control/start":
                    ok, err, res = hub.submit_command("start", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path == "/api/control/pause":
                    ok, err, res = hub.submit_command("pause", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path == "/api/control/resume":
                    ok, err, res = hub.submit_command("resume", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path == "/api/control/estop":
                    ok, err, res = hub.submit_command("estop", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path == "/api/control/mode":
                    ok, err, res = hub.submit_command("mode", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path == "/api/orders":
                    ok, err, res = hub.submit_command("create_order", body, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path.startswith("/api/robots/") and path.endswith("/disable"):
                    parts = [p for p in path.split("/") if p]
                    if len(parts) != 4:
                        self._send_obj(404, {"ok": False, "error": "Invalid robot path"})
                        return
                    try:
                        hw_id = int(parts[2])
                    except ValueError:
                        self._send_obj(400, {"ok": False, "error": "Invalid robot id"})
                        return
                    payload = dict(body)
                    payload["hw_id"] = hw_id
                    ok, err, res = hub.submit_command("disable_robot", payload, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                elif path.startswith("/api/robots/") and path.endswith("/manual"):
                    parts = [p for p in path.split("/") if p]
                    if len(parts) != 4:
                        self._send_obj(404, {"ok": False, "error": "Invalid robot path"})
                        return
                    try:
                        hw_id = int(parts[2])
                    except ValueError:
                        self._send_obj(400, {"ok": False, "error": "Invalid robot id"})
                        return
                    payload = dict(body)
                    payload["hw_id"] = hw_id
                    ok, err, res = hub.submit_command("manual_robot", payload, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                else:
                    self._send_obj(404, {"ok": False, "error": f"Unknown endpoint {path}"})

            def do_DELETE(self):
                path = urllib.parse.urlparse(self.path).path
                if path.startswith("/api/orders/"):
                    raw_id = path[len("/api/orders/"):].strip("/")
                    try:
                        pallet_id = int(raw_id)
                    except ValueError:
                        self._send_obj(400, {"ok": False, "error": "Invalid pallet_id"})
                        return
                    ok, err, res = hub.submit_command("cancel_order", {"pallet_id": pallet_id}, wait_reply=True)
                    self._send_obj(200 if ok else 400, {"ok": ok, "error": err, "result": res})
                else:
                    self._send_obj(404, {"ok": False, "error": f"Unknown endpoint {path}"})

        class ReusableThreadingHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._httpd = ReusableThreadingHTTPServer((self.host, self.port), Handler)
        self.port = self._httpd.server_address[1]
        self._running = True
        self._http_thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._http_thread.start()

        if self.discovery_port > 0:
            self._udp_thread = threading.Thread(target=self._udp_discovery_loop, daemon=True)
            self._udp_thread.start()

        print(f"[API] REST/Discovery listening on http://0.0.0.0:{self.port} (UDP :{self.discovery_port})")

    def _udp_discovery_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp_sock = sock
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", self.discovery_port))
            sock.settimeout(0.5)
            reply = json.dumps({"service": "multi-robot-server", "port": self.port}).encode("utf-8")
            while self._running:
                try:
                    data, addr = sock.recvfrom(1024)
                    if b"DISCOVER_MULTI_ROBOT_SERVER" in data:
                        sock.sendto(reply, addr)
                except socket.timeout:
                    continue
                except OSError:
                    break
        except OSError as exc:
            print(f"[API] UDP discovery disabled ({exc})")
        finally:
            try:
                sock.close()
            except OSError:
                pass

    def stop(self):
        self._running = False
        if self._httpd is not None:
            try:
                self._httpd.shutdown()
                self._httpd.server_close()
            except Exception:
                pass
            self._httpd = None
        if self._udp_sock is not None:
            try:
                self._udp_sock.close()
            except Exception:
                pass
            self._udp_sock = None
