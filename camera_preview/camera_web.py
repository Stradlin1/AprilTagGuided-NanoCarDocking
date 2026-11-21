"""Stream a V4L2 USB webcam from a Jetson Docker container as browser-viewable MJPEG."""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

DEVICE = 0
WIDTH = 1920
HEIGHT = 1080
PORT = 8080
JPEG_QUALITY = 75

camera = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
if not camera.isOpened():
    raise SystemExit("Cannot open /dev/video0")

# Match the capture settings that already worked in this Docker container.
camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
# Intentionally do not set CAP_PROP_FPS.

success, first_frame = camera.read()
if not success:
    camera.release()
    raise SystemExit("Camera opened but returned no image")

condition = threading.Condition()
running = threading.Event()
running.set()
state = {"jpg": None, "seq": 0}


def capture_loop():
    frame = first_frame
    failed_reads = 0
    while running.is_set():
        ok, encoded = cv2.imencode(
            ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
        )
        if ok:
            with condition:
                state["jpg"] = encoded.tobytes()
                state["seq"] += 1
                condition.notify_all()

        got_frame, frame = camera.read()
        if not got_frame:
            failed_reads += 1
            if failed_reads == 1 or failed_reads % 30 == 0:
                print(f"Camera read failed ({failed_reads} consecutive times)", flush=True)
            time.sleep(0.1)
            # Retry read on the next iteration without encoding the failed frame.
            while running.is_set() and not got_frame:
                got_frame, frame = camera.read()
                if not got_frame:
                    time.sleep(0.1)
                else:
                    failed_reads = 0
        else:
            failed_reads = 0


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            page = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Jetson Nano Camera</title>
<style>body{margin:0;background:#111827;color:#f9fafb;font-family:Arial,sans-serif;text-align:center}
main{padding:24px}img{width:min(95vw,900px);height:auto;border-radius:10px;background:black}
p{color:#9ca3af}</style>
</head>
<body><main><h2>Jetson Nano | USB Camera</h2>
<img src="/stream.mjpg" alt="Live camera video"><p>1920 x 1080 | MJPEG preview</p>
</main></body></html>""".encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.end_headers()
            self.wfile.write(page)
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.end_headers()
            last_seq = 0
            try:
                while running.is_set():
                    with condition:
                        condition.wait_for(
                            lambda: state["seq"] > last_seq or not running.is_set(),
                            timeout=2.0,
                        )
                        if state["seq"] <= last_seq:
                            continue
                        payload = state["jpg"]
                        last_seq = state["seq"]
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(payload)).encode("ascii")
                        + b"\r\n\r\n"
                        + payload
                        + b"\r\n"
                    )
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
        else:
            self.send_error(404)

    def log_message(self, message, *args):
        pass


threading.Thread(target=capture_loop, daemon=True).start()
server = ThreadingHTTPServer(("0.0.0.0", PORT), PreviewHandler)
print(f"Camera preview running on port {PORT}", flush=True)
try:
    server.serve_forever()
except KeyboardInterrupt:
    pass
finally:
    running.clear()
    with condition:
        condition.notify_all()
    server.server_close()
    camera.release()
    print("Camera preview stopped", flush=True)
