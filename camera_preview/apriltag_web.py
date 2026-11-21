"""AprilTag tag36h11 visualizer for the existing Jetson Nano / CarDemo camera.

Run inside the Docker container: python3 apriltag_web.py
Browse through an SSH tunnel: http://127.0.0.1:8080

Uses OpenCV's ArUco AprilTag support if installed, or pupil_apriltags.
This program does not send any commands to the vehicle.
"""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

DEVICE = 0
WIDTH = 1920
HEIGHT = 1080
PORT = 8080
JPEG_QUALITY = 75
TAG_LABELS = {0: "Dock", 1: "Height"}


class OpenCVAprilTagDetector:
    def __init__(self, module):
        get_dictionary = getattr(module, "getPredefinedDictionary", None)
        if get_dictionary is None:
            get_dictionary = module.Dictionary_get
        self.dictionary = get_dictionary(module.DICT_APRILTAG_36h11)
        if hasattr(module, "DetectorParameters_create"):
            self.parameters = module.DetectorParameters_create()
        else:
            self.parameters = module.DetectorParameters()
        self.module = module
        self.native = (
            module.ArucoDetector(self.dictionary, self.parameters)
            if hasattr(module, "ArucoDetector")
            else None
        )
        self.backend = "OpenCV ArUco (tag36h11)"

    def detect(self, gray):
        if self.native is not None:
            corners, ids, _ = self.native.detectMarkers(gray)
        else:
            corners, ids, _ = self.module.detectMarkers(
                gray, self.dictionary, parameters=self.parameters
            )
        if ids is None:
            return []
        return [
            (int(tag_id), np.asarray(quad, dtype=np.float32).reshape(4, 2))
            for tag_id, quad in zip(ids.reshape(-1), corners)
        ]


class PupilAprilTagDetector:
    def __init__(self, Detector):
        self.detector = Detector(
            families="tag36h11",
            nthreads=2,
            quad_decimate=1.5,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25,
        )
        self.backend = "pupil-apriltags (tag36h11)"

    def detect(self, gray):
        return [
            (int(tag.tag_id), np.asarray(tag.corners, dtype=np.float32).reshape(4, 2))
            for tag in self.detector.detect(gray)
        ]


def build_detector():
    aruco = getattr(cv2, "aruco", None)
    if aruco is not None and hasattr(aruco, "DICT_APRILTAG_36h11"):
        try:
            return OpenCVAprilTagDetector(aruco)
        except (AttributeError, cv2.error) as error:
            print("OpenCV ArUco is unavailable:", error, flush=True)
    try:
        from pupil_apriltags import Detector
    except ImportError:
        raise SystemExit(
            "No AprilTag detector installed. Check cv2.aruco or install "
            "pupil-apriltags in a suitable Python environment."
        ) from None
    return PupilAprilTagDetector(Detector)


detector = build_detector()

camera = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
if not camera.isOpened():
    raise SystemExit("Cannot open /dev/video0. Stop camera_web.py first.")

camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
# Keep FPS unspecified: this is the configuration confirmed to work.

success, first_frame = camera.read()
if not success:
    camera.release()
    raise SystemExit("Camera opened but no frame arrived. Try WIDTH=640, HEIGHT=480.")

condition = threading.Condition()
running = threading.Event()
running.set()
state = {
    "jpg": None,
    "seq": 0,
    "fps": 0.0,
    "tags": [],
    "width": int(first_frame.shape[1]),
    "height": int(first_frame.shape[0]),
}


def annotate(frame, tags, fps):
    h, w = frame.shape[:2]
    image_center = (w // 2, h // 2)
    cv2.drawMarker(frame, image_center, (255, 180, 0), cv2.MARKER_CROSS, 22, 2)
    details = []
    for tag_id, corners in tags:
        polygon = np.rint(corners).astype(np.int32)
        center = corners.mean(axis=0)
        cx, cy = int(round(float(center[0]))), int(round(float(center[1])))
        color = (50, 220, 100) if tag_id == 0 else (0, 200, 255)
        cv2.polylines(frame, [polygon], True, color, 2)
        cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
        label = TAG_LABELS.get(tag_id, "Other")
        cv2.putText(
            frame, f"ID {tag_id} | {label}", (int(polygon[0][0]), max(30, int(polygon[0][1]) - 10)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2, cv2.LINE_AA,
        )
        if tag_id == 0:
            cv2.line(frame, image_center, (cx, cy), color, 1)
        details.append({
            "id": tag_id,
            "role": label,
            "center_px": [cx, cy],
            "dx_px": round(float(center[0]) - w / 2, 1),
            "dy_px": round(float(center[1]) - h / 2, 1),
        })

    cv2.rectangle(frame, (0, 0), (w, 36), (18, 30, 45), -1)
    cv2.putText(
        frame, f"AprilTag | {w}x{h} | {fps:.1f} FPS | {len(tags)} tag(s)",
        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (235, 235, 235), 2, cv2.LINE_AA,
    )
    return details


def capture_loop():
    frame = first_frame
    last_frame_time = time.monotonic()
    fps = 0.0
    consecutive_failures = 0
    while running.is_set():
        if frame is None:
            time.sleep(0.1)
            got, frame = camera.read()
            if not got:
                consecutive_failures += 1
                if consecutive_failures == 1 or consecutive_failures % 30 == 0:
                    print("Camera frame read failed:", consecutive_failures, flush=True)
                continue
        consecutive_failures = 0
        now = time.monotonic()
        interval = now - last_frame_time
        if interval > 0:
            instant = 1 / interval
            fps = instant if fps == 0 else 0.8 * fps + 0.2 * instant
        last_frame_time = now

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detected = detector.detect(gray)
        tags = annotate(frame, detected, fps)
        encoded_ok, encoded = cv2.imencode(
            ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
        )
        if encoded_ok:
            with condition:
                state["jpg"] = encoded.tobytes()
                state["seq"] += 1
                state["fps"] = round(fps, 1)
                state["tags"] = tags
                condition.notify_all()
        got, next_frame = camera.read()
        frame = next_frame if got else None


PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Jetson Nano | AprilTag</title>
<style>
body { margin:0; background:#111827; color:#f8fafc; font-family:Arial,sans-serif; text-align:center; }
main { max-width:1150px; margin:0 auto; padding:20px; }
img { width:100%; height:auto; border-radius:10px; background:#050505; }
#status { color:#cbd5e1; padding:12px 0; font-size:14px; }
small { color:#9ca3af; }
</style></head><body><main><h2>Jetson Nano | AprilTag</h2>
<img src="/stream.mjpg" alt="AprilTag live preview">
<div id="status">Connecting...</div>
<small>ID 0: Dock reference | ID 1: Height reference | Pixel offsets are not distances in cm</small>
</main><script>
async function poll(){
  try {
    const response=await fetch('/status',{cache:'no-store'});
    if(!response.ok) throw new Error('HTTP '+response.status);
    const s=await response.json();
    const list=s.tags.map(t=>`ID ${t.id} (${t.role}): center=(${t.center_px[0]}, ${t.center_px[1]}), dx=${t.dx_px}px, dy=${t.dy_px}px`);
    document.getElementById('status').textContent=`${s.width}x${s.height} | ${s.fps} FPS | `+(list.length?list.join(' | '):'Searching for AprilTag...');
  } catch(e) {document.getElementById('status').textContent='Waiting for camera service...';}
}
setInterval(poll,750); poll();
</script></body></html>""".encode("utf-8")


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(PAGE)))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == "/status":
            with condition:
                status = {
                    "fps": state["fps"], "width": state["width"],
                    "height": state["height"], "tags": state["tags"],
                }
            payload = json.dumps(status, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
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
                        + b"\r\n\r\n" + payload + b"\r\n"
                    )
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
        else:
            self.send_error(404)

    def log_message(self, message, *args):
        pass


worker = threading.Thread(target=capture_loop, daemon=True)
worker.start()
server = ThreadingHTTPServer(("0.0.0.0", PORT), PreviewHandler)
print("AprilTag detector:", detector.backend, flush=True)
print(f"AprilTag preview running at 0.0.0.0:{PORT}", flush=True)
try:
    server.serve_forever()
except KeyboardInterrupt:
    pass
finally:
    running.clear()
    with condition:
        condition.notify_all()
    server.server_close()
    worker.join(timeout=2.0)
    camera.release()
    print("AprilTag preview stopped", flush=True)
