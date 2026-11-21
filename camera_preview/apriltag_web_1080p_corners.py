"""AprilTag tag36h11 live preview for Jetson Nano / CarDemo.

Run inside the existing Docker container:
    python3 apriltag_web_1080p.py

Browser (over an SSH tunnel if needed):
    http://127.0.0.1:8080

Pipeline:
    V4L2 capture (1920x1080 MJPG) -> newest-frame cache
      -> AprilTag detection (960x540) -> preview annotation/JPEG (1920x1080)
      -> shared MJPEG stream and /status

The returned tag coordinates/offsets use the ORIGINAL camera resolution,
not the scaled detection or JPEG preview resolution. This script never
sends commands to the vehicle.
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
DETECT_SIZE = (960, 540)   # (width, height): validated with ID 0
PREVIEW_SIZE = (1920, 1080) # true full-resolution MJPEG stream
JPEG_QUALITY = 65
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
            if hasattr(module, "ArucoDetector") else None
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


def next_fps(last_time, old_fps, now):
    """EMA of completed frames per second, including frames skipped by stages."""
    if last_time is None or now <= last_time:
        return old_fps
    instant = 1.0 / (now - last_time)
    return instant if old_fps == 0 else (0.8 * old_fps + 0.2 * instant)


def annotate_preview(preview, detected_original, source_size, fps):
    """Draw on preview pixels; report positions in original-resolution pixels."""
    h, w = preview.shape[:2]
    source_w, source_h = source_size
    scale_x = w / float(source_w)
    scale_y = h / float(source_h)
    preview_center = (w // 2, h // 2)
    draw_scale = min(w / 640.0, h / 360.0)
    thickness = max(1, int(round(draw_scale)))
    font_scale = 0.53 * draw_scale
    cv2.drawMarker(
        preview, preview_center, (255, 180, 0), cv2.MARKER_CROSS,
        max(18, int(round(18 * draw_scale))), thickness
    )

    details = []
    for tag_id, corners in detected_original:
        center = corners.mean(axis=0)
        source_cx = float(center[0])
        source_cy = float(center[1])
        cx = int(round(source_cx * scale_x))
        cy = int(round(source_cy * scale_y))

        polygon = np.rint(
            corners * np.array([scale_x, scale_y], dtype=np.float32)
        ).astype(np.int32)
        color = (50, 220, 100) if tag_id == 0 else (0, 200, 255)
        cv2.polylines(preview, [polygon], True, color, thickness)
        cv2.circle(preview, (cx, cy), max(4, int(4 * draw_scale)), (0, 0, 255), -1)

        label = TAG_LABELS.get(tag_id, "Other")
        cv2.putText(
            preview, "ID {} | {}".format(tag_id, label),
            (int(polygon[0][0]), max(int(50 * draw_scale),
                                      int(polygon[0][1]) - int(8 * draw_scale))),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5 * draw_scale,
            color, thickness, cv2.LINE_AA,
        )
        if tag_id == 0:
            cv2.line(preview, preview_center, (cx, cy), color, thickness)
        details.append({
            "id": tag_id,
            "role": label,
            "center_px": [int(round(source_cx)), int(round(source_cy))],
            "corners_px": [[int(round(float(x))), int(round(float(y)))]
                           for x, y in corners],
            "dx_px": round(source_cx - source_w / 2.0, 1),
            "dy_px": round(source_cy - source_h / 2.0, 1),
        })

    cv2.rectangle(preview, (0, 0), (w, int(36 * draw_scale)), (18, 30, 45), -1)
    cv2.putText(
        preview,
        "AprilTag | {}x{} | {:.1f} FPS | {} tag(s)".format(
            source_w, source_h, fps, len(detected_original)
        ),
        (int(8 * draw_scale), int(24 * draw_scale)),
        cv2.FONT_HERSHEY_SIMPLEX, font_scale,
        (235, 235, 235), thickness, cv2.LINE_AA,
    )
    return details


class CameraPipeline:
    def __init__(self, camera, detector, first_frame):
        self.camera = camera
        self.detector = detector
        self.source_size = (int(first_frame.shape[1]), int(first_frame.shape[0]))
        self.running = threading.Event()
        self.running.set()

        # Capture thread only writes this newest-frame slot. Arrays are never
        # modified after publication, so readers can retain the old reference.
        self.frame_condition = threading.Condition()
        self.frame = first_frame
        self.frame_seq = 1
        self.frame_time = time.perf_counter()
        self.capture_fps = 0.0
        self.capture_errors = 0

        # Detection thread gives the JPEG thread a matching frame + detections.
        # Older jobs may be overwritten, avoiding a growing processing backlog.
        self.render_condition = threading.Condition()
        self.render_job = None
        self.render_seq = 0
        self.detect_fps = 0.0
        self.skipped_capture_frames = 0

        # Web clients share one JPEG; each slow client skips outdated frames.
        self.output_condition = threading.Condition()
        self.output = {
            "jpg": None,
            "seq": 0,
            "fps": 0.0,       # completed JPEG/MJPEG stream rate
            "capture_fps": 0.0,
            "detect_fps": 0.0,
            "tags": [],
            "width": self.source_size[0],
            "height": self.source_size[1],
            "preview_width": PREVIEW_SIZE[0],
            "preview_height": PREVIEW_SIZE[1],
            "detect_width": DETECT_SIZE[0],
            "detect_height": DETECT_SIZE[1],
            "tag_ms": 0.0,    # includes resize, BGR->gray and detection
            "jpeg_ms": 0.0,   # includes preview resize and annotation
            "frame_latency_ms": 0.0,
            "skipped_capture_frames": 0,
            "skipped_render_jobs": 0,
            "capture_errors": 0,
        }
        self.workers = []

    def start(self):
        for name, function in (
            ("camera-capture", self.capture_loop),
            ("apriltag-detection", self.detect_loop),
            ("preview-encoding", self.encode_loop),
        ):
            thread = threading.Thread(target=function, name=name, daemon=True)
            self.workers.append(thread)
            thread.start()

    def stop(self):
        self.running.clear()
        for condition in (
            self.frame_condition, self.render_condition, self.output_condition
        ):
            with condition:
                condition.notify_all()
        for thread in self.workers:
            thread.join(timeout=2.0)

    def capture_loop(self):
        last = self.frame_time
        fps = 0.0
        failures = 0
        while self.running.is_set():
            got, frame = self.camera.read()
            now = time.perf_counter()
            if not got:
                failures += 1
                with self.frame_condition:
                    self.capture_errors += 1
                if failures == 1 or failures % 30 == 0:
                    print("Camera frame read failed:", failures, flush=True)
                time.sleep(0.01)
                continue

            failures = 0
            fps = next_fps(last, fps, now)
            last = now
            with self.frame_condition:
                self.frame = frame
                self.frame_seq += 1
                self.frame_time = now
                self.capture_fps = fps
                self.frame_condition.notify_all()

    def detect_loop(self):
        last_seq = 0
        last_complete = None
        fps = 0.0
        skipped = 0
        source_w, source_h = self.source_size
        sx = source_w / float(DETECT_SIZE[0])
        sy = source_h / float(DETECT_SIZE[1])
        scale = np.array([sx, sy], dtype=np.float32)

        while self.running.is_set():
            with self.frame_condition:
                has_new = self.frame_condition.wait_for(
                    lambda: self.frame_seq > last_seq or not self.running.is_set(),
                    timeout=1.0,
                )
                if not has_new or not self.running.is_set():
                    continue
                frame = self.frame
                seq = self.frame_seq
                captured_at = self.frame_time
                capture_fps = self.capture_fps
                capture_errors = self.capture_errors

            skipped += max(0, seq - last_seq - 1)
            last_seq = seq
            t0 = time.perf_counter()
            small = cv2.resize(frame, DETECT_SIZE, interpolation=cv2.INTER_LINEAR)
            gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            detected_small = self.detector.detect(gray)
            detected_original = [
                (tag_id, corners * scale)
                for tag_id, corners in detected_small
            ]
            t1 = time.perf_counter()
            fps = next_fps(last_complete, fps, t1)
            last_complete = t1
            self.detect_fps = fps
            self.skipped_capture_frames = skipped

            with self.render_condition:
                self.render_job = (
                    frame, seq, captured_at, detected_original,
                    fps, capture_fps, capture_errors, skipped, (t1 - t0) * 1000.0,
                )
                self.render_seq = seq
                self.render_condition.notify_all()

    def encode_loop(self):
        last_render_seq = 0
        last_complete = None
        fps = 0.0
        skipped_render = 0

        while self.running.is_set():
            with self.render_condition:
                has_new = self.render_condition.wait_for(
                    lambda: self.render_seq > last_render_seq or not self.running.is_set(),
                    timeout=1.0,
                )
                if not has_new or not self.running.is_set():
                    continue
                job = self.render_job
                seq = self.render_seq

            skipped_render += max(0, seq - last_render_seq - 1)
            last_render_seq = seq
            (frame, _, captured_at, detected, detected_fps,
             capture_fps, errors, skipped, tag_ms) = job

            t0 = time.perf_counter()
            # Keep the actual 1920x1080 pixels, not a CSS-enlarged 640x360 JPEG.
            # Copy to avoid modifying a frame published by the capture thread.
            if PREVIEW_SIZE == self.source_size:
                preview = frame.copy()
            else:
                preview = cv2.resize(
                    frame, PREVIEW_SIZE, interpolation=cv2.INTER_LINEAR
                )
            # Draw the rate of completed output frames on the image.
            details = annotate_preview(preview, detected, self.source_size, fps)
            encoded_ok, encoded = cv2.imencode(
                ".jpg", preview,
                [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
            )
            t1 = time.perf_counter()
            if not encoded_ok:
                print("JPEG encoding failed", flush=True)
                continue

            fps = next_fps(last_complete, fps, t1)
            last_complete = t1
            with self.output_condition:
                self.output.update({
                    "jpg": encoded.tobytes(),
                    "seq": self.output["seq"] + 1,
                    "fps": round(fps, 1),
                    "capture_fps": round(capture_fps, 1),
                    "detect_fps": round(detected_fps, 1),
                    "tags": details,
                    "tag_ms": round(tag_ms, 2),
                    "jpeg_ms": round((t1 - t0) * 1000.0, 2),
                    "frame_latency_ms": round((t1 - captured_at) * 1000.0, 2),
                    "skipped_capture_frames": skipped,
                    "skipped_render_jobs": skipped_render,
                    "capture_errors": errors,
                })
                self.output_condition.notify_all()

    def get_status(self):
        with self.output_condition:
            return {k: v for k, v in self.output.items() if k != "jpg"}


PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Jetson Nano | AprilTag</title>
<style>
body { margin:0; background:#111827; color:#f8fafc; font-family:Arial,sans-serif; text-align:center; }
main { max-width:1920px; margin:0 auto; padding:12px; box-sizing:border-box; }
img { display:block; width:100%; max-width:1920px; height:auto; margin:0 auto; border-radius:10px; background:#050505; }
#status { color:#cbd5e1; padding:12px 0; font-size:14px; line-height:1.9; }
small { color:#9ca3af; }
</style></head><body><main><h2>Jetson Nano | AprilTag</h2>
<img src="/stream.mjpg" alt="AprilTag live preview">
<div id="status">Connecting...</div>
<small>ID 0: Dock reference | ID 1: Height reference | Pixel offsets are not distances in cm</small>
</main><script>
async function poll() {
  try {
    const response = await fetch('/status', {cache:'no-store'});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const s = await response.json();
    const list = s.tags.map(t => `ID ${t.id} (${t.role}): center=(${t.center_px[0]}, ${t.center_px[1]}), dx=${t.dx_px}px, dy=${t.dy_px}px`);
    const rate = `Camera: ${s.capture_fps} FPS | Detect: ${s.detect_fps} FPS | Preview: ${s.fps} FPS`;
    const size = `Camera ${s.width}x${s.height} | Detect ${s.detect_width}x${s.detect_height} | Preview ${s.preview_width}x${s.preview_height}`;
    const timings = `Detection ${s.tag_ms} ms | JPEG ${s.jpeg_ms} ms | Frame latency ${s.frame_latency_ms} ms`;
    document.getElementById('status').textContent = rate + ' | ' + size + ' | ' + timings + ' | ' +
       (list.length ? list.join(' | ') : 'Searching for AprilTag...');
  } catch(e) {
    document.getElementById('status').textContent = 'Waiting for camera service...';
  }
}
setInterval(poll, 750); poll();
</script></body></html>""".encode("utf-8")


def make_handler(pipeline):
    class PreviewHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == "/status":
                payload = json.dumps(
                    pipeline.get_status(), ensure_ascii=False
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-cache, no-store")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
            elif self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                last_seq = 0
                try:
                    while pipeline.running.is_set():
                        with pipeline.output_condition:
                            has_new = pipeline.output_condition.wait_for(
                                lambda: pipeline.output["seq"] > last_seq
                                or not pipeline.running.is_set(),
                                timeout=2.0,
                            )
                            if not has_new or not pipeline.running.is_set():
                                continue
                            payload = pipeline.output["jpg"]
                            last_seq = pipeline.output["seq"]
                        if payload is None:
                            continue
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

    return PreviewHandler


def main():
    detector = build_detector()
    camera = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise SystemExit("Cannot open /dev/video0. Stop camera_web.py or other camera users first.")

    try:
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        # Intentionally do not force CAP_PROP_FPS: existing camera works at 30.
        success, first_frame = camera.read()
        if not success:
            raise SystemExit("Camera opened but no frame arrived.")

        pipeline = CameraPipeline(camera, detector, first_frame)
        print("AprilTag detector:", detector.backend, flush=True)
        print("Actual camera size:", pipeline.source_size, flush=True)
        print("Camera reported FPS:", camera.get(cv2.CAP_PROP_FPS), flush=True)
        print("Detection size:", DETECT_SIZE, "JPEG preview:", PREVIEW_SIZE, flush=True)
        print("NOTE: Full-HD JPEG encoding costs more CPU. Detection FPS and preview FPS may differ.", flush=True)
        pipeline.start()

        server = None
        try:
            server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(pipeline))
            server.daemon_threads = True
            print("AprilTag preview running at 0.0.0.0:{}".format(PORT), flush=True)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if server is not None:
                server.server_close()
            pipeline.stop()
    finally:
        camera.release()
        print("AprilTag preview stopped", flush=True)


if __name__ == "__main__":
    main()
