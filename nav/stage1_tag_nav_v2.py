#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Stage 1: ROS 2 robot /cmd_vel + existing AprilTag HTTP /status (ID 0).

Motion state machine:
  PREPARE -> SCAN_ONE_TURN -> RETURN_TO_TAG -> ALIGN -> APPROACH -> STOP

Safeguards: explicit --arm; detects /cmd_vel subscriber; limited speeds/time;
stop on camera/status failure, confirmed Tag 0 disappearance, Ctrl-C, or timeout.

The 1920x1080 camera intrinsics are supplied for optical bearing estimate.
The old 640x480 extrinsic matrix is NOT used; it points ~78 degrees left.

Run INSIDE the existing ROS2 Docker container (and ensure camera HTTP server
is already running):
    python3 stage1_tag_nav.py --inspect-status
    python3 stage1_tag_nav.py --arm
"""

from __future__ import annotations
import argparse
import json
import math
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Optional

# Front-camera candidate intrinsics from uploaded camera_params.yaml (1920x1080).
# IMPORTANT: verify the front camera is the camera that was calibrated and that
# the AprilTag server returns center coordinates in the raw 1920px-wide frame.
FX = 681.444860194715
CX = 950.737423799487
DEFAULT_IMAGE_WIDTH = 1920.0


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def fnum(value: Any) -> Optional[float]:
    try:
        x = float(value)
        return x if math.isfinite(x) else None
    except (ValueError, TypeError):
        return None


def id_is_zero(value: Any) -> bool:
    try:
        return int(value) == 0 and str(value).strip() not in ("", "False")
    except (ValueError, TypeError):
        return False


def image_width(data: dict, fallback: float) -> float:
    for key in ("frame_width", "image_width", "camera_width", "source_width"):
        value = fnum(data.get(key))
        if value is not None and value > 100:
            return value
    resolution = data.get("resolution")
    if isinstance(resolution, (list, tuple)) and resolution:
        value = fnum(resolution[0])
        if value is not None and value > 100:
            return value
    if isinstance(resolution, dict):
        value = fnum(resolution.get("width"))
        if value is not None and value > 100:
            return value
    return fallback


def tag_center_x(tag: dict, ref_width: float) -> Optional[float]:
    center = tag.get("center", tag.get("centre", tag.get("center_px")))
    if isinstance(center, (list, tuple)) and center:
        x = fnum(center[0])
        if x is not None:
            return x
    if isinstance(center, dict):
        for key in ("x", "cx", "u"):
            x = fnum(center.get(key))
            if x is not None:
                return x
    for key in ("cx", "center_x", "centre_x", "pixel_x", "x"):
        x = fnum(tag.get(key))
        if x is not None:
            return x
    # dx normally means offset relative to geometric image center.
    dx = fnum(tag.get("dx", tag.get("offset_x", tag.get("error_x"))))
    return (ref_width / 2.0 + dx) if dx is not None else None


@dataclass
class TagResult:
    valid_schema: bool
    visible: bool
    x_raw: Optional[float] = None
    detail: str = ""
    frame_token: Optional[str] = None


def parse_tag0(data: Any, raw_width: float = DEFAULT_IMAGE_WIDTH) -> TagResult:
    """Accept common AprilTag status layouts; reject unknown schemas safely.

    Intentionally DOES NOT treat a nonempty tag_count as Tag 0 visibility.
    """
    if not isinstance(data, dict):
        return TagResult(False, False, detail="status is not a JSON object")

    # Some servers wrap detection data in {"status": {...}} or {"data": {...}}.
    obj = data
    for key in ("data", "status"):
        value = obj.get(key)
        if isinstance(value, dict) and any(k in value for k in
            ("tags", "detections", "markers", "detected_tags", "tag_ids", "tag_id")):
            obj = value
            break

    ref_width = image_width(obj, image_width(data, raw_width))
    # If exposed, monitor actual capture sequence to reject a frozen server.
    frame_token = None
    for source in (obj, data):
        for key in ("frame_seq", "frame_number", "frame_index", "capture_timestamp", "seq"):
            if key in source and source[key] is not None:
                frame_token = str(source[key])
                break
        if frame_token is not None:
            break
    candidates = []
    has_detection_structure = False

    for key in ("tags", "detections", "markers", "detected_tags", "april_tags", "tag_list"):
        collection = obj.get(key)
        if isinstance(collection, list):
            has_detection_structure = True
            candidates.extend(v for v in collection if isinstance(v, dict))
        elif isinstance(collection, dict):
            has_detection_structure = True
            for tag_id, value in collection.items():
                if isinstance(value, dict):
                    item = dict(value)
                    item.setdefault("id", tag_id)
                    candidates.append(item)
                elif isinstance(value, (list, tuple)):
                    candidates.append({"id": tag_id, "center": value})

    # A single-target status representation.
    if any(key in obj for key in ("tag_id", "marker_id")):
        has_detection_structure = True
        candidates.append(obj)

    # An array of IDs by itself is NOT enough to steer. Try paired center maps.
    ids = obj.get("tag_ids", obj.get("ids"))
    if isinstance(ids, list):
        has_detection_structure = True
        if 0 in ids or "0" in ids:
            centers = obj.get("tag_centers", obj.get("centers", {}))
            if isinstance(centers, dict):
                center0 = centers.get("0", centers.get(0))
                if center0 is not None:
                    candidates.append({"id": 0, "center": center0})

    if not has_detection_structure:
        return TagResult(False, False, detail="no recognized tags/detections fields")

    for tag in candidates:
        if not id_is_zero(tag.get("id", tag.get("tag_id", tag.get("marker_id")))):
            continue
        x = tag_center_x(tag, ref_width)
        if x is None:
            return TagResult(False, False, detail="Tag 0 exists but center/dx is missing", frame_token=frame_token)
        # Coordinate scales: the /status interface is expected to report raw
        # coordinates. If it explicitly declares a different width, scale here.
        x_raw = x * raw_width / ref_width
        if not (-raw_width * 0.2 <= x_raw <= raw_width * 1.2):
            return TagResult(False, False, detail="Tag 0 x is outside plausible frame", frame_token=frame_token)
        return TagResult(True, True, x_raw=x_raw, detail="Tag 0 detected", frame_token=frame_token)

    # Recognized detector response, but ID 0 is absent.
    return TagResult(True, False, detail="Tag 0 not detected", frame_token=frame_token)


class StatusPoller:
    def __init__(self, url: str, period: float, timeout: float, width: float):
        self.url, self.period, self.timeout, self.width = url, period, timeout, width
        self.lock = threading.Lock()
        self.latest: Optional[TagResult] = None
        self.received_at = 0.0
        self.problem = "not connected"
        self.previous_frame_token = None
        self.frame_advanced_at = time.monotonic()
        self.stop_event = threading.Event()
        self.worker = threading.Thread(target=self._work, name="tag-status", daemon=True)

    def start(self):
        self.worker.start()

    def stop(self):
        self.stop_event.set()
        self.worker.join(timeout=0.6)

    def snapshot(self):
        with self.lock:
            return self.latest, self.received_at, self.problem

    def _work(self):
        while not self.stop_event.is_set():
            start = time.monotonic()
            try:
                req = urllib.request.Request(self.url, headers={
                    "Accept": "application/json", "Cache-Control": "no-cache"})
                with urllib.request.urlopen(req, timeout=self.timeout) as r:
                    payload = r.read(512000)
                obj = json.loads(payload.decode("utf-8"))
                tag = parse_tag0(obj, self.width)
                issue = "" if tag.valid_schema else tag.detail
                if tag.frame_token is not None:
                    if tag.frame_token != self.previous_frame_token:
                        self.frame_advanced_at = time.monotonic()
                        self.previous_frame_token = tag.frame_token
                    elif time.monotonic() - self.frame_advanced_at > 1.5:
                        issue = "camera frame token stopped advancing"
                        tag = None
                with self.lock:
                    self.latest = tag
                    self.received_at = time.monotonic()
                    self.problem = issue
            except (OSError, ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                # Failure MUST invalidate current visibility immediately.
                with self.lock:
                    self.latest = None
                    self.received_at = time.monotonic()
                    self.problem = "status request failed: %s" % exc
            self.stop_event.wait(max(0.0, self.period - (time.monotonic() - start)))


def inspect_status(url: str, timeout: float, width: float):
    req = urllib.request.Request(url, headers={
        "Accept": "application/json", "Cache-Control": "no-cache"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            obj = json.loads(r.read(512000).decode("utf-8"))
    except Exception as exc:
        print("Cannot read %s: %s" % (url, exc), file=sys.stderr)
        return 2
    print("======= /status raw JSON =======")
    print(json.dumps(obj, indent=2, ensure_ascii=False)[:10000])
    result = parse_tag0(obj, width)
    print("======= parser result =======")
    print(result)
    if not result.valid_schema:
        print("UNSUPPORTED /status structure: the robot WILL NOT start. Adapt parse_tag0().")
        return 3
    return 0


def watch_status(url: str, timeout: float, width: float, seconds: float):
    """No-motor diagnostic; shows actual /status payload when tags appear."""
    print('WATCH: %s for %.1f sec (no motor command)' % (url, seconds), flush=True)
    stop_at = time.monotonic() + seconds
    last_frame = None
    last_report = 0.0
    saw_tag0 = False
    while time.monotonic() < stop_at:
        try:
            req = urllib.request.Request(url, headers={
                'Accept': 'application/json', 'Cache-Control': 'no-cache'})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                obj = json.loads(r.read(512000).decode('utf-8'))
            result = parse_tag0(obj, width)
            frame_id = obj.get('seq', result.frame_token)
            if frame_id != last_frame:
                last_frame = frame_id
                if result.visible:
                    saw_tag0 = True
                    print('VISIBLE Tag0: x_raw=%.1f, frame=%s, tags=%s' % (
                        result.x_raw, frame_id, json.dumps(obj.get('tags'), ensure_ascii=False)[:1200]),
                        flush=True)
                elif obj.get('tags'):
                    print('OTHER/UNPARSED TAGS: %s; parser=%s' % (
                        json.dumps(obj.get('tags'), ensure_ascii=False)[:1200], result), flush=True)
            if time.monotonic() - last_report > 2.0:
                print('STATUS: seq=%s tags=%s valid=%s visible=%s detail=%s' % (
                    frame_id, len(obj.get('tags', [])), result.valid_schema,
                    result.visible, result.detail), flush=True)
                last_report = time.monotonic()
        except Exception as exc:
            print('STATUS ERROR: %s' % exc, flush=True)
        time.sleep(0.12)
    print('WATCH RESULT: Tag 0 %s. Robot did not move.' %
          ('recognized' if saw_tag0 else 'NOT recognized'), flush=True)
    return 0 if saw_tag0 else 3


def main():
    ap = argparse.ArgumentParser(description="Single-turn AprilTag ID0 navigation, ROS 2")
    ap.add_argument("--status-url", default="http://127.0.0.1:8080/status")
    ap.add_argument("--inspect-status", action="store_true", help="print JSON & parser result; no motors")
    ap.add_argument("--watch-status", type=float, metavar="SECONDS",
                    help="monitor /status with NO MOTOR output; capture real Tag0 JSON")
    ap.add_argument("--full-circle", action="store_true",
                    help="optional: insist on a full survey before returning to Tag0; default is acquire on first stable sighting")
    ap.add_argument("--arm", action="store_true", help="EXPLICITLY enable physical motion")
    ap.add_argument("--image-width", type=float, default=DEFAULT_IMAGE_WIDTH)
    ap.add_argument("--fx", type=float, default=FX)
    ap.add_argument("--cx", type=float, default=CX)
    ap.add_argument("--center-offset-px", type=float, default=0.0,
                    help="front-camera optical axis vs vehicle-forward correction")
    ap.add_argument("--spin-speed", type=float, default=0.28, help="rad/s, CCW")
    ap.add_argument("--max-scan-sec", type=float, default=32.0)
    ap.add_argument("--allow-timed-fallback", action="store_true",
                    help="allow approximate turn from commanded speed when IMU is unavailable")
    ap.add_argument("--max-align-sec", type=float, default=10.0)
    ap.add_argument("--max-approach-sec", type=float, default=25.0)
    ap.add_argument("--forward-speed", type=float, default=0.06, help="m/s")
    ap.add_argument("--loss-confirm-sec", type=float, default=0.25)
    ap.add_argument("--http-timeout", type=float, default=0.28)

    ap.add_argument("--loss-frames", type=int, default=4)
    ap.add_argument("--max-blind-sec", type=float, default=0.55)
    args = ap.parse_args()

    if args.inspect_status:
        return inspect_status(args.status_url, args.http_timeout, args.image_width)
    if args.watch_status is not None:
        if not (0 < args.watch_status <= 120):
            print('--watch-status duration must be 0-120 seconds', file=sys.stderr)
            return 2
        return watch_status(args.status_url, max(args.http_timeout, 0.6),
                            args.image_width, args.watch_status)
    if not args.arm:
        print("Motors DISARMED. First run --inspect-status, then add --arm to enable motion.")
        return 2
    if args.fx <= 0 or args.image_width <= 0 or args.spin_speed <= 0:
        print("Bad calibration or spin parameters", file=sys.stderr)
        return 2
    if not (0 < args.spin_speed <= 0.4 and 0 < args.forward_speed <= 0.12):
        print("Safety speed cap: spin <=0.4 rad/s; forward <=0.12 m/s", file=sys.stderr)
        return 2

    if not (2 <= args.loss_frames <= 8 and 0.2 <= args.max_blind_sec <= 0.6):
        print("Invalid loss-frame or blind-time setting", file=sys.stderr)
        return 2
    if not (0 < args.max_scan_sec <= 60 and 0 < args.max_approach_sec <= 45):
        print("Safety time caps out of range", file=sys.stderr)
        return 2

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Imu
        from rclpy.executors import ExternalShutdownException
    except ImportError as exc:
        print("ROS 2 imports unavailable. Run inside ROS2 container: %s" % exc, file=sys.stderr)
        return 2

    class TagFollower(Node):
        def __init__(self):
            super().__init__("stage1_apriltag_nav")
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.sub = self.create_subscription(
                Imu, "/cardemo/imu/mpu6050/data_raw", self.on_imu, qos_profile_sensor_data)
            self.poller = StatusPoller(args.status_url, 0.10, args.http_timeout, args.image_width)
            self.poller.start()
            self.state = "PREPARE"
            self.state_t = time.monotonic()
            self.created_at = self.state_t
            self.last_step = self.state_t
            self.last_cmd_omega = 0.0
            self.heading = 0.0
            self.rotated = 0.0
            self.last_imu_time = 0.0
            self.last_imu_z = None
            self.imu_zero_samples = []
            self.imu_bias = 0.0
            self.imu_sign = 1.0
            self.last_moving_gyro_time = self.state_t
            self.imu_fallback_noted = False
            self.tag_sin = 0.0
            self.tag_cos = 0.0
            self.tag_samples = 0
            self.center_stable_at = None
            self.missing_since = None
            self.done_at = None
            self.last_info_at = 0.0
            self.scan_last_frame = None
            self.tag_consecutive = 0
            self.align_retries = 0
            self.scan_observed_any = False
            self.last_visible_bearing = None
            self.timer = self.create_timer(0.05, self.step)
            self.get_logger().info("PREPARE: /cmd_vel + %s (Tag ID 0)" % args.status_url)

        def on_imu(self, msg):
            z = fnum(msg.angular_velocity.z)
            if z is None or abs(z) > 6.0:
                return
            self.last_imu_z = z
            self.last_imu_time = time.monotonic()
            if self.state == "PREPARE":
                self.imu_zero_samples.append(z)

        def publish(self, linear_x=0.0, angular_z=0.0):
            cmd = Twist()
            cmd.linear.x = float(linear_x)
            cmd.angular.z = float(angular_z)
            self.pub.publish(cmd)
            self.last_cmd_omega = angular_z

        def transition(self, new_state, message):
            self.state = new_state
            self.state_t = time.monotonic()
            self.center_stable_at = None
            self.missing_since = None
            if new_state == "SCAN_ONE_TURN":
                self.heading = 0.0
                self.rotated = 0.0
                self.last_moving_gyro_time = self.state_t
                self.tag_sin = self.tag_cos = 0.0
                self.tag_samples = 0
                self.tag_consecutive = 0
                self.scan_last_frame = None
            if new_state == "APPROACH":
                self.approach_missing_frames = 0
                self.approach_last_frame = None
                self.approach_last_new_frame_at = time.monotonic()
                self.missing_since = None
                self.get_logger().info(
                    "APPROACH armed: speed=%.3f, loss=%d frames, limit=%.1fs" %
                    (args.forward_speed, args.loss_frames, args.max_approach_sec))
            if new_state == "REACQUIRE":
                self.tag_consecutive = 0
                self.scan_last_frame = None
                self.publish()
            self.get_logger().info("%s: %s" % (new_state, message))
            if new_state in ("STOP", "FAIL"):
                self.done_at = self.state_t
                self.publish()

        def angle_to_tag(self, x):
            # Positive = target left = counterclockwise ROS angular.z.
            # For image optical x increasing to the right, flip the sign.
            return -math.atan2(x - (args.cx + args.center_offset_px), args.fx)

        def measure_rotation(self, dt, now):
            # With --allow-timed-fallback, ALWAYS use command integration.
            # Old version sometimes mixed untrusted gyro samples with timing,
            # causing unexpected scan completion or incorrect target headings.
            if args.allow_timed_fallback:
                actual = self.last_cmd_omega
                if not self.imu_fallback_noted and abs(actual) > 0.025:
                    self.imu_fallback_noted = True
                    self.get_logger().warn(
                        'TIMED rotation: angle estimated from /cmd_vel; not measured')
            else:
                actual = 0.0
                if self.last_imu_z is not None and now - self.last_imu_time < 0.35:
                    candidate = self.last_imu_z - self.imu_bias
                    if (self.state == 'SCAN_ONE_TURN' and
                            abs(self.last_cmd_omega) >= 0.10 and abs(candidate) >= 0.05 and
                            candidate * self.last_cmd_omega < 0 and self.imu_sign > 0):
                        self.imu_sign = -1.0
                        self.get_logger().warn('IMU Z sign reversed; corrected')
                    if abs(candidate) >= 0.025 or abs(self.last_cmd_omega) < 0.025:
                        actual = candidate * self.imu_sign
                        if abs(candidate) >= 0.05:
                            self.last_moving_gyro_time = now
            dtheta = actual * dt
            self.heading += dtheta
            if self.state == 'SCAN_ONE_TURN':
                self.rotated += abs(dtheta)

        def observe_tag_frame(self, result, visible):
            """Return True after two distinct valid frames containing Tag0."""
            # A 20 Hz control timer may read the same 8-10 FPS detection twice.
            # seq is provided in this /status; count each camera frame once.
            token = result.frame_token if result is not None else None
            if token is not None and token == self.scan_last_frame:
                return self.tag_consecutive >= 2
            self.scan_last_frame = token
            if visible:
                self.tag_consecutive += 1
            else:
                self.tag_consecutive = 0
            return self.tag_consecutive >= 2

        def step(self):
            now = time.monotonic()
            dt = clamp(now - self.last_step, 0.0, 0.15)
            self.last_step = now
            self.measure_rotation(dt, now)
            result, received_at, problem = self.poller.snapshot()
            fresh = (now - received_at < 0.45)
            schema_ok = bool(fresh and result and result.valid_schema and not problem)
            visible = bool(schema_ok and result.visible and result.x_raw is not None)
            bearing = self.angle_to_tag(result.x_raw) if visible else None
            if visible:
                self.last_visible_bearing = bearing
            elapsed = now - self.state_t

            if self.state in ("STOP", "FAIL"):
                self.publish()
                if self.done_at is not None and now - self.done_at > 0.6:
                    self.get_logger().info("Navigation ended. Zero speed command issued.")
                    if rclpy.ok():
                        rclpy.shutdown()
                return

            # An HTTP/schema error or stale data while moving is NOT ordinary
            # Tag loss: stop immediately and abort. Never drive blind.
            if self.state != "PREPARE" and not schema_ok:
                self.transition("FAIL", "camera/status invalid or stale: %s" % problem)
                return

            if self.state == "PREPARE":
                self.publish()
                if now - self.created_at >= 1.5:
                    if self.count_subscribers("/cmd_vel") < 1:
                        self.transition("FAIL", "no /cmd_vel subscribers: base may not be running")
                    elif not schema_ok:
                        self.transition("FAIL", "unrecognized or offline /status: %s" % problem)
                    elif len(self.imu_zero_samples) < 3 and not args.allow_timed_fallback:
                        self.transition("FAIL", "no IMU messages; check /cardemo/imu/mpu6050/data_raw, "
                                        "or explicitly use --allow-timed-fallback")
                    else:
                        if self.imu_zero_samples:
                            self.imu_bias = sum(self.imu_zero_samples) / len(self.imu_zero_samples)
                        self.transition("SCAN_ONE_TURN", "rotating left to survey full circle")
                return

            if self.state == "SCAN_ONE_TURN":
                if not args.allow_timed_fallback:
                    if now - self.last_imu_time > 0.5:
                        self.transition('FAIL', 'IMU feedback stale while scanning')
                        return
                    if elapsed > 1.5 and now - self.last_moving_gyro_time > 1.5:
                        self.transition('FAIL', 'IMU detects no turn; check wheels/gyro')
                        return

                confirmed = self.observe_tag_frame(result, visible)
                if visible and (result.frame_token is None or
                                result.frame_token != getattr(self, 'last_recorded_frame', None)):
                    self.last_recorded_frame = result.frame_token
                    world_heading = self.heading + bearing
                    self.tag_sin += math.sin(world_heading)
                    self.tag_cos += math.cos(world_heading)
                    self.tag_samples += 1
                    self.scan_observed_any = True

                if now - self.last_info_at > 1.0:
                    self.last_info_at = now
                    self.get_logger().info('SCAN: %.1f deg est, Tag0 frames=%d, now=%s, stable=%d' % (
                        math.degrees(self.rotated), self.tag_samples,
                        ('x=%.0f' % result.x_raw) if visible else 'missing',
                        self.tag_consecutive))

                if confirmed and not args.full_circle:
                    self.publish()  # stop rotating once Tag0 is confidently seen
                    self.transition('ALIGN', 'Tag0 found during scan; aligning directly')
                    return

                if self.rotated >= 2.0 * math.pi - 0.08:
                    self.publish()
                    if self.tag_samples == 0:
                        self.transition('FAIL', 'one full rotation, NO Tag0 recognized; run --watch-status 10 with Tag visible')
                    elif args.full_circle:
                        self.target_heading = math.atan2(self.tag_sin, self.tag_cos)
                        self.transition('RETURN_TO_TAG', 'full scan done; Tag0 recorded in %d frames' % self.tag_samples)
                    else:
                        self.transition('FAIL', 'full scan ended before Tag0 had 2 stable frames')
                    return
                if elapsed > args.max_scan_sec:
                    self.transition('FAIL', 'scan time limit; Tag0 seen in %d frames' % self.tag_samples)
                    return
                self.publish(0.0, args.spin_speed)
                return

            if self.state == 'REACQUIRE':
                # One short, slow retry handles overshoot just after the first
                # positive detection. Never move linearly during reacquisition.
                if self.observe_tag_frame(result, visible):
                    self.publish()
                    self.transition('ALIGN', 'Tag0 reacquired after brief loss')
                    return
                if elapsed > 5.0:
                    self.transition('FAIL', 'Tag0 could not be reacquired in 5 s')
                    return
                # Seek toward the last observed Tag side instead of blindly
                # spinning left when the tag just crossed the image edge.
                direction = 1.0 if (self.last_visible_bearing is None or
                                    self.last_visible_bearing >= 0.0) else -1.0
                self.publish(0.0, 0.12 * direction)
                return

            if self.state == "RETURN_TO_TAG":
                if visible:
                    self.transition("ALIGN", "Tag0 reacquired; now center by pixels")
                    return
                target_err = wrap_pi(self.target_heading - self.heading)
                if abs(target_err) < 0.07 and elapsed > 0.5:
                    self.transition("FAIL", "returned to stored heading but Tag0 not visible")
                    return
                if elapsed > 20.0:
                    self.transition("FAIL", "Tag0 reacquisition timed out")
                    return
                omega = clamp(1.1 * target_err, -0.22, 0.22)
                if 0 < abs(omega) < 0.085:
                    omega = math.copysign(0.085, omega)
                self.publish(0.0, omega)
                return

            if self.state == "ALIGN":
                if not visible:
                    self.publish()
                    self.center_stable_at = None
                    if self.missing_since is None:
                        self.missing_since = now
                        self.get_logger().warn('ALIGN: temporary Tag loss, waiting')
                    elif now - self.missing_since >= 0.9:
                        if self.align_retries < 1:
                            self.align_retries += 1
                            self.transition('REACQUIRE', 'Tag missing >0.9s, retry')
                        else:
                            self.transition('FAIL', 'Tag lost after retry')
                    return
                self.missing_since = None
                if now - self.last_info_at > 0.6:
                    self.last_info_at = now
                    self.get_logger().info('ALIGN: x=%.0f, error=%+.1f deg' % (
                        result.x_raw, math.degrees(bearing)))
                if elapsed > args.max_align_sec:
                    self.transition("FAIL", "alignment timeout")
                    return
                if abs(bearing) <= math.radians(3.0):
                    self.publish()
                    if self.center_stable_at is None:
                        self.center_stable_at = now
                    elif now - self.center_stable_at >= 0.45:
                        self.transition("APPROACH", "horizontal bearing within +/-3deg")
                    return
                self.center_stable_at = None
                omega = clamp(0.8 * bearing, -0.16, 0.16)
                if abs(omega) < 0.055:
                    omega = math.copysign(0.055, omega)
                self.publish(0.0, omega)
                return

            if self.state == "APPROACH":
                # APPROACH_MISSING_FRAMES_V3
                # Only count distinct camera frames.

                if elapsed >= args.max_approach_sec:
                    self.transition(
                        "STOP", "approach maximum time reached")
                    return

                token = result.frame_token
                if token is None:
                    self.transition(
                        "FAIL", "camera seq unavailable")
                    return

                if token != self.approach_last_frame:
                    self.approach_last_frame = token
                    self.approach_last_new_frame_at = now

                    if visible:
                        if self.approach_missing_frames:
                            self.get_logger().info(
                                "APPROACH: Tag0 recovered, reset counter")
                        self.approach_missing_frames = 0
                        self.missing_since = None
                    else:
                        if self.approach_missing_frames == 0:
                            self.missing_since = now

                        self.approach_missing_frames += 1

                        self.get_logger().warn(
                            "APPROACH: Tag0 missing %d/%d frames" %
                            (self.approach_missing_frames,
                             args.loss_frames))

                # Abort if detector frames stop updating.
                if now - self.approach_last_new_frame_at >= 0.75:
                    self.transition(
                        "FAIL", "camera frames stopped updating")
                    return

                # Stop after N consecutive missing frames.
                if self.approach_missing_frames >= args.loss_frames:
                    self.transition(
                        "STOP",
                        "Tag0 absent for %d consecutive NEW frames" %
                        args.loss_frames)
                    return

                # Brief, slower straight motion during Tag loss.
                if self.approach_missing_frames > 0:
                    if (self.missing_since is None or
                        now - self.missing_since >= args.max_blind_sec):
                        self.transition(
                            "STOP", "maximum blind time reached")
                        return

                    self.publish(
                        min(args.forward_speed, 0.035), 0.0)
                    return

                if not visible:
                    self.publish()
                    return

                # Normal visual servoing while Tag0 is visible.
                if abs(bearing) > math.radians(14.0):
                    omega = clamp(
                        1.0 * bearing, -0.18, 0.18)
                    self.publish(0.0, omega)
                    motion = "correcting heading, vx=0"
                else:
                    omega = clamp(
                        0.8 * bearing, -0.16, 0.16)
                    self.publish(args.forward_speed, omega)
                    motion = "moving vx=%.3f" % args.forward_speed

                if now - self.last_info_at >= 1.0:
                    self.last_info_at = now
                    self.get_logger().info(
                        "APPROACH: %s, bearing=%+.1f deg" %
                        (motion, math.degrees(bearing)))
                return

        def safe_stop(self):
            for _ in range(8):
                if rclpy.ok():
                    self.publish()
                time.sleep(0.04)
            self.poller.stop()

    rclpy.init(args=None)
    node = None
    try:
        node = TagFollower()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    except Exception as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.safe_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
