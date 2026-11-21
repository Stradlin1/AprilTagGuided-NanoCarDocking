#!/usr/bin/env python3
"""空城计云台四档外参标定。网页经 Nano SSH 转发访问。"""

import argparse
import hmac
import json
import math
import secrets
import shutil
import subprocess
import tempfile
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np


# Each entry is (pan µs, tilt µs, output directory).
POSES = {
    '0,0': (2000, 750, 'pose_0_0'),
    '0,1': (2000, 1500, 'pose_0_1'),
    '1,0': (500, 750, 'pose_1_0'),
    '-1,0': (2500, 750, 'pose_minus1_0'),
}
CAPTURE_SIZE = (1920, 1080)
PREVIEW_SIZE = (800, 450)
PAN_PIN = 33
TILT_PIN = 18
PERIOD = 0.020
TILT_MOVE_SECONDS = 1.2
SETTLE_SECONDS = 2.0


def solve(board, pixels, K, D, T_body_board, max_error=2.0):
    board = np.asarray(board, np.float64)
    pixels = np.asarray(pixels, np.float64)
    if len(board) < 6 or pixels.shape != (len(board), 2):
        raise ValueError('Need at least 6 paired points')
    if not np.isfinite(board).all() or not np.isfinite(pixels).all():
        raise ValueError('Nonfinite points')
    if np.linalg.matrix_rank(board[:, :2] - board[:, :2].mean(0)) < 2:
        raise ValueError('Points must span both grid directions')
    if np.ptp(board[:, 2]) > 1e-8 or abs(board[0, 2]) > 1e-8:
        raise ValueError('Board points must have z=0')
    solutions = cv2.solvePnPGeneric(board, pixels, K, D, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for rv, tv in zip(solutions[1], solutions[2]):
        ok, rv, tv = cv2.solvePnP(board, pixels, K, D, rv.copy(), tv.copy(),
                                True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        R = cv2.Rodrigues(rv)[0]
        if np.any((board @ R.T + tv.reshape(1, 3))[:, 2] <= 0):
            continue
        T_camera_board = np.eye(4)
        T_camera_board[:3, :3] = R
        T_camera_board[:3, 3] = tv.ravel()
        T_body_camera = T_body_board @ np.linalg.inv(T_camera_board)
        # Camera must be on the positive-normal, printed/front side of the board.
        camera_in_board = np.linalg.inv(T_camera_board)[:3, 3]
        if camera_in_board[2] <= 0:
            continue
        projected = cv2.projectPoints(board, rv, tv, K, D)[0].reshape(-1, 2)
        errors = np.linalg.norm(projected - pixels, axis=1)
        candidates.append((float(np.sqrt(np.mean(errors**2))), T_body_camera,
                           projected, errors))
    candidates.sort(key=lambda x: x[0])
    if not candidates:
        raise ValueError('无正面有效解：请核对A/U/V方向、棋盘朝向和内参')
    best = candidates[0]
    if best[0] > max_error:
        raise ValueError('Reprojection RMSE %.3f px exceeds threshold %.3f' % (best[0], max_error))
    return best, candidates


def detect(frame, pattern):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(gray, pattern,
        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
    return ok, corners


def reorder(pattern, chosen, square):
    """Return physical board XY for EVERY detected corner using selected A,U,V."""
    cols, rows = pattern
    grid = np.array([[i, j] for j in range(rows) for i in range(cols)], float)
    a, u, v = grid[chosen]
    du, dv = u-a, v-a
    limits = np.array([cols-1, rows-1])
    boundary = [np.all((q == 0) | (q == limits)) for q in (a,u,v)]
    if not all(boundary) or len(set(chosen)) != 3 or np.dot(du, dv) != 0:
        raise ValueError('请选择矩形内角点阵列的三个外角：A、与A相邻的U端、另一相邻的V端。')
    eu, ev = du/np.linalg.norm(du), dv/np.linalg.norm(dv)
    xy = np.column_stack(((grid-a)@eu, (grid-a)@ev))*square
    return np.column_stack((xy, np.zeros(len(xy))))


def pixel_to_ground(pixel, Tbc, K, D, ground_z=0.):
    ray = np.r_[cv2.undistortPoints(np.array(pixel, float).reshape(1,1,2),K,D).ravel(),1.]
    direction = Tbc[:3,:3]@ray
    origin = Tbc[:3,3]
    if abs(direction[2]) < 1e-9:
        raise ValueError('视线与地面平行')
    distance = (ground_z-origin[2])/direction[2]
    if distance <= 0:
        raise ValueError('该像素视线不与前方地面相交')
    return origin+distance*direction


def load_intrinsics(path):
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        fs.release()
        raise ValueError(f'无法打开内参 YAML：{path}')
    try:
        K = fs.getNode('camera_matrix').mat()
        D = fs.getNode('dist_coeffs').mat()
        size = tuple(fs.getNode(key).real() for key in ('image_width', 'image_height'))
    finally:
        fs.release()
    if size != CAPTURE_SIZE:
        raise ValueError(f'要求 1920×1080 内参，YAML 记录为 {size}')
    if K is None or K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError('camera_matrix 无效')
    if D is None or D.size not in (4, 5, 8, 12, 14) or not np.isfinite(D).all():
        raise ValueError('dist_coeffs 无效')
    return K, D.reshape(-1)


class Camera:
    def __init__(self, source):
        self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError('无法打开相机。先停止占用相机的内参或旧外参程序。')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURE_SIZE[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURE_SIZE[1])
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame = None
        self.frame_time = 0.0
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
        if not self.ready.wait(5):
            self.close()
            raise RuntimeError('相机未返回画面，请检查设备序号')

    def read_loop(self):
        while not self.stop.is_set():
            started = time.monotonic()
            ok, frame = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = frame
                    self.frame_time = started
                self.ready.set()
            else:
                self.stop.wait(.05)

    def get(self, not_before=0.0):
        with self.lock:
            if self.frame is None or time.monotonic() - self.frame_time > 3:
                raise ValueError('相机画面中断，请检查采集进程')
            if self.frame_time < not_before:
                raise ValueError('正在等云台停稳后的新画面，请稍等再拍')
            return self.frame

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        if not self.thread.is_alive():
            self.cap.release()


class Gimbal:
    def __init__(self):
        try:
            import Jetson.GPIO as GPIO
        except ImportError as exc:
            raise RuntimeError('缺少 Jetson.GPIO，请用原云台程序的 Python 环境启动') from exc

        busybox = shutil.which('busybox')
        devmem = shutil.which('devmem')
        self.devmem = [busybox, 'devmem'] if busybox else None
        if busybox:
            applets = subprocess.check_output([busybox, '--list'], text=True, timeout=2).split()
            if 'devmem' not in applets:
                self.devmem = None
        if self.devmem is None and devmem:
            self.devmem = [devmem]
        if self.devmem is None:
            raise RuntimeError('未找到 busybox devmem 或 devmem，无法配置水平轴 PE6')

        self.gpio = GPIO
        self.stop = threading.Event()
        self.tilt_thread = None
        self.tilt_finished_at = 0.0
        self.pan_pwm = None
        self.pan_started = False
        self.error = None
        self.pins = []
        try:
            GPIO.setmode(GPIO.BOARD)
            GPIO.setup(PAN_PIN, GPIO.OUT)
            self.pins.append(PAN_PIN)
            GPIO.setup(TILT_PIN, GPIO.OUT, initial=GPIO.LOW)
            self.pins.append(TILT_PIN)
            self.pan_pwm = GPIO.PWM(PAN_PIN, 50)
        except Exception:
            self.close()
            raise

    def clear_pan_gpio(self):
        devmem = self.devmem + ['0x6000d100', '32']
        old = int(subprocess.check_output(devmem, timeout=2).strip(), 16)
        if old & 0x40:
            subprocess.check_call(devmem + [hex(old & ~0x40)], timeout=2)
        actual = int(subprocess.check_output(devmem, timeout=2).strip(), 16)
        if actual & 0x40:
            raise RuntimeError('水平轴 PE6 GPIO 清位失败')

    def move(self, pan_us, tilt_us):
        if self.tilt_thread is not None and self.tilt_thread.is_alive():
            raise ValueError('云台仍在运动，请稍等')
        if self.error:
            raise RuntimeError(self.error)

        duty = pan_us / 200.0
        if not self.pan_started:
            self.pan_pwm.start(duty)
            self.pan_started = True
            self.clear_pan_gpio()
        else:
            self.pan_pwm.ChangeDutyCycle(duty)
        self.tilt_finished_at = 0.0
        self.tilt_thread = threading.Thread(target=self.send_tilt, args=(tilt_us,), daemon=True)
        self.tilt_thread.start()

    def send_tilt(self, width_us):
        deadline = time.monotonic() + TILT_MOVE_SECONDS
        try:
            while not self.stop.is_set() and time.monotonic() < deadline:
                frame_start = time.perf_counter()
                self.gpio.output(TILT_PIN, self.gpio.HIGH)
                try:
                    pulse_end = time.perf_counter() + width_us / 1_000_000
                    while time.perf_counter() < pulse_end:
                        pass
                finally:
                    self.gpio.output(TILT_PIN, self.gpio.LOW)
                self.stop.wait(max(0.0, frame_start + PERIOD - time.perf_counter()))
        except Exception as exc:
            self.error = f'俯仰 PWM 失败：{exc}'
        finally:
            self.tilt_finished_at = time.monotonic()

    def close(self):
        self.stop.set()
        if self.tilt_thread is not None:
            self.tilt_thread.join()
        try:
            if self.pan_pwm is not None:
                self.pan_pwm.stop()
        finally:
            try:
                if TILT_PIN in self.pins:
                    self.gpio.output(TILT_PIN, self.gpio.LOW)
            finally:
                if self.pins:
                    self.gpio.cleanup(self.pins)


class App:
    def __init__(self, reader, K, D, pattern, square, output, with_gimbal):
        self.reader = reader
        self.K, self.D = K, D
        self.pattern = pattern
        self.square = square
        self.output = Path(output)
        self.with_gimbal = with_gimbal
        self.gimbal = None
        self.lock = threading.RLock()
        self.pose = None
        self.ready_at = 0.0
        self.version = 0
        self.closed = False
        self.frame = self.corners = self.Tbc = None

    def current(self, not_before=0.0):
        frame = self.frame if self.frame is not None else self.reader(not_before)
        if frame.shape[1::-1] != CAPTURE_SIZE:
            h, w = frame.shape[:2]
            raise ValueError(f'实际画面为 {w}×{h}，内参要求 1920×1080')
        return frame

    def state(self):
        with self.lock:
            hardware_error = self.gimbal.error if self.gimbal is not None else None
            settling = max(0.0, self.stable_after() - time.monotonic())
            if self.gimbal is not None and self.gimbal.tilt_thread is not None:
                if self.gimbal.tilt_thread.is_alive():
                    settling = max(.1, settling)
            return dict(pose=self.pose, settling=settling, version=self.version,
                        frozen=self.frame is not None, error=hardware_error,
                        offline=not self.with_gimbal)

    def stable_after(self):
        if self.gimbal is not None and self.gimbal.tilt_finished_at:
            return max(self.ready_at, self.gimbal.tilt_finished_at + SETTLE_SECONDS - TILT_MOVE_SECONDS)
        return self.ready_at

    def reset_photo(self):
        self.frame = self.corners = self.Tbc = None
        self.version += 1

    def require_current(self, data, require_photo=False):
        if self.pose is None:
            raise ValueError('请先点选云台档位')
        if data.get('version') != self.version:
            raise ValueError('档位或照片已变更，请重新拍照')
        if require_photo and self.frame is None:
            raise ValueError('请先拍照')
        state = self.state()
        if state['error']:
            raise RuntimeError(state['error'])
        if state['settling']:
            raise ValueError('云台还在运动或等待稳定')

    def close(self):
        with self.lock:
            self.closed = True
            if self.gimbal is not None:
                self.gimbal.close()

    def post(self, path, data):
        with self.lock:
            if self.closed:
                raise RuntimeError('服务正在退出')
            if path == '/pose':
                pose = data.get('pose')
                if not isinstance(pose, str) or pose not in POSES:
                    raise ValueError('无效档位')
                state = self.state()
                if state['error']:
                    raise RuntimeError(state['error'])
                if state['settling']:
                    raise ValueError('云台正在切档，请等待完成')
                self.reset_photo()
                self.pose = None
                if self.with_gimbal:
                    if self.gimbal is None:
                        self.gimbal = Gimbal()
                    try:
                        self.gimbal.move(*POSES[pose][:2])
                    except Exception:
                        failed_gimbal, self.gimbal = self.gimbal, None
                        failed_gimbal.close()
                        raise
                self.pose = pose
                self.ready_at = time.monotonic() + SETTLE_SECONDS if self.with_gimbal else 0.0
                return self.state()

            self.require_current(data, require_photo=path in ('/solve', '/verify'))
            if path == '/reset':
                self.reset_photo()
                return self.state()

            if path == '/capture':
                self.reset_photo()
                frame = self.current(self.stable_after())
                found, corners = detect(frame, self.pattern)
                if not found:
                    cols, rows = self.pattern
                    raise ValueError(f'未检测到完整棋盘，请让 {cols}×{rows} 内角点清晰入镜')
                self.frame = frame
                self.corners = corners.reshape(-1, 2)
                return dict(version=self.version, corners=self.corners.tolist())

            if path == '/solve':
                return self.save_result(data)

            if path == '/verify':
                if self.Tbc is None:
                    raise ValueError('请先执行计算')
                pixel = np.asarray(data['pixel'], float)
                if pixel.shape != (2,) or not np.isfinite(pixel).all():
                    raise ValueError('地面点无效')
                if not (0 <= pixel[0] < CAPTURE_SIZE[0] and 0 <= pixel[1] < CAPTURE_SIZE[1]):
                    raise ValueError('地面点超出画面')
                point = pixel_to_ground(pixel, self.Tbc, self.K, self.D)
                return dict(x_cm=float(point[0] * 100), y_cm=float(point[1] * 100))
            raise ValueError('未知操作')

    def save_result(self, data):
        if self.Tbc is not None:
            raise ValueError('本张照片已保存，请重新拍照后再计算')
        chosen = data['chosen']
        if (not isinstance(chosen, list) or len(chosen) != 3 or
                any(type(i) is not int or not 0 <= i < len(self.corners) for i in chosen)):
            raise ValueError('A/U/V 选点无效')
        measurements = np.array([float(data[key]) for key in ('x', 'y', 'z', 'yaw')])
        if not np.isfinite(measurements).all():
            raise ValueError('请输入有限数字')
        board = reorder(self.pattern, chosen, self.square)
        yaw = np.deg2rad(measurements[3])
        board_up = np.array([0., 0., 1.])
        board_across = np.array([np.cos(yaw), np.sin(yaw), 0.])
        T_body_board = np.eye(4)
        T_body_board[:3, :3] = np.column_stack((board_up, board_across, np.cross(board_up, board_across)))
        T_body_board[:3, 3] = measurements[:3] / 100
        pixels = self.corners.astype(float)
        (rmse, Tbc, projected, errors), candidates = solve(board, pixels, self.K, self.D, T_body_board)
        ambiguous = any(abs(c[0] - rmse) < .2 and np.linalg.norm(c[1] - Tbc) > .01 for c in candidates[1:])
        forward = Tbc[:3, 2]
        pan_us, tilt_us, pose_dir = POSES[self.pose]
        inverse = np.linalg.inv(Tbc)
        result = dict(
            gimbal_pose=self.pose, pan_us=pan_us, tilt_us=tilt_us, offline=not self.with_gimbal,
            T_body_camera=Tbc.tolist(), T_camera_body=inverse.tolist(),
            convention='p_body=T_body_camera@p_camera; body x forward,y left,z up; optical x right,y down,z forward',
            body_origin='ground projection of fixed lift base centre', length_unit='metre',
            camera_matrix=self.K.tolist(), distortion_coefficients=self.D.tolist(),
            image_size_wh=list(CAPTURE_SIZE), board_mode='vertical_u_up_v_horizontal',
            pattern_size=list(self.pattern), square_size_m=self.square, T_body_board=T_body_board.tolist(),
            chosen_AUV_detected_indices=chosen, board_points_m=board.tolist(), image_points_px=pixels.tolist(),
            rmse_px=rmse, point_errors_px=errors.tolist(), planar_ambiguity_warning=ambiguous,
            candidate_rmse_px=[c[0] for c in candidates], camera_position_body_m=Tbc[:3, 3].tolist(),
            optical_heading_deg=float(np.degrees(np.arctan2(forward[1], forward[0]))),
            optical_elevation_deg=float(np.degrees(np.arctan2(forward[2], np.hypot(*forward[:2])))),
        )
        root = self.output / ('offline' if not self.with_gimbal else '') / pose_dir
        root.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        target = root / stamp
        # Make a result visible only after all four files are written successfully.
        with tempfile.TemporaryDirectory(prefix='.pending_', dir=root) as pending:
            pending = Path(pending)
            overlay = self.frame.copy()
            for uv, pr in zip(pixels, projected):
                cv2.circle(overlay, tuple(np.round(uv).astype(int)), 3, (0, 0, 255), -1)
                cv2.drawMarker(overlay, tuple(np.round(pr).astype(int)), (0, 255, 0),
                               cv2.MARKER_CROSS, 8, 1)
            for name, img in (('camera.png', self.frame), ('reprojection.png', overlay)):
                if not cv2.imwrite(str(pending / name), img):
                    raise OSError('保存图片失败')
            np.savez(str(pending / 'extrinsics.npz'), T_body_camera=Tbc, T_camera_body=inverse,
                     K=self.K, D=self.D, gimbal_pose=self.pose, pan_us=pan_us, tilt_us=tilt_us)
            (pending / 'extrinsics.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
            pending.rename(target)
        self.Tbc = Tbc
        return {
            '档位': self.pose, '保存目录': str(target.resolve()),
            '相机位置_前左高_cm': (Tbc[:3, 3] * 100).tolist(),
            '光轴朝向_deg': result['optical_heading_deg'],
            '光轴仰角_deg': result['optical_elevation_deg'],
            '重投影RMSE_px': rmse, '平面解歧义警告': ambiguous,
        }


HTML = '''<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer">
<title>空城计 · 云台外参标定</title>
<style>
body{font:16px/1.5 system-ui,sans-serif;color:#172233;background:#f3f5f7;max-width:900px;margin:24px auto;padding:0 16px}
section{background:white;border:1px solid #d6dce4;border-radius:8px;padding:16px;margin:12px 0}
button,input{font:inherit} button{padding:6px 12px;margin:3px;cursor:pointer} button:disabled{cursor:default}
button[aria-pressed="true"]{background:#1659a4;color:white;border:1px solid #1659a4}
label{display:inline-block;margin:5px}input{width:92px}canvas{display:block;width:100%;max-width:800px;background:#172233}
#status,#message{white-space:pre-wrap}pre{white-space:pre-wrap;overflow-wrap:anywhere}
</style>
<h1>云台外参标定</h1>
<section>
  <div id="poses">
    <button data-pose="0,0">(0,0)</button>
    <button data-pose="0,1">(0,1)</button>
    <button data-pose="1,0">(1,0)</button>
    <button data-pose="-1,0">(-1,0)</button>
  </div>
  <p id="status" role="status">正在连接…</p>
  <button id="capture">拍照并检测角点</button>
  <button id="reset">重新预览</button>
  <button id="undo">撤销选点</button>
  <canvas id="canvas" width="800" height="450" aria-label="相机预览与角点"></canvas>
  <p id="message" role="status"></p>
</section>
<section>
  <p>棋盘竖直，全部内角点入镜。拍照后依次点 A、U、V：A 在底行一端，U 在 A 正上方，V 在底行另一端。选点顺序须使 A→U × A→V 的方向朝相机。</p>
  <p>填写 A 相对固定升降机底座中心地面垂足的坐标。前、左、上为正。A→V 朝前为 0°，朝左为 +90°，朝后为 180°，朝右为 −90°。</p>
  <label>A 前向 cm <input id="x" type="number" step="any"></label>
  <label>A 左向 cm <input id="y" type="number" step="any"></label>
  <label>A 高度 cm <input id="z" type="number" step="any"></label>
  <label>A→V 方向 ° <input id="yaw" type="number" step="any"></label>
  <button id="solve">计算并保存本档</button>
  <pre id="result"></pre>
</section>
<script>
const byId = id => document.getElementById(id);
const token = new URLSearchParams(location.search).get('key');
const canvas = byId('canvas');
const ctx = canvas.getContext('2d');
const poses = [...document.querySelectorAll('[data-pose]')];
const fields = ['x', 'y', 'z', 'yaw'];
const scaleX = canvas.width / 1920;
const scaleY = canvas.height / 1080;
let state = null;
let photoVersion = null;
let points = [];
let chosen = [];
let saved = false;
let image = null;
let busy = false;
let epoch = 0;

function message(text) { byId('message').textContent = text; }

function displayState() {
  const moving = Boolean(state?.settling);
  const ready = Boolean(state?.pose && !moving && !state.error);
  byId('status').textContent = state?.error || (state?.pose
    ? (state.offline ? '离线档位 ' : '当前档位 ') + state.pose + (moving ? ' · 等待云台稳定' : ' · 可以拍照')
    : '请选择要标定的档位');
  for (const button of poses) {
    button.disabled = !state || busy || moving || Boolean(state.error);
    button.setAttribute('aria-pressed', String(state?.pose === button.dataset.pose));
  }
  byId('capture').disabled = !ready || busy;
  byId('reset').disabled = !ready || busy || !state.frozen;
  byId('undo').disabled = busy || saved || !chosen.length;
  byId('solve').disabled = !ready || busy || saved || chosen.length !== 3;
}

async function request(path, data) {
  const headers = {'X-Calibration-Key': token || ''};
  const options = {headers, cache: 'no-store'};
  if (data !== undefined) {
    headers['Content-Type'] = 'application/json';
    options.method = 'POST';
    options.body = JSON.stringify(data);
  }
  const response = await fetch(path, options);
  if (!response.ok) {
    const error = await response.json();
    throw Error(error.error);
  }
  return response.headers.get('Content-Type').startsWith('image/')
    ? response.blob() : response.json();
}

function clearPhoto() {
  photoVersion = null;
  points = [];
  chosen = [];
  saved = false;
  byId('result').textContent = '';
}

function draw() {
  if (!image) {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    return;
  }
  ctx.drawImage(image, 0, 0);
  points.forEach(([x, y], index) => {
    const u = (x + .5) * scaleX - .5;
    const v = (y + .5) * scaleY - .5;
    const selection = chosen.indexOf(index);
    ctx.fillStyle = selection >= 0 ? '#ff4949' : '#2aff66';
    ctx.beginPath();
    ctx.arc(u, v, selection >= 0 ? 4 : 2, 0, 2 * Math.PI);
    ctx.fill();
    if (selection >= 0) {
      ctx.font = 'bold 16px system-ui';
      ctx.fillText('AUV'[selection], u + 7, v - 6);
    }
  });
}

async function refreshFrame(expectedVersion, expectedEpoch) {
  const blob = await request('/frame.jpg?version=' + expectedVersion);
  const url = URL.createObjectURL(blob);
  try {
    const next = new Image();
    await new Promise((resolve, reject) => {
      next.onload = resolve;
      next.onerror = reject;
      next.src = url;
    });
    if (epoch === expectedEpoch && state?.version === expectedVersion) {
      image = next;
      draw();
    }
  } finally {
    URL.revokeObjectURL(url);
  }
}

async function poll() {
  const revision = epoch;
  try {
    if (!token) return;
    if (!busy) {
      const next = await request('/state');
      if (epoch === revision && !busy) {
        if (photoVersion !== null && photoVersion !== next.version) {
          clearPhoto();
          image = null;
          draw();
          message('档位或照片已更新，请重新拍照。');
        }
        state = next;
        displayState();
        if (photoVersion === null) await refreshFrame(next.version, revision);
      }
    }
  } catch (error) {
    if (epoch === revision && !busy) message(error.message);
  } finally {
    if (token) setTimeout(poll, 300);
  }
}

async function act(callback) {
  if (busy) return;
  busy = true;
  epoch++;
  displayState();
  try {
    await callback();
  } catch (error) {
    message(error.message);
  } finally {
    busy = false;
    displayState();
  }
}

for (const button of poses) {
  button.onclick = () => act(async () => {
    state = await request('/pose', {pose: button.dataset.pose});
    clearPhoto();
    for (const field of fields) byId(field).value = '';
    image = null;
    draw();
    message(state.offline ? '已选择离线档位。' : '已下发档位，停稳后拍照。');
  });
}

byId('capture').onclick = () => act(async () => {
  const oldVersion = state.version;
  clearPhoto();
  const captured = await request('/capture', {version: oldVersion});
  photoVersion = captured.version;
  state.version = captured.version;
  state.frozen = true;
  image = null;
  await refreshFrame(photoVersion, epoch);
  points = captured.corners;
  draw();
  message('依次点击 A、U、V。');
});

byId('reset').onclick = () => act(async () => {
  state = await request('/reset', {version: state.version});
  clearPhoto();
  image = null;
  draw();
  message('已恢复预览。');
});

byId('undo').onclick = () => {
  chosen.pop();
  draw();
  displayState();
  message('下一点：' + 'AUV'[chosen.length]);
};

canvas.onclick = event => {
  if (busy || photoVersion === null || !image) return;
  const box = canvas.getBoundingClientRect();
  const sx = (event.clientX - box.left) * canvas.width / box.width;
  const sy = (event.clientY - box.top) * canvas.height / box.height;
  if (saved) {
    act(async () => {
      const pixel = [(sx + .5) / scaleX - .5, (sy + .5) / scaleY - .5];
      const r = await request('/verify', {version: photoVersion, pixel});
      message('地面点：前向 ' + r.x_cm.toFixed(2) + ' cm，左向 ' + r.y_cm.toFixed(2) + ' cm。');
    });
    return;
  }
  if (chosen.length === 3) return;
  let best = -1;
  let distance = 15;
  points.forEach(([x, y], i) => {
    const d = Math.hypot((x + .5) * scaleX - .5 - sx, (y + .5) * scaleY - .5 - sy);
    if (d < distance) { best = i; distance = d; }
  });
  if (best < 0 || chosen.includes(best)) {
    message('请点另一个绿色内角点。');
    return;
  }
  chosen.push(best);
  draw();
  displayState();
  message(chosen.length === 3 ? '填写实测数据后计算。' : '下一点：' + 'AUV'[chosen.length]);
};

byId('solve').onclick = () => act(async () => {
  const data = {version: photoVersion, chosen};
  for (const field of fields) {
    const value = byId(field).value.trim();
    if (!value || !Number.isFinite(Number(value))) throw Error('请填完四项实测参数。');
    data[field] = Number(value);
  }
  const result = await request('/solve', data);
  byId('result').textContent = JSON.stringify(result, null, 2);
  saved = true;
  message('已保存本档。可点击已实测的地面点核对，再选择下一个档位。');
});

if (token) {
  displayState();
  poll();
} else {
  displayState();
  message('请复制 Nano 终端打印的完整网页地址，保留 key 参数。');
}
</script>
</html>'''


def handler(app, token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def send(self, status, body, mime='application/json; charset=utf-8'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Referrer-Policy', 'no-referrer')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def authorized(self):
            host = self.headers.get('Host', '')
            origin = self.headers.get('Origin')
            key = self.headers.get('X-Calibration-Key', '').encode('utf-8')
            if (host.split(':', 1)[0] not in ('127.0.0.1', 'localhost') or
                    origin not in (None, 'http://' + host) or
                    not hmac.compare_digest(key, token.encode('ascii'))):
                self.send(403, {'error': '请从 SSH 转发打开终端显示的完整网址'})
                return False
            return True

        def do_GET(self):
            path, _, query = self.path.partition('?')
            if path == '/':
                return self.send(200, HTML.encode('utf-8'), 'text/html; charset=utf-8')
            if not self.authorized():
                return
            try:
                if path == '/state':
                    return self.send(200, app.state())
                if path == '/frame.jpg':
                    with app.lock:
                        if query != 'version=' + str(app.version):
                            raise ValueError('画面已变化')
                        frame = app.current()
                    shown = cv2.resize(frame, PREVIEW_SIZE, interpolation=cv2.INTER_AREA)
                    ok, jpeg = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, 60])
                    if not ok:
                        raise ValueError('图像编码失败')
                    return self.send(200, jpeg.tobytes(), 'image/jpeg')
                self.send(404, {'error': '不存在'})
            except (ValueError, RuntimeError, cv2.error) as exc:
                self.send(400, {'error': str(exc)})

        def do_POST(self):
            if not self.authorized():
                return
            try:
                if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                    raise ValueError('需要 JSON 请求')
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 10000:
                    raise ValueError('无效请求长度')
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError('无效参数')
                self.send(200, app.post(self.path, data))
            except (ValueError, RuntimeError, KeyError, TypeError, IndexError, OSError,
                    subprocess.SubprocessError, cv2.error) as exc:
                self.send(400, {'error': str(exc)})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', default='0')
    parser.add_argument('--port', type=int, default=8081)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--intrinsics', type=Path,
                        default=Path(__file__).resolve().parent.parent / 'cam_usb_correct_python' / 'camera_params.yaml')
    parser.add_argument('--image', type=Path, help='使用 1920×1080 图片离线标定，禁用云台')
    parser.add_argument('--output', default='result_vertical')
    parser.add_argument('--cols', type=int, default=9)
    parser.add_argument('--rows', type=int, default=6)
    parser.add_argument('--square-mm', type=float, default=25.)
    args = parser.parse_args()
    if min(args.cols, args.rows) < 3 or not math.isfinite(args.square_mm) or args.square_mm <= 0:
        parser.error('棋盘参数无效')

    K, D = load_intrinsics(args.intrinsics)
    camera = None
    app = None
    try:
        if args.image:
            image = cv2.imread(str(args.image))
            if image is None:
                raise ValueError('无法读取离线图片')

            def reader(_not_before):
                return image
        else:
            source = int(args.camera) if args.camera.isdigit() else args.camera
            camera = Camera(source)
            reader = camera.get
        app = App(reader, K, D, (args.cols, args.rows), args.square_mm / 1000,
                  args.output, with_gimbal=args.image is None)
        app.current()
        token = secrets.token_urlsafe(18)
        with ThreadingHTTPServer((args.host, args.port), handler(app, token)) as server:
            print(f'Windows 浏览器打开 http://127.0.0.1:{server.server_port}/?key={token}', flush=True)
            print(f'内参：{args.intrinsics.resolve()} · 输出：{Path(args.output).resolve()}', flush=True)
            if args.image:
                print('离线模式，云台不会动作。', flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if app is not None:
                app.close()
        finally:
            if camera is not None:
                camera.close()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, OSError, cv2.error) as exc:
        print(f'启动或退出失败：{exc}', flush=True)
        raise SystemExit(1)