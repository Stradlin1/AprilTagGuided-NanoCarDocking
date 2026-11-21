#!/usr/bin/env python3
"""CarDemo browser camera intrinsics calibration; no GUI/Flask required."""
import argparse
import json
import threading
import time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import numpy as np


CAPTURE_SIZE = (1920, 1080)
DETECTION_SIZE = (960, 540)
PATTERN = (9, 6)
DETECT_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
REFINE_CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, .01)

PAGE = '''<!doctype html><meta charset="utf-8"><title>CarDemo 内参标定</title>
<style>body{font:18px sans-serif;max-width:1920px;margin:24px auto;background:#18202b;color:#eee}img{width:100%;max-width:800px}button,a{font-size:18px;margin:8px;padding:10px}pre{white-space:pre-wrap}</style>
<h2>CarDemo 相机内参标定</h2><img src="/stream"><p>采集与标定：1920×1080。<br>棋盘：9×6 内角点（10×7 个方格），方格边长 25 mm。</p>
<button onclick="act('capture')">采集一张</button><button onclick="act('calibrate')">执行标定</button><button onclick="act('toggle')">切换去畸变</button><button onclick="act('undo')">撤销上一张</button><a href="/params">下载 YAML</a><pre id="status"></pre><pre id="message"></pre>
<script>async function act(a){try{let r=await fetch('/'+a,{method:'POST'});document.getElementById('message').textContent=(await r.json()).message}catch(e){document.getElementById('message').textContent=e}}
setInterval(async()=>{try{document.getElementById('status').textContent=JSON.stringify(await(await fetch('/status')).json(),null,2)}catch(e){}},1000)</script>'''


class Camera:
    def __init__(self, args):
        self.lock = threading.RLock()
        self.cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURE_SIZE[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURE_SIZE[1])
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        preview_height = round(args.preview_width * CAPTURE_SIZE[1] / CAPTURE_SIZE[0])
        self.preview_size = (args.preview_width, preview_height)
        self.preview_scale = np.divide(self.preview_size, CAPTURE_SIZE)
        self.preview_fps = args.preview_fps
        self.preview_quality = args.preview_quality
        self.source_size = None
        if not self.cap.isOpened():
            raise RuntimeError('无法打开摄像头，请先退出 ffplay 或其他占用摄像头的程序')
        self.path = Path(args.output).resolve()
        self.obj = np.zeros((54, 3), np.float32)
        self.obj[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2) * 25.0
        self.images, self.objects = [], []
        self.jpeg = None
        self.corners = None
        self.size = None
        self.stamp = 0
        self.K = self.D = self.rms = None
        self.undistort = False
        self.error = ''
        self.condition = threading.Condition(self.lock)
        self.jpeg_ready = threading.Condition(self.lock)
        self.frame = None
        self.frame_id = 0
        self.detected_id = 0
        self.last_saved_id = 0
        self.overlay = None
        self.metrics = {}
        self.calibrating = False
        self.fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.fourcc_text = ''.join(chr((self.fourcc >> (8*i)) & 255) for i in range(4))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.stop = threading.Event()

    def run(self):
        # Only this thread accesses VideoCapture. Consumers use the latest frame.
        while not self.stop.is_set():
            start = time.monotonic()
            ok, frame = self.cap.read()
            finished = time.monotonic()
            with self.condition:
                if not ok:
                    self.error = '获取帧失败'
                    self.corners = None
                    self.frame = self.jpeg = None
                    self.condition.wait(.1)
                    continue
                self.source_size = (frame.shape[1], frame.shape[0])
                if self.source_size != CAPTURE_SIZE:
                    self.error = f'要求1920x1080，实际{self.source_size}；请检查相机模式'
                    self.corners = None
                    self.frame = self.jpeg = None
                    self.condition.wait(.1)
                    continue
                self.error = ''
                self.size = self.source_size
                self.frame = frame
                self.frame_id += 1
                self.frame_time = finished
                self.metrics['read_decode_ms'] = round((finished-start)*1000, 1)
                self.condition.notify_all()

    def detect(self):
        last = 0
        next_full_search = 0.0
        while not self.stop.is_set():
            with self.condition:
                self.condition.wait_for(lambda: self.stop.is_set() or (self.frame is not None and self.frame_id != last), timeout=.5)
                if self.stop.is_set():
                    return
                if self.frame is None or self.frame_id == last:
                    continue
                frame, last, stamp = self.frame, self.frame_id, self.frame_time
            start = time.monotonic()
            small = cv2.resize(frame, DETECTION_SIZE, interpolation=cv2.INTER_AREA)
            small_gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(
                small_gray, PATTERN, DETECT_FLAGS | cv2.CALIB_CB_FAST_CHECK
            )
            mode = 'reduced'
            if found:
                # OpenCV resize aligns pixel centers. Refine in the original image.
                corners = ((corners + .5) * 2 - .5).astype(np.float32)
            elif start >= next_full_search:
                # A distant or oblique board can lose corners at half scale.
                mode = 'full'
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                found, corners = cv2.findChessboardCorners(gray, PATTERN, DETECT_FLAGS)
                next_full_search = 0.0 if found else time.monotonic() + 1.0
            if found:
                if mode == 'reduced':
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), REFINE_CRITERIA)
            with self.lock:
                if self.frame is None:
                    continue
                self.corners = corners if found else None
                self.detected_id = last
                # Age is measured from acquisition, not completion of detection.
                self.stamp = stamp
                self.overlay = (last, corners) if found else None
                self.metrics['detect_ms'] = round((time.monotonic()-start)*1000, 1)
                self.metrics['detect_mode'] = mode
            interval = .25 if mode == 'full' and found else .1
            self.stop.wait(max(0.0, interval - (time.monotonic() - start)))

    def preview(self):
        last = 0
        cached_K = None
        maps = None
        while not self.stop.is_set():
            with self.condition:
                self.condition.wait_for(lambda: self.stop.is_set() or (self.frame is not None and self.frame_id != last), timeout=.5)
                if self.stop.is_set():
                    return
                if self.frame is None or self.frame_id == last:
                    continue
                frame, last = self.frame, self.frame_id
                K, D, undistort = self.K, self.D, self.undistort
                count = len(self.images)
                valid = self.corners is not None and time.monotonic()-self.stamp < 2
                overlay = self.overlay
            start = time.monotonic()
            shown = cv2.resize(frame, self.preview_size, interpolation=cv2.INTER_AREA)
            if undistort and K is not None:
                if cached_K is not K:
                    preview_K = K.copy()
                    preview_K[:2] *= self.preview_scale[:, None]
                    preview_K[:2, 2] += (self.preview_scale - 1) / 2
                    maps = cv2.initUndistortRectifyMap(
                        preview_K, D, None, preview_K, self.preview_size, cv2.CV_16SC2
                    )
                    cached_K = K
                shown = cv2.remap(shown, maps[0], maps[1], cv2.INTER_LINEAR)
            elif overlay is not None and overlay[0] == last:
                # Avoid drawing stale corners on a different moving frame.
                preview_corners = ((overlay[1] + .5) * self.preview_scale - .5).astype(np.float32)
                cv2.drawChessboardCorners(shown, PATTERN, preview_corners, True)
            cv2.putText(shown, f'Corners: {"YES" if valid else "NO"}  Samples: {count}', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0) if valid else (0, 0, 255), 2)
            ok, encoded = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, self.preview_quality])
            with self.jpeg_ready:
                self.metrics['preview_encode_ms'] = round((time.monotonic()-start)*1000, 1)
                if ok and self.frame is not None:
                    self.jpeg = encoded.tobytes()
                    self.metrics['jpeg_kb'] = round(len(self.jpeg)/1024, 1)
                    self.jpeg_ready.notify_all()
            self.stop.wait(max(0.0, 1 / self.preview_fps - (time.monotonic() - start)))

    def status(self):
        with self.lock:
            return dict(
                preview_resolution=self.preview_size,
                preview_fps_limit=self.preview_fps,
                preview_jpeg_quality=self.preview_quality,
                camera_fourcc=self.fourcc_text,
                timing=self.metrics.copy(),
                source_resolution=self.source_size,
                resolution=self.size,
                corners_found=self.corners is not None and time.monotonic()-self.stamp < 2,
                samples=len(self.images),
                rms_pixels=self.rms,
                undistorted=self.undistort,
                error=self.error,
                output=str(self.path),
            )

    def action(self, action):
        if action == 'calibrate':
            return self.calibrate()
        with self.lock:
            if action == 'capture':
                if self.corners is None or time.monotonic()-self.stamp > 2:
                    raise ValueError('当前没有检测到完整棋盘，请调整位置后再采集')
                if self.last_saved_id == self.detected_id:
                    raise ValueError('这帧已经采集，请移动棋盘并等待新的检测结果')
                self.last_saved_id = self.detected_id
                self.images.append(self.corners.copy())
                self.objects.append(self.obj.copy())
                return f'已采集 {len(self.images)} 张；移动或倾斜棋盘后再采集下一张'
            if action == 'undo':
                if self.images:
                    self.images.pop(); self.objects.pop()
                return f'剩余 {len(self.images)} 张'
            if action == 'toggle':
                if self.K is None:
                    raise ValueError('请先执行标定')
                self.undistort = not self.undistort
                return '去畸变显示已' + ('开启' if self.undistort else '关闭')
            raise ValueError('未知操作')
    def calibrate(self):
        with self.lock:
            if self.calibrating:
                raise ValueError('正在标定，请稍候')
            self.calibrating = True
            images = [x.copy() for x in self.images]
            objects = [x.copy() for x in self.objects]
            size = self.size
        try:
            if len(images) < 5:
                raise ValueError('至少需要5张，建议采集15–25张不同位置和倾角的图像')
            rms, K, D, _, _ = cv2.calibrateCamera(objects, images, size, None, None)
            if not np.isfinite(rms) or not np.isfinite(K).all() or not np.isfinite(D).all():
                raise ValueError('标定结果无效，请重新采集')
            tmp = self.path.with_name(self.path.stem + '.tmp.yaml')
            fs = cv2.FileStorage(str(tmp), cv2.FILE_STORAGE_WRITE)
            if not fs.isOpened():
                raise OSError('无法写入参数文件')
            try:
                fs.write('camera_matrix', K); fs.write('dist_coeffs', D)
                fs.write('image_width', size[0]); fs.write('image_height', size[1])
                fs.write('source_width', CAPTURE_SIZE[0])
                fs.write('source_height', CAPTURE_SIZE[1])
                fs.write('rms', rms); fs.write('sample_count', len(images))
            finally:
                fs.release()
            tmp.replace(self.path)
            with self.lock:
                self.rms, self.K, self.D = float(rms), K, D
            print('RMS:', rms, '\nK:\n', K, '\nD:', D.ravel(), flush=True)
            return f'标定完成，RMS={rms:.4f} 像素；已保存 {self.path}'
        finally:
            with self.lock:
                self.calibrating = False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device', default='/dev/video0')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8082)
    p.add_argument('--output', default='camera_params.yaml')
    p.add_argument('--preview-width', type=int, default=800, metavar='PX', help='预览宽度（160–1920）')
    p.add_argument('--preview-quality', type=int, default=60, metavar='QUALITY', help='预览 JPEG 质量（1–100）')
    p.add_argument('--preview-fps', type=int, default=10, metavar='FPS', help='预览帧率上限（1–30）')
    args = p.parse_args()
    if not 160 <= args.preview_width <= CAPTURE_SIZE[0]:
        p.error('--preview-width 必须在 160–1920 之间')
    if not 1 <= args.preview_quality <= 100:
        p.error('--preview-quality 必须在 1–100 之间')
    if not 1 <= args.preview_fps <= 30:
        p.error('--preview-fps 必须在 1–30 之间')
    camera = Camera(args)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass
        def send(self, content, mime, code=200):
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)
        def do_GET(self):
            if self.path == '/':
                return self.send(PAGE.encode(), 'text/html; charset=utf-8')
            if self.path == '/status':
                return self.send(json.dumps(camera.status(), ensure_ascii=False).encode(), 'application/json; charset=utf-8')
            if self.path == '/params':
                with camera.lock:
                    if not camera.path.exists():
                        return self.send('请先执行标定'.encode(), 'text/plain; charset=utf-8', 404)
                    content = camera.path.read_bytes()
                return self.send(content, 'application/yaml')
            if self.path != '/stream':
                return self.send(b'Not found', 'text/plain', 404)
            self.connection.settimeout(5)
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last_data = None
            try:
                while not camera.stop.is_set():
                    with camera.jpeg_ready:
                        camera.jpeg_ready.wait_for(
                            lambda: camera.stop.is_set() or (
                                camera.jpeg is not None and camera.jpeg is not last_data
                            ),
                            timeout=1,
                        )
                        if camera.stop.is_set():
                            break
                        data = camera.jpeg
                    if data and data is not last_data:
                        last_data = data
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass
        def do_POST(self):
            try:
                message = camera.action(self.path.strip('/'))
                code = 200
            except Exception as e:
                message, code = str(e), 400
            self.send(json.dumps(dict(message=message), ensure_ascii=False).encode(), 'application/json; charset=utf-8', code)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    threads = [threading.Thread(target=worker, daemon=True) for worker in (camera.run, camera.detect, camera.preview)]
    for thread in threads:
        thread.start()
    print(f'浏览器服务端口 {args.port}；参数保存到 {camera.path}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        camera.stop.set()
        server.server_close()
        with camera.condition:
            camera.condition.notify_all()
            camera.jpeg_ready.notify_all()
        for thread in threads:
            thread.join(timeout=3)
        if not threads[0].is_alive():
            camera.cap.release()
if __name__ == '__main__':
    main()