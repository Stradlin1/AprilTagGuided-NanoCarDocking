#!/usr/bin/env python3
"""空城计 C100 竖直棋盘外参标定（无需DISPLAY）。
启动: python3 web_calibrate_vertical.py --camera 0 --port 8081
浏览器打开 http://Nano的IP:8081 。全部计算/采图/结果保存在Nano。
原始内参640x480，9x6内角点，25mm格长。棋盘A/U/V定义见网页。
支持 --image camera.png 作为无摄像头的离线输入。
"""
import argparse
import json
import math
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import cv2
import numpy as np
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



K = np.array([[302.7048929342819, 0, 298.6791162335703],
              [0, 302.2019683382837, 234.9714757570849], [0, 0, 1]], dtype=float)
D = np.array([-.0102244236, -.0589308624, .00455123320, -.0000755530779, .0139455992])


def detect(frame, pattern):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(gray, pattern,
        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
    return ok, corners


def reorder(corners, pattern, chosen, square):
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


def pixel_to_ground(pixel, Tbc, ground_z=0.):
    ray = np.r_[cv2.undistortPoints(np.array(pixel, float).reshape(1,1,2),K,D).ravel(),1.]
    direction = Tbc[:3,:3]@ray
    origin = Tbc[:3,3]
    if abs(direction[2]) < 1e-9:
        raise ValueError('视线与地面平行')
    distance = (ground_z-origin[2])/direction[2]
    if distance <= 0:
        raise ValueError('该像素视线不与前方地面相交')
    return origin+distance*direction


HTML = r'''<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>空城计 · C100外参标定</title><style>
body{font:16px system-ui;background:#f1f5f9;color:#172033;max-width:980px;margin:24px auto;padding:0 16px}section{background:white;padding:18px;border-radius:12px;margin:16px 0}button{padding:10px 15px;margin:4px;background:#1768c5;color:white;border:0;border-radius:7px;cursor:pointer}input{width:100px;padding:8px}canvas{width:100%;max-width:640px;display:block;background:#ddd;cursor:crosshair}label{display:inline-block;margin:8px}pre{white-space:pre-wrap}#status{font-weight:600;color:#164e63}small{color:#526175}</style>
<h1>空城计 · C100竖直棋盘外参标定</h1><p>采图、计算、保存都在 Nano；浏览器只负责显示和操作。无需桌面或 DISPLAY。</p>
<section><b>先摆好棋盘与小车</b><p>车体原点：白色升降机固定底座中心的地面垂足；x向车前，y向车左，z向上。</p>
<p>棋盘必须固定在竖直平板上：A选内角点阵列下方的一个外角，U为A正上方最远内角点，V为同一底行另一端内角点。A→U必须竖直向上，A→V必须水平。选择A/V左右顺序，使(A→U)叉乘(A→V)的法向朝向相机。</p>
<p>按你的摆放：棋盘在车左侧，板面与车身前后方向平行。A选下方靠车前的内角点，U选其正上方内角点，V选下方靠车后的内角点。因此A→V朝车后，方向角填180°。不要选纸张边角。</p>
<small>默认640×480、9×6内角点、25mm格长，已内置你的C100内参。镜头和支架保持工作姿态；棋盘须真正竖直、格线横平竖直，不能倚靠倾斜；全部内角点入镜。</small></section>
<section><button id="capture">① 拍照并检测角点</button><button id="reset">重新预览</button><button id="undo">撤销选点</button>
<p id="status">正在读取相机…</p><canvas id="canvas" width="640" height="480"></canvas>
<p id="step">拍照后，在画面中依次点 A、U、V，程序自动吸附到检测角点。</p></section>
<section><b>② 填棋盘A点的位置（不是相机位置）</b><p>相机前7cm、左6.5cm仅用于核对输出，不能填在这里。</p>
<label>A前向距离 cm <input id="x" type="number" step="any" placeholder="必填"></label>
<label>A左向距离 cm <input id="y" type="number" step="any" placeholder="必填"></label>
<label>A距地高度 cm <input id="z" type="number" step="any" placeholder="必填"></label>
<label>A→V水平方向角 ° <input id="yaw" type="number" step="any" value="180"></label>
<p><small>后方/右方填负数。方向角指A→V：车前0°，车左+90°，车后180°，车右−90°。高度必须量A内角点距地的高度，不是纸板底边高度。</small></p>
<button id="solve">③ 计算并保存在Nano</button><pre id="result"></pre>
<p>保存后再点击画面上的<b>实际地面点</b>，检查其相对车中心的前向/左向距离。点墙或物体上部不适用。</p></section>
<script>
const $=x=>document.getElementById(x), ctx=$('canvas').getContext('2d');
let frozen=false, verified=false, version=null, points=[], chosen=[], image=null, busy=false, loading=false;
function message(s){$('status').textContent=s}
async function api(path,data){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const v=await r.json();if(!r.ok)throw Error(v.error||'请求失败');return v}
function draw(){if(!image)return;ctx.drawImage(image,0,0);points.forEach(p=>{ctx.fillStyle='#0f0';ctx.beginPath();ctx.arc(p[0],p[1],2,0,7);ctx.fill()});chosen.forEach((k,i)=>{let p=points[k];ctx.strokeStyle='red';ctx.lineWidth=3;ctx.beginPath();ctx.arc(p[0],p[1],8,0,7);ctx.stroke();ctx.fillStyle='red';ctx.font='bold 20px sans-serif';ctx.fillText('AUV'[i],p[0]+8,p[1]-8)})}
async function refresh(){if(loading||busy)return;loading=true;const stamp=version;try{const r=await fetch('/frame.jpg?t='+Date.now());if(!r.ok){const e=await r.json();throw Error(e.error)}const blob=await r.blob();const url=URL.createObjectURL(blob);const im=new Image();await new Promise((resolve,reject)=>{im.onload=resolve;im.onerror=reject;im.src=url});URL.revokeObjectURL(url);if(stamp===version){image=im;draw()}}catch(e){message(String(e.message||e))}finally{loading=false}}
async function action(fn){if(busy)return;busy=true;try{await fn()}catch(e){message(e.message)}finally{busy=false}}
$('capture').onclick=()=>action(async()=>{const v=await api('/capture',{});frozen=true;verified=false;points=v.corners;version=v.version;chosen=[];$('result').textContent='';message('检测到'+points.length+'个角点，请依次点击A、U、V');while(loading)await new Promise(r=>setTimeout(r,20));busy=false;await refresh()});
$('reset').onclick=()=>action(async()=>{await api('/reset',{});frozen=false;verified=false;chosen=[];points=[];version=null;$('result').textContent='';message('预览中，请摆好棋盘后拍照')});
$('undo').onclick=()=>{if(!verified){chosen.pop();draw();message('下一点：'+'AUV'[chosen.length])}};
$('canvas').onclick=e=>action(async()=>{if(!frozen)throw Error('请先拍照');const r=$('canvas').getBoundingClientRect();const p=[(e.clientX-r.left)*640/r.width,(e.clientY-r.top)*480/r.height];if(verified){const v=await api('/verify',{version,pixel:p});message('地面点：前向 '+v.x_cm.toFixed(2)+' cm，左向 '+v.y_cm.toFixed(2)+' cm');return}if(chosen.length>=3)throw Error('三点已选完，请填距离并计算，或撤销选点');let k=0,d=Infinity;points.forEach((q,i)=>{let n=Math.hypot(q[0]-p[0],q[1]-p[1]);if(n<d){d=n;k=i}});if(d>25)throw Error('请点在绿色角点附近');if(chosen.includes(k))throw Error('不要重复选同一点');chosen.push(k);draw();message(chosen.length<3?'下一点：'+'AUV'[chosen.length]:'三点已选好，填写实测距离后计算')});
$('solve').onclick=()=>action(async()=>{if(verified)throw Error('已保存；重新标定请点重新预览');if(chosen.length!==3)throw Error('请先选齐A/U/V');let data={version,chosen};for(const key of ['x','y','z','yaw']){if($(key).value.trim()==='')throw Error('请填写全部实测参数');data[key]=Number($(key).value);if(!Number.isFinite(data[key]))throw Error('请输入有效数字')}const v=await api('/solve',data);verified=true;$('result').textContent=JSON.stringify(v,null,2);message('已保存在Nano。现在点击地面点检查距离。')});
refresh().then(()=>{if(!image)return;message('预览中，请摆好棋盘后拍照')});setInterval(()=>{if(!frozen)refresh()},500);
</script>'''


class Camera:
    def __init__(self, source):
        self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError('无法打开相机。若先前的网页预览服务占用相机，请停止该服务后再运行；无需拔线。')
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
        self.lock=threading.Lock()
        self.frame=None
        self.stop=threading.Event()
        self.ready=threading.Event()
        self.thread=threading.Thread(target=self.read_loop,daemon=True)
        self.thread.start()
        if not self.ready.wait(5):
            self.close()
            raise RuntimeError('相机未返回画面，请检查设备序号或是否被其他程序占用')
    def read_loop(self):
        while not self.stop.is_set():
            ok,frame=self.cap.read()
            if ok:
                with self.lock:
                    self.frame=frame
                    self.frame_time=time.monotonic()
                self.ready.set()
            else:
                time.sleep(.05)
    def get(self):
        with self.lock:
            if self.frame is None or time.monotonic()-self.frame_time>3:
                raise ValueError('相机画面中断，请检查采集进程')
            return self.frame.copy()
    def close(self):
        self.stop.set()
        self.thread.join(timeout=1)
        self.cap.release()


class App:
    def __init__(self, reader, pattern, square, output):
        self.reader=reader
        self.pattern=pattern
        self.square=square
        self.output=Path(output)
        self.lock=threading.RLock()
        self.frame=None
        self.corners=None
        self.Tbc=None
        self.version=0
    def current(self):
        f=self.frame.copy() if self.frame is not None else self.reader()
        if f.shape[1::-1]!=(640,480):
            raise ValueError('实际画面为%dx%d；本内参要求640x480，程序不会拉伸图片。'%f.shape[1::-1])
        return f
    def require_version(self,data):
        if self.frame is None or data.get('version')!=self.version:
            raise ValueError('画面已变化，请重新拍照并选点')
    def post(self,path,data):
        with self.lock:
            if path=='/reset':
                self.frame=None;self.corners=None;self.Tbc=None;self.version+=1
                return {'ok':True}
            if path=='/capture':
                self.frame=None;self.corners=None;self.Tbc=None;self.version+=1
                frame=self.current()
                found,corners=detect(frame,self.pattern)
                if not found:
                    raise ValueError('未检测到完整棋盘：请看全%d×%d内角点，靠近并改善光照后重拍。'%self.pattern)
                self.frame=frame
                self.corners=corners
                return {'version':self.version,'corners':corners.reshape(-1,2).tolist()}
            if path=='/verify':
                self.require_version(data)
                if self.Tbc is None:
                    raise ValueError('请先完成计算')
                uv=np.asarray(data['pixel'],float)
                if uv.shape!=(2,) or not np.isfinite(uv).all() or not (0<=uv[0]<640 and 0<=uv[1]<480):
                    raise ValueError('像素坐标无效')
                point=pixel_to_ground(uv,self.Tbc)
                return dict(x_cm=float(point[0]*100),y_cm=float(point[1]*100))
            if path!='/solve':
                raise ValueError('未知操作')
            self.require_version(data)
            chosen=data['chosen']
            if len(chosen)!=3 or any(type(k) is not int or k<0 or k>=len(self.corners) for k in chosen):
                raise ValueError('A/U/V选点无效')
            pose=np.array([float(data[k]) for k in ['x','y','z','yaw']])
            if not np.isfinite(pose).all():
                raise ValueError('请输入有限数字')
            board=reorder(self.corners,self.pattern,chosen,self.square)
            a=np.deg2rad(pose[3]);T=np.eye(4)
            # Board u is vertical up; v is horizontal with measured body heading.
            u_axis=np.array([0.,0.,1.])
            v_axis=np.array([np.cos(a),np.sin(a),0.])
            normal=np.cross(u_axis,v_axis)
            T[:3,:3]=np.column_stack([u_axis,v_axis,normal])
            T[:3,3]=pose[:3]/100
            pixels=self.corners.reshape(-1,2).astype(float)
            (rmse,Tbc,projected,errors),candidates=solve(board,pixels,K,D,T)
            ambiguous=any(abs(q[0]-rmse)<.2 and np.linalg.norm(q[1]-Tbc)>.01 for q in candidates[1:])
            forward=Tbc[:3,2]
            result=dict(T_body_camera=Tbc.tolist(),T_camera_body=np.linalg.inv(Tbc).tolist(),
                convention='p_body=T_body_camera@p_camera; body x forward,y left,z up; optical x right,y down,z forward',
                body_origin='ground projection of fixed lift base centre',length_unit='metre',
                camera_matrix=K.tolist(),distortion_coefficients=D.tolist(),image_size_wh=[640,480],
                board_mode='vertical_u_up_v_horizontal',pattern_size=list(self.pattern),square_size_m=self.square,T_body_board=T.tolist(),
                chosen_AUV_detected_indices=chosen,board_points_m=board.tolist(),image_points_px=pixels.tolist(),
                rmse_px=rmse,point_errors_px=errors.tolist(),planar_ambiguity_warning=ambiguous,
                candidate_rmse_px=[q[0] for q in candidates],camera_position_body_m=Tbc[:3,3].tolist(),
                optical_heading_deg=float(np.degrees(np.arctan2(forward[1],forward[0]))),
                optical_elevation_deg=float(np.degrees(np.arctan2(forward[2],np.hypot(*forward[:2])))))
            target=self.output/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            target.mkdir(parents=True,exist_ok=False)
            overlay=self.frame.copy()
            for uv,pr in zip(pixels,projected):
                cv2.circle(overlay,tuple(np.round(uv).astype(int)),3,(0,0,255),-1)
                cv2.drawMarker(overlay,tuple(np.round(pr).astype(int)),(0,255,0),cv2.MARKER_CROSS,8,1)
            for name,img in [('camera.png',self.frame),('reprojection.png',overlay)]:
                if not cv2.imwrite(str(target/name),img):
                    raise RuntimeError('保存图片失败')
            np.savez(str(target/'extrinsics.npz'),T_body_camera=Tbc,T_camera_body=np.linalg.inv(Tbc),K=K,D=D)
            (target/'extrinsics.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            self.Tbc=Tbc
            return {'保存目录':str(target.resolve()),'相机位置_前左高_cm':(Tbc[:3,3]*100).tolist(),
                '光轴朝向_deg':result['optical_heading_deg'],'光轴仰角_deg':result['optical_elevation_deg'],
                '重投影RMSE_px':rmse,'平面解歧义警告':ambiguous,
                '核对提示':'相机实测前7cm、左6.5cm；还需核对高度和独立地面点。低像素误差不保证车体测量正确。'}


def handler(app):
    class Handler(BaseHTTPRequestHandler):
        def send(self,status,body,mime='application/json; charset=utf-8'):
            if not isinstance(body,bytes):
                body=json.dumps(body,ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type',mime)
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(body)
        def do_GET(self):
            try:
                path=self.path.split('?')[0]
                if path=='/':
                    return self.send(200,HTML.encode('utf-8'),'text/html; charset=utf-8')
                if path=='/frame.jpg':
                    with app.lock:
                        frame=app.current()
                    ok,jpeg=cv2.imencode('.jpg',frame)
                    if not ok:
                        raise ValueError('图像编码失败')
                    return self.send(200,jpeg.tobytes(),'image/jpeg')
                self.send(404,{'error':'不存在'})
            except (ValueError,RuntimeError,cv2.error) as e:
                self.send(400,{'error':str(e)})
        def do_POST(self):
            try:
                if self.headers.get('Content-Type','').split(';')[0]!='application/json':
                    raise ValueError('需要JSON请求')
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=10000:
                    raise ValueError('无效请求长度')
                data=json.loads(self.rfile.read(n))
                if not isinstance(data,dict):
                    raise ValueError('无效参数')
                self.send(200,app.post(self.path,data))
            except (ValueError,RuntimeError,KeyError,TypeError,IndexError,OSError,cv2.error) as e:
                self.send(400,{'error':str(e)})
        def log_message(self,fmt,*args):
            pass
    return Handler


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera',default='0')
    parser.add_argument('--port',type=int,default=8081)
    parser.add_argument('--host',default='0.0.0.0')
    parser.add_argument('--image',help='使用原始640x480图片，仍由Nano计算')
    parser.add_argument('--output',default='result_vertical')
    parser.add_argument('--cols',type=int,default=9)
    parser.add_argument('--rows',type=int,default=6)
    parser.add_argument('--square-mm',type=float,default=25.)
    args=parser.parse_args()
    if min(args.cols,args.rows)<3 or not math.isfinite(args.square_mm) or args.square_mm<=0:
        raise ValueError('棋盘参数无效')
    camera=None
    server=None
    try:
        if args.image:
            image=cv2.imread(args.image)
            if image is None:
                raise ValueError('无法读取图片')
            reader=lambda:image.copy()
        else:
            source=int(args.camera) if args.camera.isdigit() else args.camera
            camera=Camera(source)
            reader=camera.get
        app=App(reader,(args.cols,args.rows),args.square_mm/1000,args.output)
        app.current()
        server=ThreadingHTTPServer((args.host,args.port),handler(app))
        print('启动成功。电脑浏览器打开 http://Nano的IP:%d'%args.port,flush=True)
        print('无需DISPLAY；按Ctrl+C停止；结果保存在Nano的',Path(args.output).resolve(),flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.server_close()
        if camera:
            camera.close()

if __name__=='__main__':
    try:
        main()
    except (ValueError,RuntimeError,OSError,cv2.error) as e:
        print('启动失败：',e)
        raise SystemExit(1)