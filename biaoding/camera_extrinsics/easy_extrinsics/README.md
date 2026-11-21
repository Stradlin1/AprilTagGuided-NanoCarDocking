# 空城计 · 云台四档外参标定（web_calibrate.py）

网页交互式外参标定：**一个程序标定云台四个档位**各自的相机→车体外参。程序在 Nano 宿主机起一个本地网页服务，通过 SSH 端口转发在浏览器里操作；会自动下发云台档位、采集 1920×1080 原图、检测棋盘角点，只要求你点 3 个外角并填 4 个实测值。

- 内参来源：[`../cam_usb_correct_python/camera_params.yaml`](../cam_usb_correct_python/camera_params.yaml)，**必须是 1920×1080**（`image_width=1920`、`image_height=1080`），程序启动时校验，不符直接退出。
- 默认棋盘：**9×6 内角点**（10×7 个方格）、**25 mm 格长**，可被 `--cols/--rows/--square-mm` 覆盖。
- 每个档位输出一份独立外参；**改云台角度后该档外参失效**，必须重新标定对应档位。

## 1. 最短操作流程

1. **相机保持装在车上的工作位置**，固定可能转动的支架/舵机，铺好竖直棋盘，标定期间车和棋盘都不能动。
2. 棋盘**竖直**摆放，9×6 个内角点全部清晰入镜。选三个外角：
   - **A**：底行一端的角点（贴地）；
   - **U**：A 正上方同一列顶端的角点；
   - **V**：底行另一端的角点（与 A 同一行）。
   - 选点顺序须使 **A→U × A→V 的方向朝相机**（即棋盘正面朝相机；若相反，交换 U/V 或换一端的 A）。
3. 量 **A 相对白色升降机固定底座中心在地面的垂足**的三项坐标：前向、左向、高度，单位厘米（前、左、上为正）。
4. 量 **A→V 的方向角**（相对车头，水平面内）：朝前 0°、朝左 +90°、朝后 180°、朝右 −90°。
5. 启动程序（见下），浏览器打开终端打印的完整网址（**保留 `key` 参数**）。
6. 点一个档位按钮 `(0,0)/(0,1)/(1,0)/(-1,0)`，等云台停稳（页面提示「可以拍照」）。
7. 点「拍照并检测角点」，程序自动检出 54 个角点。
8. 在画面里依次点 **A、U、V**（点附近即可，自动吸附到已检角点；右键/「撤销选点」回退）。
9. 填 A 的前向/左向/高度（cm）和 A→V 方向（°），点「计算并保存本档」。
10. 保存后可在画面里点**已实测的地面点**核对：终端返回相对底座中心的前向/左向厘米值，拿直尺比对。之后换下一个档位重复 6–9。

**A、U、V 是内角点阵列的外角，不是纸张外角，也不是最外层方格的外角。**

## 2. 安装与启动

### 实机模式（真实云台，Nano 宿主机）

需要 `Jetson.GPIO` 和 `busybox devmem`（清水平轴 PE6 引脚复用），在 **Nano 宿主机**用 root 运行（`cardemo` 容器内没有 GPIO/`/dev/mem`）：

```bash
sudo python3 web_calibrate.py
```

终端会打印类似：

```text
Windows 浏览器打开 http://127.0.0.1:8081/?key=xxxxxxxxxxxxxxxxxxxxxxxx
内参：…/camera_params.yaml · 输出：…/result_vertical
```

从你的电脑建立 SSH 本地端口转发，再打开上面打印的完整网址（`key` 不能丢）：

```bash
ssh -L 8081:127.0.0.1:8081 nano@<Nano的IP>
```

页面必须通过 `127.0.0.1/localhost` 打开，且带正确 `key`，否则服务返回 403。

### 离线模式（不动作云台，可用一张 1920×1080 原图）

任何有 `opencv-python numpy` 的环境都能跑（含 `cardemo` 容器）：

```bash
python3 web_calibrate.py --image camera.png
```

结果写入 `result_vertical/offline/<档位>/`，且 JSON 里 `offline=true`。云台不会动作。图片必须是 1920×1080 原始图，不能用手机翻拍屏幕。

### 命令行参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--camera` | `0` | 摄像头序号或设备路径，如 `/dev/video0` |
| `--port` | `8081` | 服务端口 |
| `--host` | `0.0.0.0` | 监听地址 |
| `--intrinsics` | `../cam_usb_correct_python/camera_params.yaml` | 内参 YAML（须 1920×1080） |
| `--image` | 无 | 用图片离线标定并禁用云台 |
| `--output` | `result_vertical` | 输出根目录 |
| `--cols` / `--rows` | `9` / `6` | 内角点数（不是方格数；9×6 内角点对应 10×7 方格） |
| `--square-mm` | `25` | 格长毫米；打印缩放会改变实际格长，必须实测 |

## 3. 输出

每次保存生成一个带时间戳的目录，四个文件**全部写成功后才可见**（避免读到半成品）：

```text
result_vertical/
├── pose_0_0/        20261120_193117_527266/{extrinsics.json, extrinsics.npz, camera.png, reprojection.png}
├── pose_0_1/        …
├── pose_1_0/        …
└── pose_minus1_0/   …
```

档位 → 目录对照（与 [`gimbal_control.py`](../../../gimbal_control.py) 的 `POSITIONS` 一致）：

| 档位 | 水平 pan (µs) | 俯仰 tilt (µs) | 输出目录 |
|---|---|---|---|
| 0,0 | 2000 | 750 | `pose_0_0` |
| 0,1 | 2000 | 1500 | `pose_0_1` |
| 1,0 | 500 | 750 | `pose_1_0` |
| -1,0 | 2500 | 750 | `pose_minus1_0` |

| 文件 | 内容 |
|---|---|
| `extrinsics.json` | 正反 4×4 矩阵、K/D、实测输入、像素坐标、逐点误差、`camera_position_body_m`、`optical_heading_deg`、`optical_elevation_deg`、`rmse_px`、`planar_ambiguity_warning` 等 |
| `extrinsics.npz` | NumPy 直接读取：`T_body_camera`、`T_camera_body`、`K`、`D`、`gimbal_pose`、`pan_us`、`tilt_us` |
| `camera.png` | 本次 1920×1080 原始标定图 |
| `reprojection.png` | 红点为观测角点，绿十字为拟合投影，应接近重合 |

## 4. 坐标约定

车体系：x 前、y 左、z 上；原点 = 白色升降机固定底座中心在地面的垂足，地面 z=0（顶部升降平台移动不改变坐标定义）。长度单位米。

光学系（OpenCV）：x 画面右、y 画面下、z 镜头朝外。变换定义：

```text
p_body = T_body_camera @ p_camera
```

`T_body_camera[:3, 3]` 就是相机在车体系的位置；旋转矩阵包含完整三个旋转自由度。输出的 `optical_heading/elevation` 是光轴水平朝向和仰角，不是完整三轴 RPY。

棋盘模式为**竖直**（`board_mode='vertical_u_up_v_horizontal'`）：A→U 朝上、A→V 水平。

## 5. 在其他程序中使用

```python
import numpy as np
from web_calibrate import pixel_to_ground

params = np.load('result_vertical/pose_0_0/<时间戳>/extrinsics.npz')
T_body_camera = params['T_body_camera']
K, D = params['K'], params['D']

# 1920×1080 原始像素 -> 地面点（米）；内部先去畸变再与地面 z=0 求交
p_body = pixel_to_ground([320, 400], T_body_camera, K, D)
print('前向/左向/高度（米）:', p_body)
```

`pixel_to_ground(pixel, Tbc, K, D, ground_z=0.)` 的 `pixel` 是**原始未去畸变**的像素坐标。视线与地面平行或朝上会抛异常；相机朝太靠近地平线时地面距离不可靠。

## 6. 验证与限制

程序采用平面 IPPE 候选解 + 迭代优化，排除角点在相机后方、相机在板面下方的解。**RMSE 超过 2 px 拒绝保存**；近似等误差的候选解会给出 `planar_ambiguity_warning=true`。低像素误差**无法**验证你输入的 A 坐标和 A→V 方向是否正确。

- 相机位置/高度应与实测一致；用**未参与拟合**的地面点核对距离（保存后点画面即可）。
- 换一个已测量位置的棋盘重做同一档，外参应接近。
- 固定相机后不要移动舵机；移动后该档外参失效，需重标。
- 单张竖直板可求外参，但远距离小板和平面近似歧义会使结果不稳定，先靠近拍清楚。

参考：https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
