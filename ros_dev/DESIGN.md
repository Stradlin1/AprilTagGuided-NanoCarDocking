# Cardemo 全自动任务设计

## 0. 术语与坐标约定

| 帧 | 约定 |
|---|---|
| 车体 `body` | x 前、y 左、z 上；原点 = 白色升降机固定底座中心在地面的垂足（地面 z=0）。单位米。 |
| 相机光学 `camera` | OpenCV 系：x 画面右、y 画面下、z 镜头朝外。 |
| tag 帧 `tag` | 方形 tag 中心为原点，x 右、y 下、z 朝 tag 正面外法线。tag 边长 `s` 米。 |

变换约定（沿用 `easy_extrinsics`）：

```text
p_body   = T_body_camera @ p_camera     # 相机系点 -> 车体系
T_body_tag = T_body_camera @ T_camera_tag
```

`T_camera_tag` 由 PnP 从 tag 的 4 个角点解出。`T_body_tag[:3,3]` = tag 中心在车体系位置（前向/左向/高度）。

## 1. 两个 AprilTag

| ID | 角色 | 姿态 | 用途 |
|---|---|---|---|
| 0 | `Dock` | **竖直**（贴在门/目标立面，正面朝车） | 定位门，提供车相对门的位姿与朝向 |
| 1 | `Height` | **水平**（贴在门框下方地面，正面朝上） | 高度参考，解算 tag1 相对相机高度 |

tag36h11 方形，物理边长（黑色外框边长）：tag0 = 100 mm，tag1 = 60 mm。

## 2. 云台四档与相机外参

云台两轴：pan（水平，Pin 33，硬件 PWM 50Hz 持续保持）、tilt（俯仰，Pin 18，软件位脉冲 20ms，运动 1.2s 后停发）。

| 档位名 | pan µs | tilt µs | 含义 | 外参目录 |
|---|---|---|---|---|
| `0,0` | 2000 | 750 | 前视水平（复位/直走） | `pose_0_0` |
| `0,1` | 2000 | 1500 | 前视上抬（找 tag1） | `pose_0_1` |
| `1,0` | 500 | 750 | 水平右拐（扫描） | `pose_1_0` |
| `-1,0` | 2500 | 750 | 水平左拐（扫描） | `pose_minus1_0` |

- 水平扫描 tag0 用 `0,0`（前）/ `1,0`（右）/ `-1,0`（左）三档（tilt 不变）。
- 找 tag1 用 `0,1`（tilt 1500，前视上抬）。
- **改云台角度后对应档外参失效**，必须用 `easy_extrinsics/web_calibrate.py` 重新标定。

水平轴复用位：启动 pan 前清 `0x6000d100` 的 `0x40`（PE6）。升降机复用位：启动前清 `0x6000d504` 的 bit 0。

## 3. 状态机（顶层流程）

```
POWER_ON
   │  检测：/cmd_vel 有订阅者、AprilTag /status 在线、相机尺寸正确、IMU/里程计可选
   ▼
LIFT_UP                升降机抬升到 1500µs（给云台让出左右转动空间），等停稳
   ▼
SCAN_TAG0              云台 前(0,0)→右(1,0)→左(-1,0) 扫描，找到 tag0 后解算初始位姿
   ▼
RESET_POSE             云台复位 0,0（前视水平）+ 升降机复位到最低，等停稳
   ▼
ALIGN_TAG0             平移对齐：tag0 出现在画面中央 + 朝向对齐（尽量平移、少自转）
   ▼
APPROACH_TAG0          直走，保持对齐，直到 tag0 连续 N 帧消失（到达门口/tag1 下方）
   ▼
SWITCH_TILT            云台切 0,1（前视上抬），等停稳
   ▼
SEARCH_TAG1            搜索 tag1，解算并记录其相对相机高度
   ▼
LIFT_TO_MAX            升降机抬到最高（占位脉宽，待标定）
   ▼
DONE                   全流程完成，停车、停 PWM
```

任何一步失败进入 `FAIL`（安全停车）；随时 Ctrl+C / 超时进入 `HALT`。

状态机实现在 `mission/state_machine.py`，每个状态一个处理函数，返回下一状态名或 `None`（停留）。控制周期 50ms。

## 4. 模块接口

### 4.1 升降机 `hardware/lift.py`

```python
class Lift:
    def __init__(self, cfg, env)          # cfg: LiftConfig, env: GpioEnv
    def move_to_pulse(self, pulse_us)     # 50Hz PWM 占空比 = pulse/200
    def to_max(self) / def to_min(self)   # 最高/最低档
    def stop(self)                        # pwm.stop + cleanup + 恢复 CNF bit0
    @staticmethod height_cm_to_pulse_us(h)  # 1500 + (h_mm-60)*100/3
```

升降机**没有高度传感器**，只能按标定换算目标脉宽，不确认实际到位。

### 4.2 云台 `hardware/gimbal.py`

```python
class Gimbal:
    def __init__(self, cfg, env)
    def move(self, pose_name)   # '0,0'/'0,1'/'1,0'/'-1,0'
    def to_forward(self)        # 复位 0,0
    def is_moving(self)
    def close(self)
```

pan 用 `GPIO.PWM(33, 50)` 持续保持；tilt 用后台线程按 20ms 发 `tilt_us` 高电平，持续 `tilt_move_seconds` 后停发。

### 4.3 AprilTag 客户端 `perception/apriltag_client.py`

轮询 `GET /status`，解析 tag 列表。**需要 AprilTag 服务额外返回每个 tag 的 4 个角点**（当前 `apriltag_web_optimized.py` 只返回 `center_px`，见 §7 必须的补丁）。

```python
class TagObservation:
    tag_id: int
    center_px: (cx, cy)
    corners_px: [(x0,y0),(x1,y1),(x2,y2),(x3,y3)]  # 原始 1920x1080 像素
    dx_px, dy_px: float
class AprilTagClient:
    def snapshot(self) -> (obs_by_id, fresh, problem)
```

### 4.4 位姿解算 `perception/pose_estimator.py`

```python
@dataclass TagPose:
    position_body: (x_fwd, y_left, z_up)   # tag 中心在车体系（米）
    yaw_error_deg: float                    # 车头与 tag 法线水平夹角（+ 为 tag 偏左）
    distance_m: float                       # 前向水平距离
    lateral_m: float                        # 左向偏移

def estimate_tag_pose(corners_px, T_body_camera, K, D, tag_size_m) -> TagPose
def required_lift_height(tag1_pose, cfg) -> float   # 由 tag1 高度解算抬升目标（见 §6）
```

PnP 用 `cv2.solvePnP(... SOLVEPNP_IPPE_SQUARE)` 取 tag 在相机前方的候选，再 `SOLVEPNP_ITERATIVE` 精化；`T_body_tag = T_body_camera @ T_camera_tag`。

### 4.5 麦轮伺服 `navigation/mecanum.py`

```python
class MecanumController:
    def compute(self, obs, pose, mode) -> (vx, vy, wz)
    # mode = ALIGN: 先转正朝向，再横移居中；APPROACH: 前进并保持对齐
```

原则：**尽量平移、少自转**。朝向误差大时小角度自转；朝向对齐后优先 `linear.y` 横移居中；居中+对齐后 `linear.x` 前进。全程限速、限时，`/cmd_vel` 无订阅者立即停。

## 5. 安全规范

- 实机需 `--arm`；默认 dry-run / inspect。
- 所有速度/时间/脉宽都有硬上限；任一超时 → 安全停车。
- `/status` 失效、相机帧号停止推进、`/cmd_vel` 无订阅者 → 立即停。
- 退出顺序：停底盘（发零速）→ 停云台 PWM → 停升降机 PWM 并恢复 CNF bit0。
- 被 `SIGKILL` 强杀时清理代码不执行，PWM 可能残留；最稳妥是断电重启。
- 升降机空载、人员远离；顶住/嗡响/卡滞立即 Ctrl+C。

## 6. 「解算高度」的语义（本阶段）

本阶段只做**测量并记录**：PnP 解出 tag1 位姿后，用 `tag1_relative_height()` 计算
**相机到 tag1 的垂直距离**（= 相机在车体系高度 − tag1 在车体系高度），打日志记录，
供后续升降机标定使用。之后升降机**直接抬到最高**（`lift.max_pulse_us`，占位值）。

升降机「具体多少脉宽对应多高」待后续标定后再填入 `max_pulse_us` / `min_pulse_us`，
本阶段不依据 tag1 高度换算精确抬升目标。

## 7. AprilTag 服务 corners 补丁（已提供副本）

PnP 需要每个 tag 的 4 个角点像素。已新建**带补丁的副本**（原文件不动）：

- `camera_preview/apriltag_web_optimized_corners.py`（640×360 预览）
- `camera_preview/apriltag_web_1080p_corners.py`（1920×1080 预览）

改动只有一处：`annotate_preview()` 的 `details` 字典增加 `corners_px`（原始分辨率 4 角点）：

```python
"corners_px": [[int(round(float(x))), int(round(float(y)))] for x, y in corners],
```

其中 `corners` 已是原始分辨率下的 4x2 数组（detect 阶段做了 `corners * scale` 还原）。
实车请用副本启动 AprilTag 服务，`/status` 即含 `corners_px`。任务客户端对缺省
`corners_px` 会跳过该 tag（PnP 必需 4 角点）。

## 7.5 相机与升降机分离

相机固定在车体上，与升降机**分离**、不随升降机移动，因此四档外参 `T_body_camera`
在任意升降高度都有效。升降机第一次抬升（1500µs）只是为了把台面抬高、给云台让出
左右转动空间，不改变相机位姿。可默认相机高度 ≈ 升降机台面（上部）高度，作为
tag1 相对高度解算的参考。

## 8. 待实测/待确认参数（集中在 config/mission.yaml）

| 参数 | 说明 | 状态 |
|---|---|---|
| `lift.scan_pulse_us` | 第一次抬升目标（给云台让出转动空间） | ✅ 1500 µs |
| `lift.max_pulse_us` / `lift.min_pulse_us` | 升降机最高/最低档脉宽 | ⚠️ 必须实车标定 |
| `perception.tag0_size_m` / `tag1_size_m` | tag 物理边长 | ✅ 0.10 / 0.06 m |
| `perception.extrinsics_root` | 四档外参 `extrinsics.npz` 根目录 | 已存在，需确认时间戳 |
| `navigation.*` 增益/限速 | 伺服增益 | 需联调 |
