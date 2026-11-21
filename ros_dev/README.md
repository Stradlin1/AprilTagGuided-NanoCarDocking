# Cardemo 前视双 AprilTag 自动任务

本工作空间只使用两种相机姿态：**0,0（水平前视）**和 **0,1（前视上抬）**。底盘允许横移、旋转，云台**不左右转动**。

## 实车使用方法

### 首次安装

以下命令在 **Jetson Nano 宿主机**执行。仓库位于 `/car_demo`，已有 Docker 容器 `CarDemo`，宿主机仓库在容器里挂载为 `/cardemo`。

1. 确认 TianCP LaserPen 接收器接在 Nano 上，摄像头、底盘和升降台已就绪。
2. 在路线布置两张 `tag36h11` 标签。Tag0 是 **ID 0，边长 10 cm**，供前视对齐。Tag1 是 **ID 1，边长 6 cm**，供上抬后对位与测高。两套相机外参和现场 Tag1 停车参考必须匹配。
3. 安装翻页笔待命服务：

```bash
cd /car_demo
sudo bash bin/cardemo_one_button.sh --install
sudo systemctl is-active cardemo-one-button.service
```

看到 `active` 即可。服务会随 Nano 开机自动待命。

### 每次发车

确认路线净空，现场有人观察并能急停。按一下翻页笔 **`^`**（键码 103）。脚本会进入 `CarDemo` 容器，启动或复用底盘驱动与 AprilTag 相机服务，检查相机帧和轮速里程计后开始任务。

1. 云台回 `0,0` 前视档，升降台以 **500 µs** 归位。
2. 相机识别 Tag0，底盘先转向、再横移对齐，随后边修正边前进。连续 4 个新帧确认 Tag0 消失后，停车并上抬云台至 `0,1`。
3. 底盘以 **6 cm/s** 搜索 Tag1，首次识别先停车，两帧确认后按参考位姿微调。通过 Tag1 并确认消失后，用轮速里程计再直行 **3 cm**。
4. 底盘停稳，按 **Tag1 实测离地高度 − 250 mm − 30 mm** 查表抬升。日志显示 `DONE` 后，待命服务会等待下一次按键。

任务中按键会被忽略。下一趟等日志显示“等待下一次 ^”后再按。

### 看日志与停止

以下命令同样在 **Nano 宿主机**执行。

| 操作 | 命令 |
| --- | --- |
| 从现在开始看实时日志 | `sudo journalctl -u cardemo-one-button.service -n 0 -f --no-pager` |
| 回看最近 80 行 | `sudo journalctl -u cardemo-one-button.service -n 80 --no-pager` |
| 停止当前任务并取消待命 | `sudo systemctl stop cardemo-one-button.service` |
| 恢复待命 | `sudo systemctl start cardemo-one-button.service` |
| 取消开机待命并停止服务 | `sudo systemctl disable --now cardemo-one-button.service` |

- 按键后先找“收到 ^”，随后应出现“底盘和相机均就绪，开始实车任务”。完全没反应时，检查待命服务状态和接收器路径 `/dev/input/by-id/usb-TianCP_LaserPen-event-kbd`。
- 云台抬起后若先看到“首次发现 Tag1”，这是识别确认期间的停车。若显示“停车等待有效位姿”，查看日志中的 Tag1 高度差和现场参考位姿。
- 出现 `FAIL` 时，查看同一行的原因。相机断流、底盘断连和通过 Tag1 的距离上限仍会触发停车。
- 手动联调入口见[终端待发](#终端待发)。使用前先停止开机待命服务。

## 实际状态机

```text
POWER_ON
  -> HOME           云台归 0,0；升降机 Pin32 发送 500us 并等待归位
  -> SEARCH_TAG0    原地静止，前视搜索 ID 0；两帧确认
  -> ALIGN_TAG0     根据 PnP 位姿先转向、再横移对齐 ID 0
  -> APPROACH_TAG0  向 ID 0 前进，视觉持续修正
  -> SWITCH_TILT    连续 4 个新图像帧看不到 ID 0 后停车，云台切 0,1
  -> SEARCH_TAG1    前视上抬后以 0.06m/s 直行，首次识别 Tag1 立即停车并确认
  -> DOCK_TAG1      按参考位姿闭环控制前后、左右平移；连续多帧确认对位
  -> PASS_TAG1      以短距离低速验证向前，再直行直到 Tag1 连续 4 新帧消失
  -> ADVANCE_AFTER_TAG1  确认停车后，按轮速里程计低速前进 3 cm
  -> LIFT_TO_TARGET    底盘停车，升降机抬到 Tag1 查表选定档位
  -> DONE           保持停车并停止 PWM，任务完成
```

底盘阶段按目标和传感器状态切换。视觉数据断流或底盘订阅者断开时进入 `FAIL`，发零速并退出。Tag0 对齐满足航向、横向容差并保持 0.45 秒后进入接近阶段。Tag0 对齐和 Tag1 对位时目标暂时不可见，停车等待重新识别。

**Tag1 搜索策略：** Tag0 连续 4 个新帧消失后停车，完成云台 `0,1` 上抬，
然后以 `search_tag1_speed: 0.06` m/s 向前直行，直到 Tag1 第一次被有效 PnP 检出。
首次检出立即下发零速；连续 2 个不同帧确认后进入 `DOCK_TAG1` 精确停车。
如果目标重新消失则继续搜索；
帧冻结、网络失联或底盘订阅者消失也会停车失败。
**该阶段没有障碍物感知，不能确保路径无人或无障碍。仅限已确认的净空直线路段，
执行时必须可立即断电；测试数据和控制方向仍需实车验证。**

## Tag1 新停车规则：确认正向接近后通过 Tag1

Tag1 原参考对位点现在用于进入 `PASS_TAG1`，不再直接作为最终停车点。
先以 0.025m/s 下发前进速度并检查 Tag1 的车体系 x 是否较入场值减小
至少 0.012m，未验证前继续使用 0.025m/s。
方向通过此**视觉一致性验证**后，保持 0.04m/s 直行；Tag1 首次不可见
马上停车，在车静止期间确认连续 4 个**不同帧**均不可见，才进入原来的
`ADVANCE_AFTER_TAG1`。从确认停车的位置起，按轮速里程计以最高 0.04 m/s 再前进 3 cm，
随后停车并进入 `LIFT_TO_TARGET`（使用 `--skip-final-lift` 时进入 DONE）。补进期间保留相机和底盘联锁，
轮速里程计断流或补进方向异常会停车并进入 `FAIL`。
通过 Tag1 时如未确认消失而累计下发的前进指令距离达到 0.22m，也将停车 `FAIL`。

**注意：视觉 x 减小无法替代车轮真实运动方向测量；0.22m 是速度指令
积分上限，不是编码器实际位移。Tag1 因遮挡或误检消失也可能提前停车。**
小车尚无可用的避障闭环，这段只适合人工确认无遮挡的直线路段、有人
现场观察并具有物理急停条件下测试。

## 相机、Tag 和停车点

- 摄像头 `/dev/video0`，1920×1080；使用带 `corners_px` 的 AprilTag `/status` 服务：`camera_preview/apriltag_web_optimized_corners.py`（轻预览）或 `apriltag_web_1080p_corners.py`。
- Tag0 = tag36h11 / ID 0 / **0.10 m**；Tag1 = tag36h11 / ID 1 / **0.06 m**。
- PnP 使用原图角点 + 相机内参 K、D + `T_body_camera`。车体系：x 向前、y 向左、z 向上。
- 四档标定目录依旧保留；本任务仅加载 `pose_0_0`、`pose_0_1` 两套最新的 `extrinsics.npz`。
- 停车目标读取 `log/tag1_stop_reference.json`；当前人工标定的 Tag1 位置为 **(0.220, -0.024, 0.440) m**。如车体、Tag1 实际安装位置或姿态变化，**必须重新采样参考位姿**。
- `DOCK_TAG1` 分别比较 x/y/z：仅 x/y 误差控制麦轮平移；z 作为标定一致性检查，禁止通过水平运动强行补偿高度。默认 x/y 容差 0.025/0.030 m，z 容差 0.080 m，连续 4 个新帧满足才停车抬升。
- Tag0 接近时，连续 4 个**不同摄像头帧**均未检测到 Tag0 才视为消失；丢失期间先停车，不继续盲行。

## 先发送升降机 500 µs、再跑导航（用户指定的发车初始化）

每次执行真实任务时，`HOME` 会先让云台进入 `0,0`，同时通过 BOARD Pin32
**发送 `lift.startup_pulse_us: 500` µs**；等待配置的 `settle_seconds` 和云台
到位时间后，才开始搜索 Tag0。GPIO/PWM 初始化时占空比先设为 **0%**，
不会先发送原来的 1500 µs 再跳到 500 µs。

**500 µs 对应当前实测表中的最低档 68 mm。**
如电机堵转、机械限位顶死、抖动或者夹爪/剪叉可能撞车，必须立刻切断动力供电。
这一步是按用户指定的脉宽发出位置命令，不代表机械已到位（没有编码器或限位反馈）。

如只需试跑底盘，可以用**真实归位 + 真实导航、但不最终抬升**的模式：

```bash
cd /cardemo/ros_dev
PATH="/cardemo/gimbal_vendor/bin:$PATH" \
PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
python3 -m cardemo_mission.main --arm --skip-final-lift
```

执行顺序：`500us 归位 → 等待 → Tag0 对齐/通过 → 0,1 找 Tag1 → 定点停车 → DONE`。
该模式会真实操作升降机归位、云台和底盘，**只跳过最后抬升**；
原先 `--arm --skip-lift` 仍然是
完全不碰升降机、只测试底盘与云台的模式。

完整 `--arm` 会在 Tag1 对位的连续有效帧中取车体系 z 中位数，换算为毫米后，先减去升降台实测表零点的离地高度 `lift.height_datum_above_ground_mm`（250 mm），再减去 30 mm，用实测 CSV 选择绝对高度差最小的档位。两档等距时选较低一档。超出 68–160 mm 时会打印提示并选最近端点。完成 3 cm 补进并由轮速里程计确认停稳后，才发送这一档的脉宽。

## 无升降机实车试跑

如需单独联调底盘与云台，可以使用：

```bash
cd /cardemo/ros_dev
PATH="/cardemo/gimbal_vendor/bin:$PATH" \
PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
python3 -m cardemo_mission.main --arm --skip-lift
```

该模式会真实控制底盘和云台，完整执行 Tag0 对齐、经过 Tag0、寻找 Tag1 和 Tag1 定点停车；进入 `LIFT_TO_TARGET` 时直接标记 `DONE`，**完全不访问升降机 GPIO，也不会执行最低档归位或最终抬升。** 请提前人工确认升降机的位置和留出的机械间隙。

此模式保留实时相机/底盘订阅者检查、Tag1 停车确认与零速控制。它不是无风险模式：第一次执行仍需空场、可随时切断底盘供电，且确认当前没有其他 `/cmd_vel` 发布者。

## 安全前置条件

1. 默认配置使用 500–2500 µs、68–160 mm 的 21 档实测表。更换升降机构后，先实测并更新 `lift.calibration_csv` 与脉宽边界。
2. 读取实机加载的 `/base` 参数：特别是 `tasks.base.cmd_timeout_sec`，建议独立底盘控制看门狗保持短超时，而不能只依赖上层发零速。
3. 确保 `/cmd_vel` 没有其它控制节点竞争；`/status` 的 `seq` 实际推进，摄像头真的是 1920×1080 原图。
4. 云台只有 0,0 与 0,1；更改舵机档位必须重新标外参。**相机与升降机机械分离**，因此外参不随升降变化。
5. 当前升降机**没有高度编码器或限位反馈**：`DONE` 仅表示已发出选定档 PWM 并经过等待时间，不能证明物理实际到位。必须配备人工安全监督、硬件急停和机械防护。
6. 丢失 AprilTag 服务、图像帧停止推进、/cmd_vel 没有订阅者会失败停车；仅适合受控、安全、无障碍的部署区域，不能替代防撞传感器。

## 运行

先在宿主机确认 Docker `CarDemo` 容器已运行，底盘 ROS2 驱动已启动。进入容器：

```bash
docker exec -it CarDemo bash
source /opt/ros/jazzy/setup.bash
source /cardemo/current/install/setup.bash
cd /cardemo/ros_dev

# 不运动的配置预检
python3 -m cardemo_mission.main --inspect

# 完全离线模拟状态机，绝不读取相机、GPIO 或发运动指令
python3 -m cardemo_mission.main --dry-run

# 真实视觉+PnP，禁止实际底盘和 GPIO 运动；
# 云台不会替你切 0,1，相关阶段须人工保证云台位置才能验证 PnP。
PYTHONPATH=/cardemo/ros_dev python3 -m cardemo_mission.main --no-motion
```

同时需要运行**一个**带角点的相机服务（不要让其它进程抢占 `/dev/video0`）：

```bash
cd /cardemo
python3 camera_preview/apriltag_web_optimized_corners.py
```

只有经过实测确认升降脉宽、Tag1 参考位置、两档外参和全部安全预检后，才能在人员远离且有急停的条件下执行全自动任务：

```bash
cd /cardemo/ros_dev
PATH="/cardemo/gimbal_vendor/bin:$PATH" \
PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
python3 -m cardemo_mission.main --arm
```

**实机禁止 `--start-from` 跳过归位或安全前置检查。** 不建议直接使用 `ros2 launch cardemo_mission`：此目录目前是 Python 模块而不是已安装的 ROS2 功能包。命令行 `python3 -m ...` 才是本阶段可使用的入口。

## 手动发车与按键调试

### 终端待发

已确认的 TianCP LaserPen 接收器使用 `^` 键（键码 103）。底盘驱动就绪后，可在 Nano 宿主机执行一条命令：

```bash
sudo docker exec -it CarDemo python3 /cardemo/ros_dev/start_presenter_mission.py
```

脚本会启动或复用 AprilTag 相机服务，确认 `/status` 帧号递增，加载 ROS 环境并进入“实车待发”。按一下 `^` 执行一趟实车任务，先以 500 µs 归位再导航，停车后按 Tag1 高度查表抬升。加 `--skip-final-lift` 可只试跑归位和导航。按 `Ctrl+C` 可退出待发。脚本退出时会关闭此次启动的相机服务。

### 手动识别和测试按键

接收器插在 Jetson Nano 上。启动底盘 ROS2 驱动和带角点的相机服务后，在 `CarDemo` 容器里执行：

```bash
source /opt/ros/jazzy/setup.bash
source /cardemo/current/install/setup.bash
cd /cardemo/ros_dev
ls -l /dev/input/by-id/
```

选出属于翻页笔接收器的设备链接。优先使用 `by-id` 中的链接，这样重启后不必依赖 `eventN` 编号。如果没有对应链接，可尝试 `/dev/input/by-path/` 中的接收器链接。设置 `PRESENTER` 为实际路径后，监测翻页笔按键：

```bash
read -r -p "翻页笔设备路径: " PRESENTER
python3 presenter_start.py --device "$PRESENTER" --monitor
```

分别按 `^` 和其他键，确认 `^` 对应一个独有键码。接收器有多个 event 接口时，选能收到该键的接口。按 `Ctrl+C` 退出监测。将 `PRESENTER_KEY` 设为实际读到的数字，再做一次按键测试：

```bash
read -r -p "^ 的键码: " PRESENTER_KEY
python3 presenter_start.py --device "$PRESENTER" --key-code "$PRESENTER_KEY" --test
```

确认输出“匹配成功，按键测试完成”。目前用下面的命令执行 500 µs 归位和导航，跳过最终抬升：

```bash
python3 presenter_start.py --device "$PRESENTER" --key-code "$PRESENTER_KEY" --arm --skip-final-lift
```

看到“实车待发”后按一下 `^`，程序直接进入原实车任务。一次监听只发车一次，下一趟重新运行命令。等待时可用 `Ctrl+C` 取消。如果已经配置并确认最终抬升所需的参数，可去掉 `--skip-final-lift`，继续由原任务检查实车配置。

## 主要代码

- `cardemo_mission/mission/state_machine.py`：状态机、实时安全联锁、Tag1 停车闭环
- `cardemo_mission/config.py` 与 `config/mission.yaml`：参数、范围检查、未标定实机禁止启动
- `cardemo_mission/navigation/mecanum.py`：Tag0 对齐/接近时的视觉伺服
- `cardemo_mission/perception/pose_estimator.py`：PnP 及车体坐标转换
- `cardemo_mission/perception/apriltag_client.py`：HTTP /status、原图角点、逐帧序号
- `cardemo_mission/hardware/`：两轴云台与剪叉升降机 GPIO
- `test/test_mission_logic.py`：纯数据逻辑测试（需要 ROS2 Python 环境但不驱动硬件）

## Tag0 对齐振荡修正（2026-11-21）

实测中升降机 500us 归位、Tag0 识别正常，但 ALIGN_TAG0 25 秒后超时；
y 与 yaw 多次换符号。修正：对不同图像 seq 帧做中值 + 低通滤波，
航向超差时只原地转向，航向达标后只横移，每个周期发送一次速度指令。ALIGN 横移速度限制在 0.05m/s、
角速度限制在 0.07rad/s，不修改 Tag1 停车参考。

新日志会显示 raw_y、filt_y、raw_yaw、filt_yaw、cmd(vy,wz)。
**尚未验证实车收敛；如果误差持续增大，必须立即停车并检查底盘
linear.y / angular.z 的实际正方向。**

## 实车联调记录

2026-11-21，现场确认取消底盘阶段固定时限后的版本已跑通。更换场地、外参或 Tag1 停车参考后，仍需按现场布置重新验证。
