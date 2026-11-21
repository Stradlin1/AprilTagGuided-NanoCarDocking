# Cardemo 全自动任务（ros_dev）

从「通电 → 发出开车指令」开始，**全自动**完成：升降机抬升 1500µs → 云台水平扫描（前/右/左）找到 tag0 → 解算车相对 tag0 位姿 → 复位云台/升降机 → 平移对齐并直走到 tag0 消失 → 云台切前视上抬档找 tag1 → 解算 tag1 相对高度并抬升降机到最高。

本目录是**全新的任务工作空间**，与现有 `nav/`、`debug/`、`servo_calibration/` 并存，不修改它们。运行在同一个 `CarDemo` 特权容器内（ROS2 + GPIO 同时可用）。

## 目录结构

```
ros_dev/
├── README.md                    # 本文件
├── DESIGN.md                    # 状态机 / 接口 / 坐标约定 / 安全规范 / 待定参数
├── config/
│   └── mission.yaml             # 所有可调参数（引脚、脉宽、tag 尺寸、速度、超时、外参路径）
├── cardemo_mission/             # 任务 Python 包
│   ├── config.py                # 配置加载 + 校验
│   ├── main.py                  # 入口（ROS2 节点）
│   ├── hardware/
│   │   ├── gpio_env.py          # Jetson.GPIO + busybox devmem 环境解析（支持 dry-run）
│   │   ├── lift.py              # 升降机驱动（Pin 32，50Hz PWM）
│   │   └── gimbal.py            # 云台驱动（Pin 33 PWM + Pin 18 位脉冲）
│   ├── perception/
│   │   ├── apriltag_client.py   # AprilTag /status HTTP 轮询（含 corners 扩展）
│   │   └── pose_estimator.py    # PnP：像素角点 -> 车体相对 tag 位姿 / 高度
│   ├── navigation/
│   │   └── mecanum.py           # 视觉伺服：先对齐再直走，尽量平移少自转
│   └── mission/
│       └── state_machine.py     # 顶层状态机
├── launch/
│   └── mission.launch.py        # ros2 launch 入口
└── test/
    └── test_pose_estimator.py   # 位姿解算单元测试（离线，不碰硬件）
```

## 运行

### 前置（必须在容器内已就绪）

1. 底盘节点已运行：`ros2 launch package_cardemo_base base.launch.py`（由 systemd `cardemo_base.service` 托管）。
2. AprilTag 服务已运行（带 corners 补丁的副本，监听 `127.0.0.1:8080`）：
   `python3 camera_preview/apriltag_web_optimized_corners.py`（或 `apriltag_web_1080p_corners.py`）。
3. 已按 [DESIGN.md](DESIGN.md) 补齐 `config/mission.yaml` 里标 `TODO` 的参数（升降机最高/最低脉宽、tag 物理尺寸等）。

### dry-run（不碰任何硬件，只验证流程与解算）

```bash
docker exec -it CarDemo bash
cd /cardemo/ros_dev
python3 -m cardemo_mission.main --dry-run
```

dry-run 不导入 `Jetson.GPIO`、不访问 `/dev/mem`、不向 `/cmd_vel` 发指令、不驱动云台/升降机，只模拟状态机推进。

### 实机

```bash
docker exec -it CarDemo bash
cd /cardemo/ros_dev
PATH="/cardemo/gimbal_vendor/bin:$PATH" \
PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
python3 -m cardemo_mission.main
```

或在容器内用 launch 文件：

```bash
ros2 launch cardemo_mission mission.launch.py
```

> 实机模式需要 `--arm` 才会真正下发运动/升降/云台指令（与现有 nav 的 `--arm` 语义一致）。首次务必先 `--dry-run` 和 `--inspect` 确认。

## 分步开发路线

1. ✅ 设计文档 + 配置 + 硬件驱动层（升降机/云台，可 dry-run）
2. ✅ AprilTag 客户端 + PnP 位姿解算
3. ✅ 麦轮视觉伺服（平移对齐 + 直走）
4. ✅ 顶层状态机串联全流程
5. ⏳ 实车标定联调（升降机最高/最低脉宽、云台外参时间戳、伺服增益）
