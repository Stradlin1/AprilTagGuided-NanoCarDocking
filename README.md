# Cardemo 实车自动任务

用翻页笔一键启动双 AprilTag 导航。小车依次完成 Tag0 对齐、Tag1 对位、停车后补进和升降台抬升。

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
- 手动联调入口见[终端待发](ros_dev/README.md#终端待发)。使用前先停止开机待命服务。

## 相关文档

- [自动任务状态机与手动联调](ros_dev/README.md)
- [云台控制与四档位](docs/gimbal.md)
- [升降台标定](servo_calibration/README.md)
