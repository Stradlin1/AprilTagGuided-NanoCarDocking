# 前视双 AprilTag 生产任务：实现依据

本文件与 `README.md`、`config/mission.yaml` 和 `cardemo_mission/mission/state_machine.py` 同步；已移除旧版“左右云台扫描 + Tag1 一直采集、无限倒车找回”的流程。

## 功能约定

- `HOME`：升降机最低档、云台 0,0（水平方向前视）。小车原地静止，不先抬升至 1500µs。
- `SEARCH_TAG0`：只在前视中被动检测 ID 0，不转云台。无目标直到超时则 FAIL。
- `ALIGN_TAG0`：从 0,0 外参和 Tag0 四角点 PnP 得到在车体系中的位置/法线；允许麦轮平移和底盘旋转，要求 `abs(lateral_m)` 和 `abs(yaw_error_deg)` 分别收敛。
- `APPROACH_TAG0`：在保持修正的同时向目标前进。目标失去后立即停车，连续若干个有新 `seq` 的帧仍消失才继续。
- `SWITCH_TILT`：云台变为 0,1（前视上抬），等待软件 PWM 到位。
- `SEARCH_TAG1`：前进低速寻找 ID 1，不倒车扫视；超时 FAIL。
- `DOCK_TAG1`：对准 `log/tag1_stop_reference.json` 中人工停车参考，按 x/y 平移误差闭环缓速对位，z 仅校验外参有效性。连续多个新帧在容差内才停车。
- `LIFT_TO_MAX`：底盘保持零速，升降机到已实测最高脉宽，等待 `settle_seconds` 后 DONE；无实际高度闭环。

## 坐标与感知

车体 body：x 前、y 左、z 上，单位 m；相机 optical：x 右、y 下、z 前。
`T_body_tag = T_body_camera @ T_camera_tag`；PnP 输入未校正但使用 D 的原始 1920×1080 四角点。
Tag0 为 0.10 m，Tag1 为 0.06 m（黑边实际边长）；相机固定于车身，与升降机构分离。
云台只需校准 `pose_0_0` 和 `pose_0_1`。标定结果保存在忽略 Git 的 `result_vertical`，需在车端确认。

## 风险约束与安全门槛

- 任务运动时每周期核查 /status 能连通、图像 `seq` 在推进、/cmd_vel 订阅存在，问题即 FAIL + 零速。
- 相机服务必须返回正确宽高、`tags` 列表和 `seq`，目标必须有 `corners_px`。
- 所有状态有超时；Tag1 丢失立即停车，超过短等待失败，不允许盲倒车。
- Tag0 消失作为流程事件不等于可靠的物理越门判定：若 Tag0 被遮挡也可能触发。实车部署需要验证 Tag0 相对位置、固定场景及误检率。
- `max_pulse_us`、`min_pulse_us` 默认未赋值；`calibrated=false` 是实际运动硬性门槛。
- 控制指令零速并不替代 STM32 固件看门狗、物理急停或防撞装置。
- 不要同时运行旧 `nav`、旧 `ros_dev` 实例与新任务，避免多个节点争夺 `/cmd_vel`。

## 实机验收建议

先完成 --inspect、--dry-run、--no-motion、PnP 样例测试；确认底盘 /base 的运行时指令看门狗与归位机械行程；先在轮子离地状态验证各个运动方向和零速；最终在安全环境低速监护下测试自动流程。只读代码审查与离线逻辑测试均不能证明实车已经安全。
