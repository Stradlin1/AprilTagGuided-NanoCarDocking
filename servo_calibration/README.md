# MG996R 剪叉升降台标定

默认测量 **500、600、…、2500 µs** 共 **21 档**。每档在台面停稳后用尺读取实际高度，程序逐行写入 CSV，表头为 `pulse_us,height_mm`。相同的高度照实记录，无需输入参考高度或做拟合。

在 Jetson Nano 宿主机执行：

```bash
sudo python3 /car_demo/servo_calibration/servo_lift_calibrate.py check --mode real
sudo python3 /car_demo/servo_calibration/servo_lift_calibrate.py measure --mode real
```

1. 结束其他占用 Pin 32 的进程，让台面空载，保持 Nano 与 STM32 的 Type-C 连接。
2. 输入 `START` 后从 `1500 µs` 起步，按提示逐档确认 `1400 → 1300 → … → 500 µs`。
3. 到 `500 µs` 后量第一个高度，再逐档确认到 `2500 µs`。每次从同一基准面量到台面上的同一个点，输入实测值（mm）。
4. 接近机械限位时输入 `n` 停止进入下一档。若出现顶住、持续嗡响或卡滞，按 `Ctrl+C` 停止 PWM。已经写入的测点会保留，PWM 停止后台面可能下落。

终端会打印 CSV 完整路径和记录点数。实车数据默认存入 `data/real/`。将 `--mode real` 改成 `--mode dry-run` 可在无硬件的环境中模拟固定档位流程。

## 自定义区间与历史数据

以下是旧版自定义区间流程。交互设置区间时加 `--custom-range`。直接传入脉宽参数也会进入该流程。下文四列格式和 `analyze` 命令适用于自定义区间生成的数据。

标定目标：测量 **PWM 脉宽 → 台面抬升高度**，并分别建立上升、下降的分段线性查表。不需要舵机角度，也不需要剪叉臂/齿条几何尺寸。

文件：

- 程序：[`servo_lift_calibrate.py`](servo_lift_calibrate.py)
- 实车数据：`data/real/pwm_height_real_*.csv`
- dry-run 数据：`data/dryrun/pwm_height_dryrun_*.csv`

Python 3.6+，仅使用标准库。`cardemo` 容器用于开发、dry-run 和离线分析；真实 GPIO 由你在 Jetson Nano 宿主机手动执行。

## 1. 快速命令

### 容器内 dry-run（不碰硬件）

```bash
cd /car_demo/servo_calibration
python3 servo_lift_calibrate.py measure --mode dry-run --custom-range
```

也可以先传入已确认的安全区间和参考脉宽：

```bash
python3 servo_lift_calibrate.py measure --mode dry-run \
  --min-pulse 1100 --max-pulse 1900 --ref-pulse 1500
```

### 宿主机实机预检（不会启动 PWM）

```bash
sudo python3 /car_demo/servo_calibration/servo_lift_calibrate.py check --mode real
```

如果宿主机看不到 `/car_demo`：

```bash
docker cp cardemo:/car_demo/servo_calibration ~/servo_calibration
sudo python3 ~/servo_calibration/servo_lift_calibrate.py check --mode real
```

预检会检查容器环境、Python 版本、`Jetson.GPIO`、`/dev/mem` 和 `/sys/class/pwm`；失败时打印具体原因和宿主机运行方法。

### 宿主机实机测量

```bash
sudo python3 /car_demo/servo_calibration/servo_lift_calibrate.py measure --mode real --custom-range
```

空载、人员远离、可随时断电后，输入已确认安全的最小/最大/参考脉宽。程序会要求输入 `START` 才启动 PWM。

### 离线查表（可在容器内运行）

```bash
python3 /car_demo/servo_calibration/servo_lift_calibrate.py analyze \
  /path/to/pwm_height_real_YYYYmmdd_HHMMSS.csv \
  --pulse 1500 --pulse 1700 \
  --lift 50 --lift 0
```

- `--pulse`：输入脉宽，查该方向的抬升高度。
- `--lift`：输入目标抬升高度，反查脉宽。
- 两个参数都可重复；不写就只打印数据表和分段。
- 超出实测范围一律报告“不外推”。

## 2. 测量前准备

1. **已确认安全的最小、最大、参考脉宽（µs）**。程序只在该区间内输出；不假定 1000–2000 µs 都能用。
   - 50 Hz 下：`占空比(%) = 脉宽(µs) / 200`。
2. **参考高度 H0（mm）**：参考脉宽对应的台面高度。程序会先输出参考脉宽，等台面停稳后让你输入 H0。
3. **每个测点的尺量高度 H（mm）**：整个会话使用同一高度基准。程序计算 `lift = H - H0`。
4. **方向标签**：按你观察到的实际运动选择 `上升` 或 `下降`。
5. **脉宽顺序**：每轮可选择从低到高或从高到低；每个测点的建议脉宽也可以手动改。方向标签与脉宽顺序相互独立，程序不假设舵机朝向。
6. 建议每个方向测 5–8 个点，上升和下降都测。

不需要输入舵机角度，也不需要 `L`、`x0`、`k` 等剪叉尺寸。

## 3. 交互流程

1. 输入最小/最大/参考脉宽（或从命令行传入）。
2. 实机模式输入 `START` 启动 PWM；程序输出参考脉宽并保持 PWM。
3. 台面停稳后输入参考高度 `H0`。
4. 选择本轮方向（`上升`/`下降`）、脉宽顺序和测点数。
5. 每个测点：
   - 程序给出建议脉宽；回车确认，或输入区间内其他脉宽。
   - 确认后输出该脉宽，**PWM 保持输出**。
   - 台面停稳后输入尺量高度 `H`。
   - 立即写入 CSV；打印 `lift = H - H0`。
   - 输入 `s` 跳过该点，`q` 结束本轮（均在确认输出前/后按提示操作）。
6. 每记录一个点立即 `flush + fsync`。Ctrl+C 保留已有行并停止 PWM。

## 4. CSV 字段

CSV 只有这四列：

```text
pulse_us,height_mm,lift_mm,direction
```

| 字段 | 含义 |
| --- | --- |
| `pulse_us` | 输出脉宽，µs |
| `height_mm` | 实测台面高度，mm |
| `lift_mm` | `height_mm - H0`，mm |
| `direction` | `上升` 或 `下降` |

参考高度 H0 不单独存列，但可由任意一行的 `height_mm - lift_mm` 还原。dry-run 与实车数据分目录保存。

## 5. 离线查表规则

按 `direction` 分别处理：

- **正向查表**：脉宽 → 抬升高度，使用该方向的实测点做分段线性插值。
- **反向查表**：目标抬升高度 → 脉宽，使用反向分段线性插值。
- 两种查表都**只在实测范围内有效，禁止外推**。
- 如果某个方向的 `lift` 随脉宽变化不是严格单调（出现反向或平台段），该方向的**反查表不生成**，程序会打印出现问题的相邻测点编号（如 `#2 -> #3`）、脉宽、抬升量和差值，要求复测后重新分析。正向查表仍可使用。
- 同一方向出现重复脉宽时，程序会提示，并按高度平均后继续；建议复测。
- 输入路径包含 `dryrun` 时会提示这是模拟数据。

反向查表要求严格单调，是因为同一个 `lift` 可能对应多个脉宽；平台段和反向段会让反查不唯一。

## 6. 实机实现与安全

- 硬件保持不变：Jetson Nano、Pin 32（`GPIO.BOARD`）、50 Hz、Jetson.GPIO 2.0.17。
- 初始化顺序：`GPIO.setmode(BOARD)` → `GPIO.setup(32, OUT)` → 启动 PWM → 读改写 `0x6000d504`，只清 bit 0，其他位保留。
- 退出时先 `pwm.stop()`、`GPIO.cleanup(32)`，再把 CNF bit 0 恢复到运行前的值；可用 `--no-restore-cnf` 关闭恢复。
- 实机模式在 `cardemo` 容器内默认拒绝运行，并打印宿主机命令；不要把容器改成 privileged。
- **实车测试必须空载。**
- 舵机顶住、持续嗡响、台面卡滞或异常时，立即 **Ctrl+C**。
- 停止 PWM 后不要依赖舵机托住台面，台面可能下落。
- 不要改变接线、供电、设备树或 Jetson-IO 配置；不要拔 Nano 与 STM32 之间的 Type-C 线。
- 运行期间不要让其他程序占用 Pin 32 / PWM。
- 如果进程被 `SIGKILL` 强杀，清理代码不会执行，PWM 可能继续输出；最稳妥是断电重启，不要在不了解状态时盲目重跑实机模式。
