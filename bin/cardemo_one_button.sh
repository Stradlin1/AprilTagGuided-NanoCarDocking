#!/bin/bash
set -eo pipefail

readonly host_root=/car_demo
readonly container_root=/cardemo
readonly container=CarDemo
readonly script_path=bin/cardemo_one_button.sh
readonly unit=cardemo-one-button.service

case "${1:---help}" in
    --install)
        if [[ $EUID -ne 0 ]]; then
            echo "请在 Nano 宿主机用 sudo 安装待命服务。" >&2
            exit 1
        fi
        test -r "$host_root/$script_path"
        cat >"/etc/systemd/system/$unit" <<'UNIT'
[Unit]
Description=CarDemo TianCP LaserPen one-button mission
Requires=docker.service
After=docker.service

[Service]
Type=simple
ExecStart=/bin/bash /car_demo/bin/cardemo_one_button.sh --listen
ExecStop=/bin/bash /car_demo/bin/cardemo_one_button.sh --stop $MAINPID
Restart=on-failure
RestartSec=2
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
UNIT
        systemctl daemon-reload
        systemctl enable "$unit"
        systemctl restart "$unit"
        ;;
    --listen)
        exec python3 -u - "$host_root" "$script_path" <<'PY'
from pathlib import Path
import subprocess
import sys
import time

root, script = sys.argv[1:]
sys.path.insert(0, str(Path(root) / "ros_dev"))
from presenter_start import key_presses

device = Path("/dev/input/by-id/usb-TianCP_LaserPen-event-kbd")
print("等待 TianCP LaserPen 的 ^ 键（键码 103）。")
while True:
    try:
        with device.open("rb", buffering=0) as receiver:
            for code in key_presses(receiver):
                if code == 103:
                    break
    except OSError:
        time.sleep(1)
        continue

    # Reopen the evdev device only after this run, so intervening presses are discarded.
    print("收到 ^，启动一趟实车任务。")
    result = subprocess.run(["/bin/bash", str(Path(root) / script), "--run"])
    print("本趟退出码 {}，等待下一次 ^。".format(result.returncode))
PY
        ;;
    --run)
        docker start "$container" >/dev/null
        exec docker exec "$container" /bin/bash "$container_root/$script_path" --container
        ;;
    --container)
        source /opt/ros/jazzy/setup.bash
        source "$container_root/current/install/setup.bash"
        export LD_LIBRARY_PATH="/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        exec python3 -u "$container_root/ros_dev/start_presenter_mission.py" --run-now
        ;;
    --stop)
        if [[ ${2:-} =~ ^[0-9]+$ ]]; then
            kill -TERM "$2" 2>/dev/null || true
        fi
        if [[ $(docker inspect --format '{{.State.Running}}' "$container" 2>/dev/null) == true ]]; then
            docker exec "$container" /bin/bash "$container_root/$script_path" --stop-container
        fi
        ;;
    --stop-container)
        if [[ -r /run/lock/cardemo-one-button.pid ]]; then
            read -r pid </run/lock/cardemo-one-button.pid || exit 0
            if [[ $pid =~ ^[0-9]+$ ]] &&
               grep -Fzxq "$container_root/ros_dev/start_presenter_mission.py" "/proc/$pid/cmdline" 2>/dev/null &&
               grep -Fzxq -- '--run-now' "/proc/$pid/cmdline" 2>/dev/null; then
                kill -TERM "$pid" 2>/dev/null || exit 0
                for ((attempt = 0; attempt < 25; attempt++)); do
                    [[ -e /run/lock/cardemo-one-button.pid ]] || exit 0
                    sleep 1
                done
                echo "等待实车任务清理超时，请检查容器日志。" >&2
                exit 1
            fi
        fi
        ;;
    --help)
        echo "在 Jetson Nano 宿主机执行 sudo bash /car_demo/bin/cardemo_one_button.sh --install 安装翻页笔待命服务。"
        ;;
    *)
        echo "未知参数：$1" >&2
        exit 2
        ;;
esac
