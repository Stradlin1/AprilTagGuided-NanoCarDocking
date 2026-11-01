
#!/bin/bash
set -e
set -o pipefail

CARDEMO_HOME="/cardemo/current"

LOG_DIR="/cardemo/log/base"
LOG_PREFIX="cardemo_base"

# 日志保留 5 天
LOG_RETENTION_MINUTES=$((5 * 24 * 60))

PID_FILE="/run/cardemo_base.pid"
LOCK_FILE="/run/cardemo_base.lock"


# ==============================
# 停止 ROS 2 服务
# ==============================

case "${1:-start}" in
    stop)
        if [ ! -f "$PID_FILE" ]; then
            exit 0
        fi

        pid="$(cat "$PID_FILE")"

        if [[ "$pid" =~ ^[0-9]+$ ]] &&
           [ -r "/proc/$pid/cmdline" ]; then

            cmdline="$(tr '\0' ' ' < "/proc/$pid/cmdline")"

            if [[ "$cmdline" == *"ros2 launch package_cardemo_base base.launch.py"* ]]; then

                echo "[CarDemo Base] 停止 ROS2 PID=$pid"

                kill -INT "$pid" 2>/dev/null || true

                for i in $(seq 1 20); do
                    if ! kill -0 "$pid" 2>/dev/null; then
                        rm -f "$PID_FILE"
                        exit 0
                    fi
                    sleep 1
                done

                kill -TERM "$pid" 2>/dev/null || true

                for i in $(seq 1 5); do
                    if ! kill -0 "$pid" 2>/dev/null; then
                        rm -f "$PID_FILE"
                        exit 0
                    fi
                    sleep 1
                done

                echo "[CarDemo Base] ROS2 停止超时" >&2
                exit 1
            fi
        fi

        echo "[CarDemo Base] PID 已失效或进程不匹配"
        rm -f "$PID_FILE"
        exit 0
        ;;

    start)
        ;;

    *)
        echo "Usage: $0 {start|stop}"
        exit 2
        ;;
esac


# ==============================
# 防止重复启动
# ==============================

exec 9>"$LOCK_FILE"

if ! flock -n 9; then
    echo "[CarDemo Base] 服务已经运行"
    exit 1
fi


# ==============================
# 等待网络
# ==============================

echo "[CarDemo Base] 等待网络..."

NETWORK_READY=0

for i in $(seq 1 60); do
    if ip route | grep -q default; then
        echo "[CarDemo Base] 网络就绪"
        NETWORK_READY=1
        break
    fi

    sleep 1
done

if [ "$NETWORK_READY" -ne 1 ]; then
    echo "[CarDemo Base] 网络等待超时"
    exit 1
fi

sleep 3


# ==============================
# ROS 2 Jazzy
# ==============================

source /opt/ros/jazzy/setup.bash


# ==============================
# CycloneDDS（按需启用）
# ==============================

# export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# export CYCLONEDDS_URI=file:///cardemo/config/cyclonedds.xml

export LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH:-}"


# ==============================
# CarDemo 当前运行版本
# ==============================

source "$CARDEMO_HOME/install/setup.bash"

sleep 3


# ==============================
# 日志目录及轮转
# ==============================

mkdir -p "$LOG_DIR"

export RCUTILS_COLORIZED_OUTPUT=0
export PYTHONUNBUFFERED=1

ROTATELOGS_BIN="$(command -v rotatelogs)"

# 删除超过 5 天的日志
find "$LOG_DIR" \
    -type f \
    -name "${LOG_PREFIX}_*.log" \
    -mmin +"$LOG_RETENTION_MINUTES" \
    -delete 2>/dev/null || true

# 输出同时进入日志文件和 systemd journal
exec > >(
    "$ROTATELOGS_BIN" \
        -l \
        -e \
        "$LOG_DIR/${LOG_PREFIX}_%Y-%m-%d_%H.log" \
        3600
) 2>&1


# ==============================
# 启动信息
# ==============================

echo "[CarDemo Base] 服务启动"
echo "[CarDemo Base] ROS 版本: ${ROS_DISTRO:-unknown}"
echo "[CarDemo Base] 当前版本: $(readlink -f "$CARDEMO_HOME")"
echo "[CarDemo Base] 日志目录: $LOG_DIR"

cd "$CARDEMO_HOME"


# ==============================
# 启动 ROS 2
# ==============================

echo $$ > "$PID_FILE"

exec ros2 launch \
    package_cardemo_base \
    base.launch.py
