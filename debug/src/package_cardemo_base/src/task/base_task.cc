#include "task/base_task.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

namespace cardemo
{
/*
 * @brief 初始化底盘任务对象，不打开串口。
 */
BaseTask::BaseTask(rclcpp::Node::SharedPtr node, HealthCallback on_health)
    : node_(std::move(node)), on_health_(std::move(on_health))
{
}

/*
 * @brief 保证在对象释放前完成串口线程退出。
 */
BaseTask::~BaseTask()
{
    Release();
}

/*
 * @brief 校验参数、初始化 ROS2 端点、打开串口并启动唯一接收流程。
 */
bool BaseTask::Init()
{
    if (!SetState(TaskState::INITIALIZING))
    {
        return false;
    }
    if (!LoadConfig())
    {
        SetState(TaskState::FAILED);
        return false;
    }

    // < 数据上报使用传感器 QoS，控制指令使用可靠传输
    imu_publisher_ = node_->create_publisher<sensor_msgs::msg::Imu>(
        config_.imu_topic, rclcpp::SensorDataQoS());
    odom_publisher_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        config_.odom_topic, rclcpp::SensorDataQoS());
    voltage_publisher_ = node_->create_publisher<std_msgs::msg::Float32>(
        config_.voltage_topic, rclcpp::QoS(10));
    cmd_subscription_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        config_.cmd_topic, rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr message)
        {
            OnCmdVel(message);
        });

    stop_event_fd_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (stop_event_fd_ < 0 || !OpenSerial())
    {
        RCLCPP_ERROR(node_->get_logger(), "串口初始化失败，检查设备路径、权限和波特率");
        SetState(TaskState::FAILED);
        return false;
    }

    // < 设备实际打开后，才允许上报处于可运行状态
    SetState(TaskState::READY);
    SetState(TaskState::RUNNING);
    stop_requested_.store(false);
    last_report_time_ = std::chrono::steady_clock::now();
    process_thread_ = std::thread([this]()
    {
        try
        {
            Process();
        }
        catch (const std::bad_alloc&)
        {
            RCLCPP_FATAL(node_->get_logger(), "底盘工作线程内存不足，无法继续运行");
            SetState(TaskState::FAILED);
            on_health_(false);
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(node_->get_logger(), "底盘通信处理异常：%s", error.what());
            SetState(TaskState::FAILED);
            on_health_(false);
        }
    });
    RCLCPP_INFO(node_->get_logger(), "底盘串口已连接，通信任务启动成功");
    return true;
}

/*
 * @brief 在阻塞 poll 中同时接收硬件数据、执行 20Hz 控制以及停机事件。
 * @note 上报通过串口事件触发；发送节拍按 poll 到期事件触发，无忙等待。
 */
void BaseTask::Process()
{
    using Clock = std::chrono::steady_clock;
    const auto tx_period = std::chrono::microseconds(1000000 / config_.tx_rate_hz);
    auto next_tx = Clock::now() + tx_period;

    while (!stop_requested_.load() && rclcpp::ok())
    {
        if (serial_fd_ < 0)
        {
            if (!Reconnect())
            {
                break;
            }
            next_tx = Clock::now();
        }

        const auto now = Clock::now();
        const auto wait_us = std::chrono::duration_cast<std::chrono::microseconds>(
            next_tx > now ? next_tx - now : Clock::duration::zero()).count();
        const int wait_ms = static_cast<int>((wait_us + 999) / 1000);

        pollfd fds[2]{};
        fds[0].fd = serial_fd_;
        fds[0].events = POLLIN;
        fds[1].fd = stop_event_fd_;
        fds[1].events = POLLIN;

        const int ready = ::poll(fds, 2, wait_ms);
        if (stop_requested_.load() || !rclcpp::ok())
        {
            break;
        }
        if (ready < 0 && errno != EINTR)
        {
            CloseSerial();
            continue;
        }
        if (ready > 0 && (fds[1].revents & POLLIN) != 0)
        {
            break;
        }
        if (ready > 0 && (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
        {
            CloseSerial();
            continue;
        }
        if (ready > 0 && (fds[0].revents & POLLIN) != 0)
        {
            uint8_t bytes[256];
            while (!stop_requested_.load())
            {
                const ssize_t length = ::read(serial_fd_, bytes, sizeof(bytes));
                if (length > 0)
                {
                    ConsumeBytes(bytes, static_cast<std::size_t>(length));
                }
                else if (length < 0 && errno == EINTR)
                {
                    continue;
                }
                else if (length == 0 ||
                         (length < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)))
                {
                    // < 非阻塞 raw 终端在无待收字节时可能返回 0
                    break;
                }
                else
                {
                    // < 读到 EOF 或设备错误时关闭连接并按恢复路径重试
                    CloseSerial();
                    break;
                }
            }
        }

        if (serial_fd_ < 0)
        {
            continue;
        }

        const auto tick = Clock::now();
        if (tick >= next_tx)
        {
            if (!SendCommand(tick))
            {
                CloseSerial();
                continue;
            }

            // < 调度节拍只取未来目标时刻，不累积延迟形成速度命令突发
            next_tx += tx_period;
            if (next_tx <= tick)
            {
                next_tx = tick + tx_period;
            }
        }
        ReportFrequency(tick);
    }
}

/*
 * @brief 发生串口断连后独立恢复该任务，不停止无关业务。
 * @return 连接恢复返回 true；结束请求返回 false。
 */
bool BaseTask::Reconnect()
{
    SetState(TaskState::RECOVERING);
    on_health_(false);
    RCLCPP_WARN(node_->get_logger(), "底盘串口通信中断，正在尝试恢复");
    CloseSerial();

    while (!stop_requested_.load() && rclcpp::ok())
    {
        if (OpenSerial())
        {
            // < 重连后不复用旧接收帧与旧积分时间，旧控制命令只按超时规则使用
            counters_ = Counters{};
            last_report_time_ = std::chrono::steady_clock::now();
            SetState(TaskState::RUNNING);
            on_health_(true);
            RCLCPP_INFO(node_->get_logger(), "底盘串口通信已恢复");
            return true;
        }

        // < 使用可中断事件等待，不以固定 sleep 或忙循环占用 CPU
        pollfd stop_fd{};
        stop_fd.fd = stop_event_fd_;
        stop_fd.events = POLLIN;
        const int result = ::poll(&stop_fd, 1, 1000);
        if (result > 0 && (stop_fd.revents & POLLIN) != 0)
        {
            break;
        }
    }
    return false;
}

/*
 * @brief 停止命令来源、唤醒工作线程、发送停车命令并清理硬件资源。
 * @note 幂等且不抛出异常，设备关闭前不会与读写线程并发访问同一描述符。
 */
void BaseTask::Release() noexcept
{
    if (GetState() == TaskState::STOPPED)
    {
        return;
    }

    SetState(TaskState::STOPPING);
    stop_requested_.store(true);
    cmd_subscription_.reset();

    if (stop_event_fd_ >= 0)
    {
        const uint64_t one = 1;
        const ssize_t ignored = ::write(stop_event_fd_, &one, sizeof(one));
        (void)ignored;
    }
    if (process_thread_.joinable())
    {
        process_thread_.join();
    }

    // < 停机时仅已接受过控制权的底盘发送一帧零速度，避免抢占其他控制接口
    bool had_control = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        had_control = command_seen_;
    }

    if (serial_fd_ >= 0 && had_control)
    {
        uint8_t stop_frame[11] = {0x7B, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x7D};
        stop_frame[9] = Xor(stop_frame, 9);
        const ssize_t ignored = ::write(serial_fd_, stop_frame, sizeof(stop_frame));
        (void)ignored;
    }
    CloseSerial();
    if (stop_event_fd_ >= 0)
    {
        ::close(stop_event_fd_);
        stop_event_fd_ = -1;
    }
    imu_publisher_.reset();
    odom_publisher_.reset();
    voltage_publisher_.reset();
    SetState(TaskState::STOPPED);
}

/*
 * @brief 检验并保留最新 ROS2 速度命令，供串口单写线程采样。
 */
void BaseTask::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr message)
{
    if (!std::isfinite(message->linear.x) || !std::isfinite(message->linear.y) ||
        !std::isfinite(message->angular.z))
    {
        RCLCPP_WARN(node_->get_logger(), "忽略非有限值的速度指令");
        return;
    }

    std::lock_guard<std::mutex> lock(cmd_mutex_);
    latest_cmd_ = *message;
    last_cmd_time_ = std::chrono::steady_clock::now();
    command_seen_ = true;
}

/*
 * @brief 将最新命令编码为 11 字节状态 0 控制帧。
 * @note 没有收到第一条命令前不抢占底盘；超过配置的超时阈值则持续发送全零速度。
 */
bool BaseTask::SendCommand(const std::chrono::steady_clock::time_point& now)
{
    geometry_msgs::msg::Twist command;
    bool seen = false;
    bool expired = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        seen = command_seen_;
        if (seen)
        {
            expired = std::chrono::duration<double>(now - last_cmd_time_).count() >=
                config_.cmd_timeout_sec;
            if (!expired)
            {
                command = latest_cmd_;
            }
        }
    }
    if (!seen)
    {
        return true;
    }

    if (expired != watchdog_active_)
    {
        watchdog_active_ = expired;
        if (expired)
        {
            RCLCPP_WARN(node_->get_logger(), "速度指令超时，持续发送零速度");
        }
        else
        {
            RCLCPP_INFO(node_->get_logger(), "速度指令已恢复");
        }
    }

    const auto encode = [](double value, double limit)
    {
        const double clamped = std::clamp(value, -limit, limit);
        return static_cast<int16_t>(std::lround(clamped * 1000.0));
    };

    uint8_t frame[11] = {0x7B, 0, 0, 0, 0, 0, 0, 0, 0, 0x7D};

    // < 指令字段位于 [3..8]，全部为有符号大端且速度乘以 1000
    WriteInt16(frame + 3, encode(command.linear.x, config_.max_linear_mps));
    WriteInt16(frame + 5, encode(command.linear.y, config_.max_linear_mps));
    WriteInt16(frame + 7, encode(command.angular.z, config_.max_angular_radps));
    frame[9] = Xor(frame, 9);
    frame[10] = 0x7D;  // 帧尾

    if (!WriteFrame(frame, sizeof(frame)))
    {
        return false;
    }
    ++counters_.tx;
    return true;
}

/*
 * @brief 只按实际收发事件的统计窗口输出通信频率，不打印具体传感器数值。
 */
void BaseTask::ReportFrequency(const std::chrono::steady_clock::time_point& now)
{
    const double seconds = std::chrono::duration<double>(now - last_report_time_).count();
    if (seconds < config_.report_interval_sec)
    {
        return;
    }

    RCLCPP_INFO(node_->get_logger(),
                "频率 RX=%.1fHz IMU=%.1fHz ODOM=%.1fHz VOLTAGE=%.1fHz TX=%.1fHz",
                counters_.rx / seconds, counters_.imu / seconds,
                counters_.odom / seconds, counters_.voltage / seconds,
                counters_.tx / seconds);
    counters_ = Counters{};
    last_report_time_ = now;
}
}  // namespace cardemo
