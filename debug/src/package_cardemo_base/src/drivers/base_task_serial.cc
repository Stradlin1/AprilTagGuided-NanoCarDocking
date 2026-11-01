#include "task/base_task.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace cardemo
{
/*
 * @brief 配置打开的串口为非阻塞 raw 模式，确保 8N1 且无硬件流控。
 * @return 串口可通信时返回 true。
 */
bool BaseTask::OpenSerial()
{
    speed_t speed = B115200;
    switch (config_.baudrate)
    {
        case 9600:
            speed = B9600;
            break;
        case 19200:
            speed = B19200;
            break;
        case 38400:
            speed = B38400;
            break;
        case 57600:
            speed = B57600;
            break;
        case 115200:
            speed = B115200;
            break;
        case 230400:
            speed = B230400;
            break;
        case 460800:
            speed = B460800;
            break;
        case 921600:
            speed = B921600;
            break;
        default:
            RCLCPP_ERROR(node_->get_logger(), "不支持配置的串口波特率");
            return false;
    }

    const int fd = ::open(config_.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
    {
        return false;
    }

    termios settings{};
    if (::tcgetattr(fd, &settings) != 0)
    {
        ::close(fd);
        return false;
    }

    // < raw 模式禁用终端行规程、软件流控、回显和 CR/LF 翻译
    ::cfmakeraw(&settings);
    ::cfsetispeed(&settings, speed);
    ::cfsetospeed(&settings, speed);
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cflag &= ~CSIZE;
    settings.c_cflag |= CS8;
    settings.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    settings.c_iflag &= ~(IXON | IXOFF | IXANY);
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;

    if (::tcsetattr(fd, TCSANOW, &settings) != 0)
    {
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIFLUSH);
    serial_fd_ = fd;
    rx_size_ = 0;
    odom_time_valid_ = false;
    return true;
}

/*
 * @brief 关闭当前串口设备，允许重复安全调用。
 */
void BaseTask::CloseSerial() noexcept
{
    if (serial_fd_ >= 0)
    {
        ::close(serial_fd_);
        serial_fd_ = -1;
    }
}

/*
 * @brief 使用单一串口写入者发送完整命令帧，超时/断连即失败。
 * @param data 字节数据。
 * @param size 发送长度。
 * @return true 表示每个字节均已交给串口驱动。
 */
bool BaseTask::WriteFrame(const uint8_t* data, std::size_t size)
{
    std::size_t offset = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(30);

    while (offset < size && !stop_requested_.load())
    {
        const ssize_t written = ::write(serial_fd_, data + offset, size - offset);
        if (written > 0)
        {
            offset += static_cast<std::size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR)
        {
            continue;
        }
        if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
        {
            return false;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
        {
            return false;
        }

        const int remaining = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        pollfd fds[2]{};
        fds[0].fd = serial_fd_;
        fds[0].events = POLLOUT;
        fds[1].fd = stop_event_fd_;
        fds[1].events = POLLIN;

        const int result = ::poll(fds, 2, remaining > 0 ? remaining : 1);
        if (result < 0 && errno == EINTR)
        {
            continue;
        }
        if (result <= 0 || (fds[1].revents & POLLIN) != 0 ||
            (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
        {
            return false;
        }
    }
    return offset == size;
}
}  // namespace cardemo
