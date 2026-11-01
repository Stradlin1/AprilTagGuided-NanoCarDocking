#include "task/base_task.h"

#include <cmath>
#include <cstring>

namespace cardemo
{
/*
 * @brief 将高字节在前的有符号两字节数据还原为 int16。
 */
int16_t BaseTask::ReadInt16(const uint8_t* ptr)
{
    const int32_t word = (static_cast<int32_t>(ptr[0]) << 8) |
        static_cast<int32_t>(ptr[1]);
    return static_cast<int16_t>(word >= 32768 ? word - 65536 : word);
}

/*
 * @brief 把有符号 16 位整数写入大端字节序。
 */
void BaseTask::WriteInt16(uint8_t* ptr, int16_t value)
{
    const uint16_t raw = static_cast<uint16_t>(value);
    ptr[0] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    ptr[1] = static_cast<uint8_t>(raw & 0xFF);
}

/*
 * @brief 计算帧规定长度内的异或校验值。
 */
uint8_t BaseTask::Xor(const uint8_t* ptr, std::size_t size)
{
    uint8_t sum = 0;
    for (std::size_t i = 0; i < size; ++i)
    {
        sum ^= ptr[i];
    }
    return sum;
}

/*
 * @brief 以滑动窗口解析 24 字节底盘帧，跳过 8 字节回充状态帧。
 * @note 失败帧每次仅丢弃一个字节，支持错误和丢字节后的重新同步。
 */
void BaseTask::ConsumeBytes(const uint8_t* bytes, std::size_t size)
{
    for (std::size_t i = 0; i < size; ++i)
    {
        if (rx_size_ >= rx_buffer_.size())
        {
            // < 有界缓存溢出后清理当前不完整帧，防止内存无界增长
            rx_size_ = 0;
        }
        rx_buffer_[rx_size_++] = bytes[i];

        while (rx_size_ > 0)
        {
            const uint8_t header = rx_buffer_[0];
            if (header != 0x7B && header != 0x7C)
            {
                std::memmove(rx_buffer_.data(), rx_buffer_.data() + 1, --rx_size_);
                continue;
            }

            const std::size_t frame_size = header == 0x7B ? 24u : 8u;
            if (rx_size_ < frame_size)
            {
                break;
            }

            const bool valid = rx_buffer_[frame_size - 1] == (header == 0x7B ? 0x7D : 0x7F) &&
                rx_buffer_[frame_size - 2] == Xor(rx_buffer_.data(), frame_size - 2);
            if (valid)
            {
                // < 回充状态当前不对外生成新话题，只保证状态帧正确分隔
                if (header == 0x7B)
                {
                    ProcessStatusFrame(rx_buffer_.data());
                }
                rx_size_ -= frame_size;
                std::memmove(rx_buffer_.data(), rx_buffer_.data() + frame_size, rx_size_);
            }
            else
            {
                // < 错误时滑动一字节，防止后续有效数据永远错位
                std::memmove(rx_buffer_.data(), rx_buffer_.data() + 1, --rx_size_);
            }
        }
    }
}

/*
 * @brief 处理一帧校验正确的底盘状态数据，三个输出共享接收时间戳。
 */
void BaseTask::ProcessStatusFrame(const uint8_t* frame)
{
    const auto arrival = std::chrono::steady_clock::now();
    // const builtin_interfaces::msg::Time stamp = node_->now().to_msg();
    const builtin_interfaces::msg::Time stamp = node_->now();

    ++counters_.rx;
    PublishImu(frame, stamp);
    PublishOdom(frame, stamp, arrival);
    PublishVoltage(frame);
}

/*
 * @brief 将 MPU6050 原始加速度和角速度转换为 SI 单位并发布。
 * @note 芯片驱动未提供姿态，orientation_covariance[0]=-1 表示无姿态估计。
 */
void BaseTask::PublishImu(const uint8_t* frame, const builtin_interfaces::msg::Time& stamp)
{
    constexpr double kGravity = 9.80665;
    constexpr double kRadiansPerDegree = 0.017453292519943295;
    const double accel_scale = kGravity / config_.accel_lsb_per_g;
    const double gyro_scale = kRadiansPerDegree / config_.gyro_lsb_per_dps;

    sensor_msgs::msg::Imu message;
    message.header.stamp = stamp;
    message.header.frame_id = config_.imu_frame;
    message.orientation_covariance[0] = -1.0;

    // < 固件已将传感器轴变换至机器人 ROS 坐标方向，禁止二次交换 X/Y
    message.linear_acceleration.x = ReadInt16(frame + 8) * accel_scale;
    message.linear_acceleration.y = ReadInt16(frame + 10) * accel_scale;
    message.linear_acceleration.z = ReadInt16(frame + 12) * accel_scale;
    message.angular_velocity.x = ReadInt16(frame + 14) * gyro_scale;
    message.angular_velocity.y = ReadInt16(frame + 16) * gyro_scale;
    message.angular_velocity.z = ReadInt16(frame + 18) * gyro_scale;

    imu_publisher_->publish(message);
    ++counters_.imu;
}

/*
 * @brief 用编码器正运动学反馈速度积分平面里程计。
 * @note 串口包无时间戳，以主机单调接收时间积分；断帧过久时停止跨越区间积分。
 */
void BaseTask::PublishOdom(const uint8_t* frame, const builtin_interfaces::msg::Time& stamp,
                           const std::chrono::steady_clock::time_point& arrival)
{
    const double vx = ReadInt16(frame + 2) * 0.001;
    const double vy = ReadInt16(frame + 4) * 0.001;
    const double wz = ReadInt16(frame + 6) * 0.001;

    if (odom_time_valid_)
    {
        const double dt = std::chrono::duration<double>(arrival - last_odom_time_).count();
        if (dt > 0.0 && dt <= config_.odom_max_dt_sec)
        {
            // < 中点积分平面旋转，适用差速、麦克纳姆与全向三类速度反馈
            const double heading_mid = odom_yaw_ + wz * dt * 0.5;
            odom_x_ += (vx * std::cos(heading_mid) - vy * std::sin(heading_mid)) * dt;
            odom_y_ += (vx * std::sin(heading_mid) + vy * std::cos(heading_mid)) * dt;
            odom_yaw_ = std::atan2(std::sin(odom_yaw_ + wz * dt),
                                   std::cos(odom_yaw_ + wz * dt));
        }
    }
    odom_time_valid_ = true;
    last_odom_time_ = arrival;

    nav_msgs::msg::Odometry message;
    message.header.stamp = stamp;
    message.header.frame_id = config_.odom_frame;
    message.child_frame_id = config_.base_frame;
    message.pose.pose.position.x = odom_x_;
    message.pose.pose.position.y = odom_y_;
    message.pose.pose.orientation.w = std::cos(odom_yaw_ * 0.5);
    message.pose.pose.orientation.z = std::sin(odom_yaw_ * 0.5);
    message.twist.twist.linear.x = vx;
    message.twist.twist.linear.y = vy;
    message.twist.twist.angular.z = wz;

    // < 未观测到的 z/roll/pitch 赋予大方差；其他协方差仅为可配置初值
    message.pose.covariance[0] = config_.odom_xy_variance;
    message.pose.covariance[7] = config_.odom_xy_variance;
    message.pose.covariance[14] = 1e6;
    message.pose.covariance[21] = 1e6;
    message.pose.covariance[28] = 1e6;
    message.pose.covariance[35] = config_.odom_yaw_variance;
    message.twist.covariance[0] = config_.odom_twist_variance;
    message.twist.covariance[7] = config_.odom_twist_variance;
    message.twist.covariance[14] = 1e6;
    message.twist.covariance[21] = 1e6;
    message.twist.covariance[28] = 1e6;
    message.twist.covariance[35] = config_.odom_twist_variance;

    odom_publisher_->publish(message);
    ++counters_.odom;
}

/*
 * @brief 把电池毫伏数据换算为伏特并发布。
 */
void BaseTask::PublishVoltage(const uint8_t* frame)
{
    std_msgs::msg::Float32 message;
    message.data = static_cast<float>(ReadInt16(frame + 20)) * 0.001f;
    voltage_publisher_->publish(message);
    ++counters_.voltage;
}
}  // namespace cardemo
