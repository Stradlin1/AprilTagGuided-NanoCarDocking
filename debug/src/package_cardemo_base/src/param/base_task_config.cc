#include "task/base_task.h"

#include <cmath>
#include <exception>

namespace cardemo
{
/*
 * @brief 从共享 ROS2 Node 加载底盘专有参数并验证通信与单位约束。
 * @return 参数全部可用时为 true。
 */
bool BaseTask::LoadConfig()
{
    const auto get_string = [this](const std::string& key, const std::string& fallback)
    {
        if (node_->has_parameter(key))
        {
            return node_->get_parameter(key).as_string();
        }
        return node_->declare_parameter<std::string>(key, fallback);
    };

    const auto get_double = [this](const std::string& key, double fallback)
    {
        if (node_->has_parameter(key))
        {
            return node_->get_parameter(key).as_double();
        }
        return node_->declare_parameter<double>(key, fallback);
    };

    const auto get_int = [this](const std::string& key, int fallback)
    {
        if (node_->has_parameter(key))
        {
            return static_cast<int>(node_->get_parameter(key).as_int());
        }
        return static_cast<int>(node_->declare_parameter<int64_t>(key, fallback));
    };

    // < 每项 Task 参数只由所属 Task 加载；系统层只读取 enable
    config_.port = get_string("tasks.base.serial.port", config_.port);
    config_.baudrate = get_int("tasks.base.serial.baudrate", config_.baudrate);
    config_.cmd_topic = get_string("tasks.base.cmd_topic", config_.cmd_topic);
    config_.imu_topic = get_string("tasks.base.imu_topic", config_.imu_topic);
    config_.odom_topic = get_string("tasks.base.odom_topic", config_.odom_topic);
    config_.voltage_topic = get_string("tasks.base.voltage_topic", config_.voltage_topic);
    config_.imu_frame = get_string("tasks.base.imu_frame", config_.imu_frame);
    config_.odom_frame = get_string("tasks.base.odom_frame", config_.odom_frame);
    config_.base_frame = get_string("tasks.base.base_frame", config_.base_frame);
    config_.accel_lsb_per_g = get_double("tasks.base.accel_lsb_per_g", config_.accel_lsb_per_g);
    config_.gyro_lsb_per_dps = get_double("tasks.base.gyro_lsb_per_dps", config_.gyro_lsb_per_dps);
    config_.cmd_timeout_sec = get_double("tasks.base.cmd_timeout_sec", config_.cmd_timeout_sec);
    config_.max_linear_mps = get_double("tasks.base.max_linear_mps", config_.max_linear_mps);
    config_.max_angular_radps = get_double("tasks.base.max_angular_radps", config_.max_angular_radps);
    config_.odom_max_dt_sec = get_double("tasks.base.odom_max_dt_sec", config_.odom_max_dt_sec);
    config_.odom_xy_variance = get_double("tasks.base.odom_xy_variance", config_.odom_xy_variance);
    config_.odom_yaw_variance = get_double("tasks.base.odom_yaw_variance", config_.odom_yaw_variance);
    config_.odom_twist_variance = get_double("tasks.base.odom_twist_variance", config_.odom_twist_variance);
    config_.report_interval_sec = get_double("tasks.base.report_interval_sec", config_.report_interval_sec);
    config_.tx_rate_hz = get_int("tasks.base.tx_rate_hz", config_.tx_rate_hz);

    const bool positive = std::isfinite(config_.accel_lsb_per_g) && config_.accel_lsb_per_g > 0.0 &&
        std::isfinite(config_.gyro_lsb_per_dps) && config_.gyro_lsb_per_dps > 0.0 &&
        std::isfinite(config_.cmd_timeout_sec) && config_.cmd_timeout_sec > 0.0 &&
        std::isfinite(config_.max_linear_mps) && config_.max_linear_mps > 0.0 && config_.max_linear_mps < 32.0 &&
        std::isfinite(config_.max_angular_radps) && config_.max_angular_radps > 0.0 && config_.max_angular_radps < 32.0 &&
        std::isfinite(config_.odom_max_dt_sec) && config_.odom_max_dt_sec > 0.0 &&
        std::isfinite(config_.odom_xy_variance) && config_.odom_xy_variance >= 0.0 &&
        std::isfinite(config_.odom_yaw_variance) && config_.odom_yaw_variance >= 0.0 &&
        std::isfinite(config_.odom_twist_variance) && config_.odom_twist_variance >= 0.0 &&
        std::isfinite(config_.report_interval_sec) && config_.report_interval_sec >= 1.0 &&
        config_.tx_rate_hz > 0 && config_.tx_rate_hz <= 100;

    const bool names_ok = !config_.port.empty() && !config_.cmd_topic.empty() &&
        !config_.imu_topic.empty() && !config_.odom_topic.empty() &&
        !config_.voltage_topic.empty() && !config_.imu_frame.empty() &&
        !config_.odom_frame.empty() && !config_.base_frame.empty();

    if (!positive || !names_ok)
    {
        RCLCPP_ERROR(node_->get_logger(), "底盘配置无效，请检查数值范围及话题名称");
        return false;
    }
    return true;
}
}  // namespace cardemo
