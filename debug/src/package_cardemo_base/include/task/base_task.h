#ifndef PACKAGE_CARDEMO_BASE_BASE_TASK_H_
#define PACKAGE_CARDEMO_BASE_BASE_TASK_H_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "task/task_base.h"

namespace cardemo
{
/*
 * @brief 底盘通信、运动控制及三个传感器话题的完整任务。
 * @note 串口唯一读写者为 Process 工作线程，ROS 订阅回调只保存最新命令。
 */
class BaseTask final : public TaskBase
{
public:
    using HealthCallback = std::function<void(bool)>;

    /*
     * @brief 创建轻量任务对象，不提前打开设备。
     * @param node 共享 ROS2 节点。
     * @param on_health 连接可用性变化通知。
     */
    BaseTask(rclcpp::Node::SharedPtr node, HealthCallback on_health);

    /*
     * @brief 保证析构前停止任务线程与设备访问。
     */
    ~BaseTask() override;

    bool Init() override;
    void Process() override;
    bool Reconnect() override;
    void Release() noexcept override;

private:
    /*
     * @brief 保存串口与对外消息参数；全部值在加载后校验。
     */
    struct Config
    {
        std::string port = "/dev/ttyACM0";
        int baudrate = 115200;
        std::string cmd_topic = "/cmd_vel";
        std::string imu_topic = "/cardemo/imu/mpu6050/data_raw";
        std::string odom_topic = "/cardemo/odom/wheel/data_raw";
        std::string voltage_topic = "/cardemo/voltage";
        std::string imu_frame = "imu_link";
        std::string odom_frame = "odom";
        std::string base_frame = "base_link";
        double accel_lsb_per_g = 16384.0;
        double gyro_lsb_per_dps = 131.0;
        double cmd_timeout_sec = 2.0;
        double max_linear_mps = 1.0;
        double max_angular_radps = 2.0;
        double odom_max_dt_sec = 0.25;
        double odom_xy_variance = 0.05;
        double odom_yaw_variance = 0.10;
        double odom_twist_variance = 0.10;
        double report_interval_sec = 5.0;
        int tx_rate_hz = 20;
    };

    /*
     * @brief 最近一个统计窗口的已处理事件计数。
     */
    struct Counters
    {
        uint64_t rx = 0;
        uint64_t imu = 0;
        uint64_t odom = 0;
        uint64_t voltage = 0;
        uint64_t tx = 0;
    };

    bool LoadConfig();
    bool OpenSerial();
    void CloseSerial() noexcept;
    void ConsumeBytes(const uint8_t* bytes, std::size_t size);
    void ProcessStatusFrame(const uint8_t* frame);
    void PublishImu(const uint8_t* frame, const builtin_interfaces::msg::Time& stamp);
    void PublishOdom(const uint8_t* frame, const builtin_interfaces::msg::Time& stamp,
                     const std::chrono::steady_clock::time_point& arrival);
    void PublishVoltage(const uint8_t* frame);
    void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr message);
    bool SendCommand(const std::chrono::steady_clock::time_point& now);
    bool WriteFrame(const uint8_t* data, std::size_t size);
    void ReportFrequency(const std::chrono::steady_clock::time_point& now);

    static int16_t ReadInt16(const uint8_t* ptr);
    static void WriteInt16(uint8_t* ptr, int16_t value);
    static uint8_t Xor(const uint8_t* ptr, std::size_t size);

    rclcpp::Node::SharedPtr node_;
    HealthCallback on_health_;
    Config config_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_subscription_;

    std::atomic<bool> stop_requested_{false};
    std::thread process_thread_;
    int serial_fd_ = -1;
    int stop_event_fd_ = -1;
    std::array<uint8_t, 512> rx_buffer_{};
    std::size_t rx_size_ = 0;

    std::mutex cmd_mutex_;
    geometry_msgs::msg::Twist latest_cmd_;
    std::chrono::steady_clock::time_point last_cmd_time_{};
    bool command_seen_ = false;
    bool watchdog_active_ = false;

    double odom_x_ = 0.0;
    double odom_y_ = 0.0;
    double odom_yaw_ = 0.0;
    bool odom_time_valid_ = false;
    std::chrono::steady_clock::time_point last_odom_time_{};
    Counters counters_{};
    std::chrono::steady_clock::time_point last_report_time_{};
};
}  // namespace cardemo

#endif  // PACKAGE_CARDEMO_BASE_BASE_TASK_H_
