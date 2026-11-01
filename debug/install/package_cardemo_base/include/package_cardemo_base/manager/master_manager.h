#ifndef PACKAGE_CARDEMO_BASE_MASTER_MANAGER_H_
#define PACKAGE_CARDEMO_BASE_MASTER_MANAGER_H_

#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "task/task_manager.h"

namespace cardemo
{
/*
 * @brief 管理底盘功能包的系统级启动、可用性与停止决策。
 */
class MasterManager
{
public:
    /*
     * @brief 系统层状态，仅描述整个功能包的可运行能力。
     */
    enum class ManagerState
    {
        UNINITIALIZED,
        INITIALIZING,
        READY,
        STARTING,
        RUNNING,
        DEGRADED,
        STOPPING,
        STOPPED,
        FAILED
    };

    /*
     * @brief 保存单个共享节点，不创建额外 ROS2 节点。
     */
    explicit MasterManager(rclcpp::Node::SharedPtr node);

    /*
     * @brief 读取系统级 enable 开关。
     */
    bool ParamsLoad();

    /*
     * @brief 构造并注册已经启用的任务。
     */
    bool Initialize();

    /*
     * @brief 初始化启用的设备并判断系统运行能力。
     */
    bool StartAllTasks();

    /*
     * @brief 主动退出时停止所有任务。
     */
    void StopAllTasks() noexcept;

private:
    /*
     * @brief 接收设备故障与恢复的状态事件，不处理设备原始帧。
     */
    void OnTaskHealth(bool healthy);

    rclcpp::Node::SharedPtr node_;
    TaskManager task_manager_;
    SystemConfig config_{};
    std::mutex state_mutex_;
    ManagerState state_ = ManagerState::UNINITIALIZED;
};
}  // namespace cardemo

#endif  // PACKAGE_CARDEMO_BASE_MASTER_MANAGER_H_
