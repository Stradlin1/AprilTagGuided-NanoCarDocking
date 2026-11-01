#include "manager/master_manager.h"

#include <utility>

namespace cardemo
{
/*
 * @brief 准备主系统管理器与单个任务管理器。
 */
MasterManager::MasterManager(rclcpp::Node::SharedPtr node)
    : node_(std::move(node)), task_manager_(node_)
{
}

/*
 * @brief 从当前 Node 读取全局任务开关。
 */
bool MasterManager::ParamsLoad()
{
    // < 节点通过 launch 配置载入已声明参数，避免重复声明
    if (node_->has_parameter("tasks.base.enable"))
    {
        config_.base_enable = node_->get_parameter("tasks.base.enable").as_bool();
    }
    else
    {
        config_.base_enable = node_->declare_parameter<bool>("tasks.base.enable", true);
    }
    return true;
}

/*
 * @brief 进入初始化阶段，注册启用设备但不触碰硬件。
 */
bool MasterManager::Initialize()
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ != ManagerState::UNINITIALIZED)
        {
            return false;
        }
        state_ = ManagerState::INITIALIZING;
    }

    const bool ready = task_manager_.CreateTasks(config_, [this](bool healthy)
    {
        OnTaskHealth(healthy);
    });

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_ = ready ? ManagerState::READY : ManagerState::FAILED;
    }
    return ready;
}

/*
 * @brief 启动启用设备，底盘任务是本功能包的最低运行能力。
 */
bool MasterManager::StartAllTasks()
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ != ManagerState::READY)
        {
            return false;
        }
        state_ = ManagerState::STARTING;
    }

    const StartReport report = task_manager_.StartAll();
    const bool healthy = report.requested > 0 && report.errors.empty() &&
        report.running == report.requested;
    const bool degraded = report.running > 0 && report.running < report.requested;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (healthy)
        {
            state_ = ManagerState::RUNNING;
        }
        else if (degraded)
        {
            state_ = ManagerState::DEGRADED;
        }
        else
        {
            state_ = ManagerState::FAILED;
        }
    }

    if (healthy || degraded)
    {
        RCLCPP_INFO(node_->get_logger(), "底盘功能包已启动");
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "底盘功能包不可用，请检查任务使能、串口设备及参数");
    }
    return healthy || degraded;
}

/*
 * @brief 在任务已经停止后完成系统资源释放。
 */
void MasterManager::StopAllTasks() noexcept
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ == ManagerState::STOPPED || state_ == ManagerState::STOPPING)
        {
            return;
        }
        state_ = ManagerState::STOPPING;
    }

    task_manager_.StopAll();

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_ = ManagerState::STOPPED;
    }
}

/*
 * @brief 更新实际底盘通信能力，不在系统层读取或解析数据。
 */
void MasterManager::OnTaskHealth(bool healthy)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ == ManagerState::RUNNING && !healthy)
    {
        state_ = ManagerState::DEGRADED;
    }
    else if (state_ == ManagerState::DEGRADED && healthy)
    {
        state_ = ManagerState::RUNNING;
    }
}
}  // namespace cardemo
