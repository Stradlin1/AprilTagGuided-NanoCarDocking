#include "task/task_manager.h"

#include <new>
#include <utility>

#include "task/base_task.h"

namespace cardemo
{
/*
 * @brief 保存将被所有 Task 共用的 ROS2 节点。
 */
TaskManager::TaskManager(rclcpp::Node::SharedPtr node)
    : node_(std::move(node))
{
}

/*
 * @brief 按启用开关创建底盘任务，构造期不打开串口。
 */
bool TaskManager::CreateTasks(const SystemConfig& config, const std::function<void(bool)>& on_health)
{
    if (!config.base_enable)
    {
        RCLCPP_INFO(node_->get_logger(), "底盘任务已禁用");
        return true;
    }

    // < 仅启用任务会拥有实例；不引入额外的硬件驱动管理类
    return AddTask(std::make_unique<BaseTask>(node_, on_health));
}

/*
 * @brief 将构造完成的任务注册进唯一拥有型容器。
 */
bool TaskManager::AddTask(std::unique_ptr<TaskBase> task)
{
    if (!task)
    {
        return false;
    }

    tasks_.push_back(std::move(task));
    return true;
}

/*
 * @brief 分任务执行 Init，失败仅释放该任务并保存错误结果。
 */
StartReport TaskManager::StartAll()
{
    StartReport report;
    for (auto& task : tasks_)
    {
        ++report.requested;
        bool succeeded = false;
        try
        {
            succeeded = task->Init() && task->GetState() == TaskBase::TaskState::RUNNING;
        }
        catch (const std::bad_alloc&)
        {
            throw;
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(node_->get_logger(), "底盘任务启动异常：%s", error.what());
        }

        if (succeeded)
        {
            ++report.running;
        }
        else
        {
            report.errors.emplace_back("底盘设备未能完成初始化");
            task->Release();
        }
    }

    return report;
}

/*
 * @brief 先停止任务内部活动，再释放任务持有对象。
 */
void TaskManager::StopAll() noexcept
{
    for (auto it = tasks_.rbegin(); it != tasks_.rend(); ++it)
    {
        (*it)->Release();
    }
    tasks_.clear();
}
}  // namespace cardemo
