#ifndef PACKAGE_CARDEMO_BASE_TASK_MANAGER_H_
#define PACKAGE_CARDEMO_BASE_TASK_MANAGER_H_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "task/task_base.h"

namespace cardemo
{
/*
 * @brief 已验证的全局任务开关，独立于具体设备参数。
 */
struct SystemConfig
{
    bool base_enable = true;
};

/*
 * @brief 单个任务的启动结果，失败报告不被清理状态覆盖。
 */
struct StartReport
{
    std::size_t requested = 0;
    std::size_t running = 0;
    std::vector<std::string> errors;
};

/*
 * @brief 集中管理启用任务的唯一所有权和启停顺序。
 */
class TaskManager
{
public:
    /*
     * @brief 构造任务管理器，仅持有共享节点引用。
     */
    explicit TaskManager(rclcpp::Node::SharedPtr node);

    /*
     * @brief 根据开关构造任务并注入事件通知。
     */
    bool CreateTasks(const SystemConfig& config, const std::function<void(bool)>& on_health);

    /*
     * @brief 接收任务唯一所有权。
     */
    bool AddTask(std::unique_ptr<TaskBase> task);

    /*
     * @brief 按计划逐一执行多态初始化并保留失败结果。
     */
    StartReport StartAll();

    /*
     * @brief 按逆序安全停止并销毁全部任务。
     */
    void StopAll() noexcept;

private:
    rclcpp::Node::SharedPtr node_;
    std::vector<std::unique_ptr<TaskBase>> tasks_;
};
}  // namespace cardemo

#endif  // PACKAGE_CARDEMO_BASE_TASK_MANAGER_H_
