#include "task/task_base.h"

namespace cardemo
{
/*
 * @brief 返回任务生命周期的线程安全快照。
 */
TaskBase::TaskState TaskBase::GetState() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
}

/*
 * @brief 校验并提交生命周期状态变化。
 * @param next 目标状态。
 * @return true 表示合法或幂等；false 表示拒绝非法转移。
 */
bool TaskBase::SetState(TaskState next)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ == next)
    {
        return true;
    }

    bool allowed = false;
    switch (state_)
    {
        case TaskState::CREATED:
            allowed = next == TaskState::INITIALIZING || next == TaskState::STOPPING;
            break;
        case TaskState::INITIALIZING:
            allowed = next == TaskState::READY || next == TaskState::RUNNING ||
                next == TaskState::FAILED || next == TaskState::STOPPING;
            break;
        case TaskState::READY:
            allowed = next == TaskState::RUNNING || next == TaskState::FAILED ||
                next == TaskState::STOPPING;
            break;
        case TaskState::RUNNING:
            allowed = next == TaskState::RECOVERING || next == TaskState::FAILED ||
                next == TaskState::STOPPING;
            break;
        case TaskState::RECOVERING:
            allowed = next == TaskState::RUNNING || next == TaskState::FAILED ||
                next == TaskState::STOPPING;
            break;
        case TaskState::FAILED:
            allowed = next == TaskState::STOPPING;
            break;
        case TaskState::STOPPING:
            allowed = next == TaskState::STOPPED;
            break;
        case TaskState::STOPPED:
            allowed = false;
            break;
    }

    if (allowed)
    {
        state_ = next;
    }
    return allowed;
}
}  // namespace cardemo
