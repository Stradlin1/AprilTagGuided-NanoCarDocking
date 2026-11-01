#ifndef PACKAGE_CARDEMO_BASE_TASK_BASE_H_
#define PACKAGE_CARDEMO_BASE_TASK_BASE_H_

#include <mutex>

namespace cardemo
{
/*
 * @brief 设备任务的生命周期公共基类。
 * @note 仅管理任务状态；设备资源由具体任务持有。
 */
class TaskBase
{
public:
    /*
     * @brief 表示任务的生命周期状态。
     */
    enum class TaskState
    {
        CREATED,
        INITIALIZING,
        READY,
        RUNNING,
        RECOVERING,
        STOPPING,
        STOPPED,
        FAILED
    };

    virtual ~TaskBase() = default;
    virtual bool Init() = 0;
    virtual void Process() = 0;
    virtual bool Reconnect() = 0;
    virtual void Release() noexcept = 0;

    /*
     * @brief 获取当前任务状态。
     * @return 受到互斥保护的状态快照。
     */
    TaskState GetState() const;

protected:
    /*
     * @brief 在合法的生命周期边上更新状态。
     * @param next 目标状态。
     * @return 状态转移是否合法。
     */
    bool SetState(TaskState next);

private:
    mutable std::mutex state_mutex_;
    TaskState state_ = TaskState::CREATED;
};
}  // namespace cardemo

#endif  // PACKAGE_CARDEMO_BASE_TASK_BASE_H_
