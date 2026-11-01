#include <exception>
#include <memory>

#include "manager/master_manager.h"
#include "rclcpp/rclcpp.hpp"

/*
 * @brief 初始化 ROS2、启动底盘任务，阻塞处理订阅事件直到退出。
 * @param argc 启动参数数量。
 * @param argv 启动参数数组。
 * @return 0 为正常退出，非零为初始化或运行失败。
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try
    {
        auto node = std::make_shared<rclcpp::Node>("base");
        cardemo::MasterManager manager(node);

        // < 启动前先校验系统设置与独立任务初始化结果
        if (!manager.ParamsLoad() || !manager.Initialize() || !manager.StartAllTasks())
        {
            exit_code = 1;
        }
        else
        {
            rclcpp::spin(node);
        }

        // < 先完成线程停止与串口关闭，再销毁节点
        manager.StopAllTasks();
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("base"), "底盘程序异常退出：%s", error.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
