#include <thread>
#include <memory>

// ROS includes
#include "controller_manager/controller_manager.hpp"
#include "rclcpp/rclcpp.hpp"
// #include "realtime_tools/thread_priority.hpp"
#include "realtime_tools/realtime_helpers.hpp"

int main(int argc, char **argv)
{
    // 初始化ROS 2
    rclcpp::init(argc, argv);

    // 创建一个多线程执行器
    std::shared_ptr<rclcpp::Executor> e =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    // 创建控制器管理器实例
    auto controller_manager =
        std::make_shared<controller_manager::ControllerManager>(
            e, "controller_manager");

    // 控制循环线程
    std::thread control_loop([controller_manager]()
                             {
        // 尝试为线程配置实时调度
        if (!realtime_tools::configure_sched_fifo(50)) {
            RCLCPP_WARN(controller_manager->get_logger(),
                        "Could not enable FIFO RT scheduling policy");
        }

        // 根据控制器管理器的更新速率计算控制循环周期
        auto const period = std::chrono::nanoseconds(
            1'000'000'000 / controller_manager->get_update_rate());
        // 从控制器管理器获取当前时间
        auto const cm_now =
            std::chrono::nanoseconds(controller_manager->now().nanoseconds());
        // 设置下一次迭代的时间
        std::chrono::time_point<std::chrono::system_clock,
                                std::chrono::nanoseconds>
            next_iteration_time{ cm_now };

        // 存储上一次的时间以计算循环周期
        rclcpp::Time previous_time = controller_manager->now();

        // 主控制循环
        while (rclcpp::ok()) {
            // 计算自上次迭代以来经过的时间
            auto const current_time = controller_manager->now();
            auto const measured_period = current_time - previous_time;
            previous_time = current_time;

            // 执行控制器管理器的更新周期
            controller_manager->read(controller_manager->now(),
                                     measured_period);
            controller_manager->update(controller_manager->now(),
                                       measured_period);
            controller_manager->write(controller_manager->now(),
                                      measured_period);

            // 休眠直到下一次迭代时间
            next_iteration_time += period;
            std::this_thread::sleep_until(next_iteration_time);
        } });

    // 将控制器管理器节点添加到执行器并旋转
    e->add_node(controller_manager);
    e->spin();

    // 等待控制循环线程结束
    control_loop.join();

    // 关闭ROS 2
    rclcpp::shutdown();

    return 0;
}