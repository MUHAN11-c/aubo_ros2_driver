// Copyright 2020 ROS2-Control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may not- use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <errno.h>
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_helpers.hpp"

using namespace std::chrono_literals;

namespace
{
// 参考: https://man7.org/linux/man-pages/man2/sched_setparam.2.html
// 此值用于将主循环配置为使用 SCHED_FIFO 调度
// 我们使用一个中间的实时优先级，以便为用户提供最大的灵活性
int const kSchedPriority = 50;

}  // namespace

int main(int argc, char ** argv)
{
  // 初始化 ROS 2
  rclcpp::init(argc, argv);

  // 创建一个多线程执行器来处理回调
  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  std::string manager_node_name = "controller_manager";

  // 创建 ControllerManager 实例
  auto cm = std::make_shared<controller_manager::ControllerManager>(executor, manager_node_name);

  // 检查是否使用仿真时间
  const bool use_sim_time = cm->get_parameter_or("use_sim_time", false);

  // 检查系统是否支持实时调度
  const bool has_realtime = realtime_tools::has_realtime_kernel();
  // 根据参数或是否支持实时来决定是否锁定内存
  const bool lock_memory = cm->get_parameter_or<bool>("lock_memory", has_realtime);
  if (lock_memory)
  {
    // 锁定内存以提高实时性能
    const auto lock_result = realtime_tools::lock_memory();
    if (!lock_result.first)
    {
      RCLCPP_WARN(cm->get_logger(), "Unable to lock the memory: '%s'", lock_result.second.c_str());
    }
  }

  RCLCPP_INFO(cm->get_logger(), "update rate is %d Hz", cm->get_update_rate());
  // 获取控制循环线程的优先级
  const int thread_priority = cm->get_parameter_or<int>("thread_priority", kSchedPriority);
  RCLCPP_INFO(
    cm->get_logger(), "Spawning %s RT thread with scheduler priority: %d", cm->get_name(),
    thread_priority);

  // 创建一个单独的线程来运行控制循环
  std::thread cm_thread(
    [cm, thread_priority, use_sim_time]()
    {
      rclcpp::Parameter cpu_affinity_param;
      // 检查是否设置了 CPU 亲和性参数
      if (cm->get_parameter("cpu_affinity", cpu_affinity_param))
      {
        std::vector<int> cpus = {};
        if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          cpus = {static_cast<int>(cpu_affinity_param.as_int())};
        }
        else if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
        {
          const auto cpu_affinity_param_array = cpu_affinity_param.as_integer_array();
          std::for_each(
            cpu_affinity_param_array.begin(), cpu_affinity_param_array.end(),
            [&cpus](int cpu) { cpus.push_back(static_cast<int>(cpu)); });
        }
        // 设置当前线程的 CPU 亲和性
        const auto affinity_result = realtime_tools::set_current_thread_affinity(cpus);
        if (!affinity_result.first)
        {
          RCLCPP_WARN(
            cm->get_logger(), "Unable to set the CPU affinity : '%s'",
            affinity_result.second.c_str());
        }
      }

      // 配置线程为先进先出（FIFO）实时调度策略
      if (!realtime_tools::configure_sched_fifo(thread_priority))
      {
        RCLCPP_WARN(
          cm->get_logger(),
          "Could not enable FIFO RT scheduling policy: with error number <%i>(%s). See "
          "[https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html] "
          "for details on how to enable realtime scheduling.",
          errno, strerror(errno));
      }
      else
      {
        RCLCPP_INFO(
          cm->get_logger(), "Successful set up FIFO RT scheduling policy with priority %i.",
          thread_priority);
      }

      // 计算控制循环的周期
      auto const period = std::chrono::nanoseconds(1'000'000'000 / cm->get_update_rate());
      auto const cm_now = std::chrono::nanoseconds(cm->now().nanoseconds());
      // 设置下一次迭代的开始时间
      std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds>
        next_iteration_time{cm_now};

      // 用于计算循环的实际周期
      rclcpp::Time previous_time = cm->now();

      // 主控制循环
      while (rclcpp::ok())
      {
        // 计算自上次迭代以来的实际时间
        auto const current_time = cm->now();
        auto const measured_period = current_time - previous_time;
        previous_time = current_time;

        // 执行 ros2_control 的更新循环
        cm->read(cm->now(), measured_period);
        cm->update(cm->now(), measured_period);
        cm->write(cm->now(), measured_period);

        // 等待直到周期的结束
        next_iteration_time += period;
        if (use_sim_time)
        {
          // 如果使用仿真时间，则使用 ROS 时钟休眠
          cm->get_clock()->sleep_until(current_time + period);
        }
        else
        {
          // 否则，使用系统时钟休眠
          std::this_thread::sleep_until(next_iteration_time);
        }
      }
    });

  // 将 ControllerManager 节点添加到执行器
  executor->add_node(cm);
  // 启动执行器，开始处理 ROS 2 事件
  executor->spin();
  // 等待控制循环线程结束
  cm_thread.join();
  // 关闭 ROS 2
  rclcpp::shutdown();
  return 0;
}