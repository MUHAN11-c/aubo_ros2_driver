#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "tf2/LinearMath/Quaternion.h"

int main(int argc, char * argv[])
{
  // 初始化 ROS 2 节点
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "moveit_joint_pose_demo",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // 创建一个日志记录器
  auto const logger = rclcpp::get_logger("moveit_joint_pose_demo");

  // 创建一个单线程执行器，并在一个单独的线程中运行它
  // 这对于 MoveIt! 与 ROS 2 的交互是必需的
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto spinner = std::thread([&executor]() { executor.spin(); });

  // 创建 MoveGroupInterface 实例，用于控制机械臂和夹爪
  // "xarm" 和 "gripper" 是在 SRDF 文件中定义的规划组
  using moveit::planning_interface::MoveGroupInterface;
  auto arm = MoveGroupInterface(node, "xarm");
  auto gripper = MoveGroupInterface(node, "gripper");

  // 设置目标关节角度的容差
  arm.setGoalJointTolerance(0.01);
  gripper.setGoalJointTolerance(0.01);
  // 设置最大速度和加速度的缩放因子
  arm.setMaxVelocityScalingFactor(0.8);
  gripper.setMaxVelocityScalingFactor(0.8);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),"Moveing to joint-space goal: joint_positions");

  // 设置机械臂的目标关节角度
  std::vector<double> arm_joint_positions = {-0.664, -0.775, 0.675, -1.241, -0.473, -1.281};
  arm.setJointValueTarget(arm_joint_positions);
  
  // 创建一个规划，以达到目标关节角度
  auto const [success, plan] = [&arm]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    auto const ok = static_cast<bool>(arm.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // 如果规划成功，则执行规划
  if(success) {
    arm.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planing failed!");
  }

  RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),"Open gripper ...");
  // 设置夹爪的目标关节角度以打开夹爪
  std::vector<double> gripper_joint_positions = {0.65,0.65};
  gripper.setJointValueTarget(gripper_joint_positions);
  gripper.move(); // move() 是一个简化的函数，它会规划并执行运动

  RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),"Close gripper ...");
  // 使用预定义的命名目标 "Close_gripper" 来关闭夹爪
  gripper.setNamedTarget("Close_gripper");
  gripper.move();

  RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),"Moving to pose: Home");
  // 使用预定义的命名目标 "Home" 让机械臂回到初始位置
  arm.setNamedTarget("Home");
  arm.move();

  // 关闭 ROS 2
  rclcpp::shutdown();
  // 等待 spinner 线程结束
  spinner.join();
  return 0;
}