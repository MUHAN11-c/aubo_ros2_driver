#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "tf2/LinearMath/Quaternion.h"

int main(int argc, char * argv[])
{
  // 初始化 ROS 2 节点
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "hello_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // 创建一个日志记录器
  auto const logger = rclcpp::get_logger("hello_moveit");
  // 创建 MoveGroupInterface 实例，用于与 MoveIt 进行交互
  // "aubo_e5" 是在 MoveIt 配置中定义的规划组名称
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_interface = MoveGroupInterface(node, "aubo_e5");

  // 设置机械臂末端执行器的目标姿态
 
  auto const target_pose = []{
    tf2::Quaternion q;
    // 设置姿态，绕 Y 轴旋转 90 度
    q.setRPY(0, 3.1415926/2.0,0);
    geometry_msgs::msg::Pose msg;
    // 设置目标位置
    msg.position.x = 0.3;
    msg.position.y = 0.1;
    msg.position.z = 0.25;
    // 设置目标方向
    msg.orientation.x= q.x();
    msg.orientation.y= q.y();
    msg.orientation.z= q.z();
    msg.orientation.w= q.w();
    return msg;
  }();
  move_group_interface.setPoseTarget(target_pose);

  // 创建一个规划，以达到目标姿态
  auto const [success, plan] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    // plan() 函数进行运动规划，如果成功则返回 true
    auto const ok = static_cast<bool>(move_group_interface.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // 如果规划成功，则执行规划
  if(success) {
    move_group_interface.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planing failed!");
  }

  // 关闭 ROS 2
  rclcpp::shutdown();
  return 0;
}