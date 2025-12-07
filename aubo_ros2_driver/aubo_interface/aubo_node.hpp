#ifndef VISION_NODE
#define VISION_NODE

#include <cstdlib>
#include <map>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/time.h>
#include <chrono>
#include <ctime>
#include <random>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <memory>

// 多消息时间同步用
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <Eigen/Core>
#include <Eigen/Dense>

// 自定义消息
#include "util/msg/aubo_state.hpp"
#include "util/msg/aubo_control.hpp"
#include "util/srv/tool_status.hpp"

#include <unistd.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <sstream>
#include <fstream>

#include "util.h"

using namespace std;

#define SEGMENTLEN(x0, y0, x1, y1) (sqrt(pow(((x1) - (x0)), 2.0) + pow(((y1) - (y0)), 2.0)))

#define SERVER_HOST "192.168.2.3"
#define SERVER_PORT 8899
#define IS_PRINT false

// 设备信息（全局变量，方便静态函数访问）
aubo_robot_namespace::wayPoint_S current_waypoint;      // 实时路点
double current_speed;                                   // 实时末端速度
aubo_robot_namespace::RobotEventInfo current_eventInfo; // 实时机械臂事件

// 互斥锁（全局变量，方便静态函数访问）
// std::mutex waypoint_mutex, speed_mutex, eventInfo_mutex, targetWaypoint_mutex;

class aubo_interface_node : public rclcpp::Node
{
public:
  aubo_interface_node();            // ROS节点入口
  virtual ~aubo_interface_node(){}; // 析构
  // 判断是否相等
  bool areAlmostEqual(double a, double b, double epsilon = 1e-3)
  {
    return std::abs(a - b) < epsilon;
  }

  // 用于获取实时路点回调函数
  static void RealTimeWaypointCallback(const aubo_robot_namespace::wayPoint_S *wayPointPtr, void *arg)
  {
    (void)arg;
    aubo_robot_namespace::wayPoint_S waypoint = *wayPointPtr;
    // waypoint_mutex.lock();
    current_waypoint = waypoint;
    // waypoint_mutex.unlock();

    // 打印
    if (IS_PRINT)
      Util::printWaypoint(waypoint);
  }
  // 获取实时末端速度回调函数
  static void RealTimeEndSpeedCallback(double speed, void *arg)
  {
    (void)arg;
    // speed_mutex.lock();
    current_speed = speed;
    // speed_mutex.unlock();

    // 打印
    if (IS_PRINT)
      std::cout << "实时末端速度:" << speed << std::endl;
  }
  // 获取实时机械臂事件回调函数
  static void RealTimeEventInfoCallback(const aubo_robot_namespace::RobotEventInfo *pEventInfo, void *arg)
  {
    (void)arg;
    // eventInfo_mutex.lock();
    current_eventInfo = *pEventInfo;
    // eventInfo_mutex.unlock();

    // 打印
    if (IS_PRINT)
      Util::printEventInfo(*pEventInfo);
  }
  // 获取实时机械臂关节状态（包括工具IO状态）
  static void RealTimeJointStatusCallback(const aubo_robot_namespace::JointStatus *jointStatusPtr, int size, void *arg)
  {
    (void)arg;

    // 打印
    if (IS_PRINT)
      Util::printJointStatus(jointStatusPtr, size);
  }

private:
  void timer_callback();               // 定时器回调函数（用于生成测试用的BoundingBoxes数据）
  rclcpp::TimerBase::SharedPtr timer_; // 定时器

  //****************************************AUBO
  ServiceInterface robotService;
  int ret = aubo_robot_namespace::InterfaceCallSuccCode;

  //****************************************函数定义
  int robot_Login();                                                                                   // 设备连接
  int PublishInfo();                                                                                   // 发布状态
  bool ForwardKinematics(util::msg::AuboPosture &pose);                                                // 运动学正解（关节坐标 -> 笛卡尔坐标）
  bool ReverseKinematics(util::msg::AuboPosture &pose, aubo_robot_namespace::wayPoint_S current_pose); // 运动学逆解（笛卡尔坐标 -> 关节坐标）
  bool isReachingTarget(const util::msg::AuboPosture &current, const util::msg::AuboPosture &target);  // 对比是否到达目标位姿
  void control_sub_cb(const util::msg::AuboControl::SharedPtr msg);                                    // 控制消息回调函数
  void gotoPose(double MaxAcc, double MaxValue, util::msg::AuboPosture &target);                       // 通过运动参数和关节坐标控制机器人

  // 获取工具状态服务
  void toolService(const std::shared_ptr<util::srv::ToolStatus::Request> request, std::shared_ptr<util::srv::ToolStatus::Response> response);
  //****************************************初始化变量
  bool is_connected = false;              // 连接状态
  bool is_moving = false;                 // 正在运动标志位
  bool reverse_failure = false;           // 逆解失败
  util::msg::AuboPosture target_waypoint; // 目标路点，包含关节角度、末端位姿

  //**************************************** 收发消息定义
  // 发布者Publisher定义
  rclcpp::Publisher<util::msg::AuboState>::SharedPtr State_Publisher; // 机器人状态发布
  rclcpp::CallbackGroup::SharedPtr CallbackGroup_Pos;                 // 回调组
  rclcpp::Subscription<util::msg::AuboControl>::SharedPtr aubo_control_suber;
  rclcpp::Service<util::srv::ToolStatus>::SharedPtr service_;

  // 工具坐标 与 法兰坐标转换
  void flange2tool(const aubo_robot_namespace::Pos &flangeCenterPosOnBase, const aubo_robot_namespace::Ori &flangeCenterOriOnBase,
                   aubo_robot_namespace::Pos &toolEndPosOnBase, aubo_robot_namespace::Ori &toolEndOriOnBase, aubo_robot_namespace::Rpy &toolEndRpyOnBase)
  {
    // aubo_robot_namespace::Pos flangeCenterPosOnBase; // 法兰盘中心在基坐标系下的位置
    // flangeCenterPosOnBase.x = -0.374741;
    // flangeCenterPosOnBase.y = -0.534099;
    // flangeCenterPosOnBase.z = 0.198738;

    // aubo_robot_namespace::Rpy flangeCenterRpyOnBase; // 法兰盘中心在基坐标系下的姿态（欧拉角）
    // flangeCenterRpyOnBase.rx = 179.956696 * M_PI / 180;
    // flangeCenterRpyOnBase.ry = -5.516838 * M_PI / 180 * M_PI / 180;
    // flangeCenterRpyOnBase.rz = -91.337303 * M_PI / 180;

    // aubo_robot_namespace::Ori flangeCenterOriOnBase;                            // 法兰盘中心在基坐标系下的姿态（四元数）
    // robotService.RPYToQuaternion(flangeCenterRpyOnBase, flangeCenterOriOnBase); // 欧拉角转四元数

    aubo_robot_namespace::CoordCalibrateByJointAngleAndTool baseCoord; // 基坐标系
    baseCoord.coordType = aubo_robot_namespace::BaseCoordinate;

    aubo_robot_namespace::ToolInEndDesc toolInEndDesc; // 工具参数
    toolInEndDesc.toolInEndPosition.x = 0;
    toolInEndDesc.toolInEndPosition.y = 0;
    toolInEndDesc.toolInEndPosition.z = 0.15;
    toolInEndDesc.toolInEndOrientation.w = 1;
    toolInEndDesc.toolInEndOrientation.x = 0;
    toolInEndDesc.toolInEndOrientation.y = 0;
    toolInEndDesc.toolInEndOrientation.z = 0;

    // aubo_robot_namespace::Pos toolEndPosOnBase; // 工具末端在基坐标系下的位置
    // aubo_robot_namespace::Ori toolEndOriOnBase; // 工具末端在基坐标系下的姿态

    // 将法兰盘中心在基坐标系下的位置和姿态转成工具在基坐标系下的位置和姿态
    robotService.baseToUserCoordinate(flangeCenterPosOnBase, flangeCenterOriOnBase, baseCoord, toolInEndDesc, toolEndPosOnBase, toolEndOriOnBase);

    // std::cout << "工具末端在基坐标系下的位置: ";
    // std::cout << "(" << toolEndPosOnBase.x << ", " << toolEndPosOnBase.y << ", " << toolEndPosOnBase.z << ")";
    // std::cout << std::endl;

    // std::cout << "工具末端在基坐标系下的姿态（四元数）: ";
    // std::cout << "(" << toolEndOriOnBase.w << ", " << toolEndOriOnBase.x << ", " << toolEndOriOnBase.y << ", " << toolEndOriOnBase.z << ")";
    // std::cout << std::endl;

    // aubo_robot_namespace::Rpy toolEndRpyOnBase;
    robotService.quaternionToRPY(toolEndOriOnBase, toolEndRpyOnBase);
    // std::cout << "工具末端在基坐标系下的姿态（欧拉角）: ";
    // std::cout << "(" << toolEndRpyOnBase.rx * 180 / M_PI << ", " << toolEndRpyOnBase.ry * 180 / M_PI << ", " << toolEndRpyOnBase.rz * 180 / M_PI << ")";
    // std::cout << std::endl;
  }

  // 工具坐标 与 法兰坐标转换
  void tool2flange(const aubo_robot_namespace::Pos &toolEndPosOnBase, const aubo_robot_namespace::Ori &toolEndOriOnBase,
                   aubo_robot_namespace::Pos &flangeCenterPosOnBase, aubo_robot_namespace::Ori &flangeCenterOriOnBase, aubo_robot_namespace::Rpy &flangeCenterRpyOnBase)
  {
    // aubo_robot_namespace::Pos toolEndPosOnBase; // 工具末端在基坐标系下的位置
    // toolEndPosOnBase.x = -0.375099;
    // toolEndPosOnBase.y = -0.534847;
    // toolEndPosOnBase.z = -0.251261;

    // aubo_robot_namespace::Ori toolEndOriOnBase; // 工具末端在基坐标系下的姿态（四元数）
    // aubo_robot_namespace::Rpy toolEndRpyOnBase; // 工具末端在基坐标系下的姿态（欧拉角）
    // toolEndRpyOnBase.rx = 179.957 * M_PI / 180;
    // toolEndRpyOnBase.ry = -0.096287 * M_PI / 180;
    // toolEndRpyOnBase.rz = -91.3373 * M_PI / 180;
    // robotService.RPYToQuaternion(toolEndRpyOnBase, toolEndOriOnBase);

    aubo_robot_namespace::CoordCalibrateByJointAngleAndTool baseCoord;
    baseCoord.coordType = aubo_robot_namespace::BaseCoordinate;

    aubo_robot_namespace::ToolInEndDesc toolInEndDesc; // 工具参数
    toolInEndDesc.toolInEndPosition.x = 0;
    toolInEndDesc.toolInEndPosition.y = 0;
    toolInEndDesc.toolInEndPosition.z = 0.15;
    toolInEndDesc.toolInEndOrientation.w = 1;
    toolInEndDesc.toolInEndOrientation.x = 0;
    toolInEndDesc.toolInEndOrientation.y = 0;
    toolInEndDesc.toolInEndOrientation.z = 0;

    // aubo_robot_namespace::Pos flangeCenterPosOnBase; // 法兰盘中心在基坐标系下的位置
    // aubo_robot_namespace::Ori flangeCenterOriOnBase; // 法兰盘中心在基坐标系下的姿态（四元数）

    // 将工具末端在基坐标系下的位置和姿态转成法兰盘中心在基坐标系下的位置和姿态
    robotService.userToBaseCoordinate(toolEndPosOnBase, toolEndOriOnBase, baseCoord, toolInEndDesc, flangeCenterPosOnBase, flangeCenterOriOnBase);

    // std::cout << "法兰盘中心在基坐标系下的位置: ";
    // std::cout << "(" << flangeCenterPosOnBase.x << ", " << flangeCenterPosOnBase.y << ", " << flangeCenterPosOnBase.z << ")";
    // std::cout << std::endl;

    // std::cout << "法兰盘中心在基坐标系下的姿态（四元数）: ";
    // std::cout << "(" << flangeCenterOriOnBase.w << ", " << flangeCenterOriOnBase.x << ", " << flangeCenterOriOnBase.y << ", " << flangeCenterOriOnBase.z << ")";
    // std::cout << std::endl;

    // aubo_robot_namespace::Rpy flangeCenterRpyOnBase; // 法兰盘中心在基坐标系下的姿态（欧拉角）
    robotService.quaternionToRPY(flangeCenterOriOnBase, flangeCenterRpyOnBase);
    // std::cout << "法兰盘中心在基坐标系下的姿态（欧拉角）: ";
    // std::cout << "(" << flangeCenterRpyOnBase.rx * 180 / M_PI << ", " << flangeCenterRpyOnBase.ry * 180 / M_PI << ", " << flangeCenterRpyOnBase.rz * 180 / M_PI << ")";
    // std::cout << std::endl;
  }
};
#endif