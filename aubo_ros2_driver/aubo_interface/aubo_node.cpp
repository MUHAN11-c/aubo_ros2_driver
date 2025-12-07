#include "aubo_node.hpp"

// **************************************************************************工具函数
// 返回调用该函数程序的线程id
std::string string_thread_id()
{
  auto hashed = std::hash<std::thread::id>()(std::this_thread::get_id());
  return std::to_string(hashed);
}
// **************************************************************************工具函数

// **************************************************************************功能函数
// 设备连接
int aubo_interface_node::robot_Login()
{
  /** 【连接机器人】接口调用: 登录 ***/
  ret = robotService.robotServiceLogin(SERVER_HOST, SERVER_PORT, "aubo", "123456");
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    std::cerr << "登录成功." << std::endl;
  }
  else
  {
    std::cerr << "登录失败." << std::endl;
    is_connected = false;
  }

  /** 如果是连接真实机械臂，需要对机械臂进行初始化　**/
  aubo_robot_namespace::ROBOT_SERVICE_STATE result;

  // 工具动力学参数
  aubo_robot_namespace::ToolDynamicsParam toolDynamicsParam;
  memset(&toolDynamicsParam, 0, sizeof(toolDynamicsParam));
  ret = robotService.rootServiceRobotStartup(toolDynamicsParam /**工具动力学参数**/,
                                             6 /*碰撞等级*/,
                                             true /*是否允许读取位姿　默认为true*/,
                                             true,    /*保留默认为true */
                                             1000,    /*保留默认为1000 */
                                             result); /*机械臂初始化*/
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    std::cerr << "机械臂初始化成功." << std::endl;
    is_connected = true;
  }
  else
  {
    std::cerr << "机械臂初始化失败." << std::endl;
    is_connected = false;
  }

  // 获取实时路点信息
  robotService.robotServiceRegisterRealTimeRoadPointCallback(aubo_interface_node::RealTimeWaypointCallback, NULL);

  // 获取实时末端速度信息
  robotService.robotServiceRegisterRealTimeEndSpeedCallback(aubo_interface_node::RealTimeEndSpeedCallback, NULL);

  // 获取实时事件信息
  robotService.robotServiceRegisterRobotEventInfoCallback(aubo_interface_node::RealTimeEventInfoCallback, NULL);

  // 获取实时关节状态信息
  robotService.robotServiceRegisterRealTimeJointStatusCallback(aubo_interface_node::RealTimeJointStatusCallback, NULL);
}

// 发布状态
int aubo_interface_node::PublishInfo()
{
  // 实时路点
  // waypoint_mutex.lock();
  aubo_robot_namespace::wayPoint_S waypoint = current_waypoint;
  // waypoint_mutex.unlock();
  // 实时末端速度
  // speed_mutex.lock();
  double speed = current_speed;
  // speed_mutex.unlock();
  // 实时机械臂事件
  // eventInfo_mutex.lock();
  aubo_robot_namespace::RobotEventInfo eventInfo = current_eventInfo;
  // eventInfo_mutex.unlock();

  // 法兰坐标转工具坐标
  aubo_robot_namespace::Pos toolEndPosOnBase; // 工具末端在基坐标系下的位置
  aubo_robot_namespace::Ori toolEndOriOnBase; // 工具末端在基坐标系下的姿态(四元数)
  aubo_robot_namespace::Rpy toolEndRpyOnBase; // 工具末端在基坐标系下的姿态(欧拉角)
  flange2tool(waypoint.cartPos.position, waypoint.orientation,
              toolEndPosOnBase, toolEndOriOnBase, toolEndRpyOnBase);

  // 处理消息
  util::msg::AuboState state_msg;
  state_msg.header.frame_id = "aubo_state";
  state_msg.header.stamp = rclcpp::Clock().now();
  // 当前姿态
  state_msg.current_waypoint.aix_info.resize(0);
  state_msg.current_waypoint.aix_info.clear();
  // 位置信息
  state_msg.current_waypoint.position_x = toolEndPosOnBase.x;
  state_msg.current_waypoint.position_y = toolEndPosOnBase.y;
  state_msg.current_waypoint.position_z = toolEndPosOnBase.z;
  // 姿态信息
  state_msg.current_waypoint.orientation_w = toolEndOriOnBase.w;
  state_msg.current_waypoint.orientation_x = toolEndOriOnBase.x;
  state_msg.current_waypoint.orientation_y = toolEndOriOnBase.y;
  state_msg.current_waypoint.orientation_z = toolEndOriOnBase.z;
  // 欧拉角RPY
  // aubo_robot_namespace::Rpy tempRpy;
  // robotService.quaternionToRPY(waypoint.orientation, tempRpy);
  state_msg.current_waypoint.rx = toolEndRpyOnBase.rx * 57.29578;
  state_msg.current_waypoint.ry = toolEndRpyOnBase.ry * 57.29578;
  state_msg.current_waypoint.rz = toolEndRpyOnBase.rz * 57.29578;
  // 关节信息(路点信息)
  for (int i = 0; i < aubo_robot_namespace::ARM_DOF; i++)
  {
    util::msg::AuboJointInfo joint_info;
    joint_info.joint_index = i + 1;
    joint_info.waypoint_radian = waypoint.jointpos[i]; // 路点信息
    state_msg.current_waypoint.aix_info.emplace_back(joint_info);
  }

  // 末端速度
  state_msg.speed = speed;
  // 实时机械臂事件
  state_msg.event_code = eventInfo.eventCode;
  state_msg.event_content = eventInfo.eventContent;

  // 目标路点
  if (target_waypoint.aix_info.size() == 0)
  {
    // 判断目标位姿是否为空
    state_msg.target_waypoint = state_msg.current_waypoint;
  }
  else
  {
    // targetWaypoint_mutex.lock();
    state_msg.target_waypoint = target_waypoint;
    // targetWaypoint_mutex.unlock();
  }

  // 判断是否在运动
  // is_moving = isReachingTarget(state_msg.current_waypoint, state_msg.target_waypoint);
  // state_msg.is_moving = is_moving;

  // 是否逆解失败
  state_msg.reverse_failure = reverse_failure;

  // 消息发布
  State_Publisher->publish(state_msg);
}

// 运动学正解（关节坐标 -> 笛卡尔坐标）
bool aubo_interface_node::ForwardKinematics(util::msg::AuboPosture &pose)
{
  // 获取机械臂当前的路点信息
  aubo_robot_namespace::wayPoint_S currentWaypoint;
  for (size_t i = 0; i < pose.aix_info.size(); i++)
  {
    currentWaypoint.jointpos[i] = pose.aix_info[i].waypoint_radian;
  }

  // robotService.robotServiceGetCurrentWaypointInfo(currentWaypoint);

  // 根据当前路点的关节角，正解得到目标路点
  aubo_robot_namespace::wayPoint_S targetWaypoint;
  ret = robotService.robotServiceRobotFk(currentWaypoint.jointpos, aubo_robot_namespace::ARM_DOF, targetWaypoint);
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    std::cout << "--------------------正解--------------------" << std::endl;
    std::cout << "正解得到的路点位置："
              << " x = " << targetWaypoint.cartPos.position.x
              << " y = " << targetWaypoint.cartPos.position.y
              << " z = " << targetWaypoint.cartPos.position.z
              << std::endl;
    std::cout << "正解得到的目标路点的姿态（四元数）："
              << " w = " << targetWaypoint.orientation.w
              << " x = " << targetWaypoint.orientation.x
              << " y = " << targetWaypoint.orientation.y
              << " z = " << targetWaypoint.orientation.z
              << std::endl;
    // 四元数转欧拉角
    aubo_robot_namespace::Rpy rpy;
    robotService.quaternionToRPY(targetWaypoint.orientation, rpy);
    std::cout << "正解得到的目标路点的姿态（欧拉角）:"
              << " RX = " << rpy.rx * 180 / M_PI
              << " RY = " << rpy.ry * 180 / M_PI
              << " RZ = " << rpy.rz * 180 / M_PI
              << std::endl;

    pose.position_x = targetWaypoint.cartPos.position.x;
    pose.position_y = targetWaypoint.cartPos.position.y;
    pose.position_z = targetWaypoint.cartPos.position.z;
    pose.orientation_w = targetWaypoint.orientation.w;
    pose.orientation_x = targetWaypoint.orientation.x;
    pose.orientation_y = targetWaypoint.orientation.y;
    pose.orientation_z = targetWaypoint.orientation.z;
    pose.rx = rpy.rx;
    pose.ry = rpy.ry;
    pose.rz = rpy.rz;
  }
  else
  {
    std::cerr << "调用正解函数失败" << std::endl;
  }
}

// 运动学逆解（笛卡尔坐标 -> 关节坐标）
bool aubo_interface_node::ReverseKinematics(util::msg::AuboPosture &pose, aubo_robot_namespace::wayPoint_S current_pose)
{
  // 根据末端位置姿态，来获取逆解集
  aubo_robot_namespace::Pos position; // 期望的位置
  position.x = pose.position_x;
  position.y = pose.position_y;
  position.z = pose.position_z;
  aubo_robot_namespace::Rpy rpy;
  rpy.rx = pose.rx;
  rpy.ry = pose.ry;
  rpy.rz = pose.rz;
  aubo_robot_namespace::Ori orientation; // 期望的姿态
  robotService.RPYToQuaternion(rpy, orientation);
  // int RPYToQuaternion(const aubo_robot_namespace::Rpy &rpy, aubo_robot_namespace::Ori &ori);
  // orientation.w = pose.orientation_w;
  // orientation.x = pose.orientation_x;
  // orientation.y = pose.orientation_y;
  // orientation.z = pose.orientation_z;

  std::vector<aubo_robot_namespace::wayPoint_S>
      wayPointVector; // 逆解的点集
  ret = robotService.robotServiceRobotIk(position, orientation, wayPointVector);

  std::cout << std::endl;
  std::cout << "--------------------逆解集----------------------" << std::endl;
  std::cout << "逆解集的大小： " << wayPointVector.size() << std::endl;
  for (int i = 0; i < wayPointVector.size(); i++)
  {
    std::cout << "第" << i + 1 << "组解：" << std::endl;
    for (int j = 0; j < 6; j++)
    {
      std::cout << "关节" << j + 1 << ": " << wayPointVector[i].jointpos[j] * 180 / M_PI << std::endl;
    }
  }

  // 获取机械臂当前的路点信息
  aubo_robot_namespace::wayPoint_S currentWaypoint;
  robotService.robotServiceGetCurrentWaypointInfo(currentWaypoint);
  // 根据当前路点，获取最优逆解
  aubo_robot_namespace::wayPoint_S wayPoint;
  robotService.robotServiceGetCurrentWaypointInfo(currentWaypoint);
  ret = robotService.robotServiceRobotIk(currentWaypoint.jointpos, position, orientation, wayPoint);
  std::cout << std::endl;
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    pose.aix_info.resize(6);
    std::cout
        << "----------------------最优逆解-----------------------" << std::endl;
    for (int i = 0; i < 6; i++)
    {
      std::cout << "关节" << i + 1 << ": " << wayPoint.jointpos[i] * 180 / M_PI << std::endl;
      pose.aix_info[i].joint_index = i + 1;
      pose.aix_info[i].waypoint_radian = wayPoint.jointpos[i];
    }
    return true;
  }
  else
  {
    std::cerr << "调用逆解函数失败" << std::endl;
    return false;
  }
}

// 对比是否到达目标位姿
bool aubo_interface_node::isReachingTarget(const util::msg::AuboPosture &current, const util::msg::AuboPosture &target)
{
  if (current.aix_info.size() != 6 || target.aix_info.size() != 6)
  {
    return false;
  }

  for (size_t i = 0; i < current.aix_info.size(); i++)
  {
    if (!(areAlmostEqual(current.aix_info[i].waypoint_radian, target.aix_info[i].waypoint_radian)))
      return true;
  }
  return false;
}

// 通过运动参数和关节坐标控制机器人
void aubo_interface_node::gotoPose(double MaxAcc, double MaxValue, util::msg::AuboPosture &target)
{
  // 初始化运动属性
  robotService.robotServiceInitGlobalMoveProfile();

  // 设置关节运动最大加速度
  aubo_robot_namespace::JointVelcAccParam jointMaxAcc;
  jointMaxAcc.jointPara[0] = MaxAcc * M_PI / 180;
  jointMaxAcc.jointPara[1] = MaxAcc * M_PI / 180;
  jointMaxAcc.jointPara[2] = MaxAcc * M_PI / 180;
  jointMaxAcc.jointPara[3] = MaxAcc * M_PI / 180;
  jointMaxAcc.jointPara[4] = MaxAcc * M_PI / 180;
  jointMaxAcc.jointPara[5] = MaxAcc * M_PI / 180;
  robotService.robotServiceSetGlobalMoveJointMaxAcc(jointMaxAcc);

  // 设置关节运动最大速度
  aubo_robot_namespace::JointVelcAccParam jointMaxVelc;
  jointMaxVelc.jointPara[0] = MaxValue * M_PI / 180;
  jointMaxVelc.jointPara[1] = MaxValue * M_PI / 180;
  jointMaxVelc.jointPara[2] = MaxValue * M_PI / 180;
  jointMaxVelc.jointPara[3] = MaxValue * M_PI / 180;
  jointMaxVelc.jointPara[4] = MaxValue * M_PI / 180;
  jointMaxVelc.jointPara[5] = MaxValue * M_PI / 180;
  robotService.robotServiceSetGlobalMoveJointMaxVelc(jointMaxVelc);

  // 起始路点
  double initAngle[6] = {};
  initAngle[0] = target.aix_info[0].waypoint_radian; // 弧度
  initAngle[1] = target.aix_info[1].waypoint_radian;
  initAngle[2] = target.aix_info[2].waypoint_radian;
  initAngle[3] = target.aix_info[3].waypoint_radian;
  initAngle[4] = target.aix_info[4].waypoint_radian;
  initAngle[5] = target.aix_info[5].waypoint_radian;

  // 关节运动到起始路点
  robotService.robotServiceJointMove(initAngle, true);
}

// 控制消息回调函数
void aubo_interface_node::control_sub_cb(const util::msg::AuboControl::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "收到位姿控制指令");

  // targetWaypoint_mutex.lock();
  target_waypoint = msg->pose;
  // targetWaypoint_mutex.unlock();

  // 判断控制坐标类型
  if (msg->is_joint_coordinates)
  {
    // 关节坐标 -> 末端坐标
    ForwardKinematics(target_waypoint);
    // 发送位姿到机器人
    gotoPose(msg->max_acc, msg->max_value, target_waypoint);
  }
  else
  {
    // 笛卡尔坐标
    // 工具坐标 转 末端坐标
    aubo_robot_namespace::Pos toolEndPosOnBase;
    toolEndPosOnBase.x = msg->pose.position_x;
    toolEndPosOnBase.y = msg->pose.position_y;
    toolEndPosOnBase.z = msg->pose.position_z;
    aubo_robot_namespace::Rpy toolEndRpyOnBase;
    toolEndRpyOnBase.rx = msg->pose.rx; // 弧度
    toolEndRpyOnBase.ry = msg->pose.ry;
    toolEndRpyOnBase.rz = msg->pose.rz;
    aubo_robot_namespace::Ori toolEndOriOnBase;
    robotService.RPYToQuaternion(toolEndRpyOnBase, toolEndOriOnBase);

    aubo_robot_namespace::Pos flangeCenterPosOnBase;
    aubo_robot_namespace::Ori flangeCenterOriOnBase;
    aubo_robot_namespace::Rpy flangeCenterRpyOnBase;
    tool2flange(toolEndPosOnBase, toolEndOriOnBase, flangeCenterPosOnBase, flangeCenterOriOnBase, flangeCenterRpyOnBase);

    util::msg::AuboPosture target_waypointOnflange;
    // 关节
    target_waypointOnflange.aix_info.resize(0);
    target_waypointOnflange.aix_info.clear();
    // 位置信息
    target_waypointOnflange.position_x = flangeCenterPosOnBase.x;
    target_waypointOnflange.position_y = flangeCenterPosOnBase.y;
    target_waypointOnflange.position_z = flangeCenterPosOnBase.z;
    // 姿态信息
    target_waypointOnflange.orientation_w = flangeCenterOriOnBase.w;
    target_waypointOnflange.orientation_x = flangeCenterOriOnBase.x;
    target_waypointOnflange.orientation_y = flangeCenterOriOnBase.y;
    target_waypointOnflange.orientation_z = flangeCenterOriOnBase.z;
    // 欧拉角RPY
    target_waypointOnflange.rx = flangeCenterRpyOnBase.rx;
    target_waypointOnflange.ry = flangeCenterRpyOnBase.ry;
    target_waypointOnflange.rz = flangeCenterRpyOnBase.rz;

    reverse_failure = ReverseKinematics(target_waypointOnflange, current_waypoint);
    if (reverse_failure)
      gotoPose(msg->max_acc, msg->max_value, target_waypointOnflange); // 发送位姿到机器人
  }
}

// 获取工具状态服务
void aubo_interface_node::toolService(const std::shared_ptr<util::srv::ToolStatus::Request> request,
                                      std::shared_ptr<util::srv::ToolStatus::Response> response)
{
  RCLCPP_INFO(this->get_logger(), "当前请求时间: %i b: %i", request->header.stamp.sec, request->header.stamp.nanosec);

  // 判断请求类型
  if (request->is_control)
  {
    // 请求赋值
    aubo_robot_namespace::ToolDigitalIOAddr addr2 = static_cast<aubo_robot_namespace::ToolDigitalIOAddr>(request->address);
    aubo_robot_namespace::IO_STATUS value3 = static_cast<aubo_robot_namespace::IO_STATUS>(request->status);

    robotService.robotServiceSetToolDOStatus(addr2, value3);
    if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
    {
      std::cout << "INFO:设置工具端数字量IO的状态成功.  当前设置 addr:" << addr2 << "  状态:" << value3 << std::endl;
      response->is_succeed = true;
    }
    else
    {
      std::cerr << "ERROR:设置工具端数字量IO的状态失败. addr:" << addr2 << std::endl;
      response->is_succeed = false;
    }
  }
  else
  {
    // 获取IO状态
    std::vector<aubo_robot_namespace::RobotIoDesc> statusVector2;
    ret = robotService.robotServiceGetAllToolDigitalIOStatus(statusVector2);

    if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
    {
      std::cout << "INFO:工具端数字量IO的状态:" << std::endl;
      response->io.resize((int)statusVector2.size());
      for (int i = 0; i < (int)statusVector2.size(); i++)
      {
        response->io[statusVector2[i].ioAddr] = statusVector2[i].ioValue;
        std::cout << "名称:" << statusVector2[i].ioName << " 类型:" << statusVector2[i].ioType << "  地址:" << statusVector2[i].ioAddr << "  状态:" << statusVector2[i].ioValue << std::endl;
      }
      response->is_succeed = true;
      std::cout << "INFO:获取工具端数字量IO的状态成功." << std::endl;
    }
    else
    {
      response->is_succeed = false;
      std::cerr << "ERROR:获取工具端数字量IO的状态失败." << std::endl;
    }
  }
}

// **************************************************************************功能函数

// 主节点入口
aubo_interface_node::aubo_interface_node() : Node("aubo_interface_node")
{
  RCLCPP_INFO(this->get_logger(), "aubo_interface_node 主节点已经启动,线程ID: %s ", string_thread_id().c_str());
  // 初始化节点

  // 注册定时器
  timer_ = this->create_wall_timer(100ms, std::bind(&aubo_interface_node ::timer_callback, this));
  // 注册发布publisher
  State_Publisher = this->create_publisher<util::msg::AuboState>("/robot/aubo_state", 700);

  // 注册订阅
  auto sub_opt = rclcpp::SubscriptionOptions();
  sub_opt.callback_group = CallbackGroup_Pos;
  // 控制
  aubo_control_suber = this->create_subscription<util::msg::AuboControl>("/robot/aubo_control", rclcpp::QoS(50), std::bind(&aubo_interface_node::control_sub_cb, this, std::placeholders::_1), sub_opt);

  // 服务
  service_ = this->create_service<util::srv::ToolStatus>("/robot/tool", std::bind(&aubo_interface_node::toolService, this, std::placeholders::_1, std::placeholders::_2));
  // rclcpp::Service<util::srv::ToolStatus::Request>::SharedPtr service = this->create_service<util::srv::ToolStatus::Request>("add_two_ints", std::bind(&aubo_interface_node::control_sub_cb, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(this->get_logger(), "aubo_interface_node 初始化节点完成.");
}

// 定时器回调函数
void aubo_interface_node::timer_callback()
{
  if (is_connected)
  {
    PublishInfo(); // 发布消息
  }
  else
  {
    robot_Login(); // 机器人登录
  }
}

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rcutils_logging_set_logger_level("aubo_interface_node", RCUTILS_LOG_SEVERITY_DEBUG);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto fusionnode = std::make_shared<aubo_interface_node>();
  executor.add_node(fusionnode);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}