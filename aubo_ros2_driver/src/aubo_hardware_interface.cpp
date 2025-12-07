/**
 * @file aubo_hardware_interface.cpp
 * @brief Aubo 机器人硬件接口实现文件
 * 
 * 实现 ros2_control 框架的硬件接口，提供与 Aubo 机器人的通信和控制功能。
 * 支持位置控制和速度控制模式，通过回调函数高效获取机器人状态。
 */

#include "aubo_hardware_interface.h"
#include <pluginlib/class_list_macros.hpp>
#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <chrono>
#include <thread>
#include <algorithm>
#include <cmath>

namespace aubo_driver
{
// ========== 静态成员变量定义 ==========
aubo_robot_namespace::wayPoint_S AuboHardwareInterface::current_waypoint_;
double AuboHardwareInterface::current_speed_ = 0.0;
std::array<aubo_robot_namespace::JointStatus, 6> AuboHardwareInterface::current_joint_status_;
aubo_robot_namespace::RobotEventInfo AuboHardwareInterface::current_event_info_;
std::mutex AuboHardwareInterface::waypoint_mutex_;
std::mutex AuboHardwareInterface::speed_mutex_;
std::mutex AuboHardwareInterface::joint_status_mutex_;
std::mutex AuboHardwareInterface::event_info_mutex_;

/**
 * @brief AuboHardwareInterface 类的析构函数
 * 
 * 清理资源，断开机器人连接
 */
AuboHardwareInterface::~AuboHardwareInterface()
{
  if (is_connected && robotService)
  {
    stop();
  }
}

/**
 * @brief 激活硬件接口，连接并初始化机器人。
 *
 * @return 如果初始化成功，则返回 true；否则返回 false。
 */
bool AuboHardwareInterface::OnActive()
{
  // 从硬件参数中获取机器人 IP 地址
  robot_ip_ = info_.hardware_parameters["robot_ip"];
  
  // 创建 ServiceInterface 实例
  robotService = std::make_shared<ServiceInterface>();
  if (!robotService)
  {
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"), "无法创建 ServiceInterface 实例");
    return false;
  }

  // 登录机器人服务
  ret = robotService->robotServiceLogin(robot_ip_.c_str(), 8899, "aubo", "123456");
  if (ret != aubo_robot_namespace::InterfaceCallSuccCode)
  {
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"), "机器人登录失败，IP: %s", robot_ip_.c_str());
    is_connected = false;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "机器人登录成功，IP: %s", robot_ip_.c_str());

  // 初始化机械臂
  aubo_robot_namespace::ROBOT_SERVICE_STATE result;
  aubo_robot_namespace::ToolDynamicsParam toolDynamicsParam;
  memset(&toolDynamicsParam, 0, sizeof(toolDynamicsParam));
  
  ret = robotService->rootServiceRobotStartup(toolDynamicsParam, 6, true, true, 1000, result);
  if (ret != aubo_robot_namespace::InterfaceCallSuccCode)
  {
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"), "机械臂初始化失败");
    is_connected = false;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "机械臂初始化成功");
  is_connected = true;

  // 注册实时路点回调函数（用于高效获取关节位置数据）
  robotService->robotServiceRegisterRealTimeRoadPointCallback(RealTimeWaypointCallback, nullptr);
  
  // 注册实时末端速度回调函数（目前未使用，保留用于未来扩展）
  robotService->robotServiceRegisterRealTimeEndSpeedCallback(RealTimeEndSpeedCallback, nullptr);
  
  // 注册实时关节状态回调函数（用于获取关节电流、速度、电压、温度等信息）
  robotService->robotServiceRegisterRealTimeJointStatusCallback(RealTimeJointStatusCallback, nullptr);
  
  // 注册机器人事件信息回调函数（用于获取机器人事件信息）
  robotService->robotServiceRegisterRobotEventInfoCallback(RealTimeEventInfoCallback, nullptr);

  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "已注册实时数据回调函数");
  
  // 初始化诊断信息
  memset(&robot_diagnosis_, 0, sizeof(robot_diagnosis_));
  
  // 主动查询一次诊断信息
  updateRobotDiagnosis();
  
  // 初始化运动属性（用于实时控制）
  initMotionProfile();
  
  return true;
}

/**
 * @brief ros2_control 生命周期：配置阶段
 * 
 * 初始化状态标志和变量，为后续激活做准备。
 * 
 * @param previous_state 先前的生命周期状态（未使用）
 * @return 配置成功返回 SUCCESS
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_configure(const rclcpp_lifecycle::State& previous_state)
{
  (void)previous_state;
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "配置硬件接口...");
  
  // 初始化变量
  initialized_ = false;
  controllers_initialized_ = false;
  position_controller_running_ = false;
  velocity_controller_running_ = false;
  robot_program_running_ = false;
  first_read_ = true;
  motion_profile_initialized_ = false;
  
  // 初始化上一次发送的关节角度
  for (size_t i = 0; i < 6; ++i)
  {
    last_sent_joint_angles_[i] = 0.0;
  }
  
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "硬件接口配置完成");
  return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief ros2_control 生命周期：清理阶段
 * 
 * 断开机器人连接，清理资源。
 * 
 * @param previous_state 先前的生命周期状态（未使用）
 * @return 清理成功返回 SUCCESS
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_cleanup(const rclcpp_lifecycle::State& previous_state)
{
  (void)previous_state;
  RCLCPP_DEBUG(rclcpp::get_logger("AuboHardwareInterface"), "清理硬件接口");
  return stop();
}

/**
 * @brief ros2_control 生命周期：关闭阶段
 * 
 * 断开机器人连接，清理资源。
 * 
 * @param previous_state 先前的生命周期状态（未使用）
 * @return 关闭成功返回 SUCCESS
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_shutdown(const rclcpp_lifecycle::State& previous_state)
{
  (void)previous_state;
  RCLCPP_DEBUG(rclcpp::get_logger("AuboHardwareInterface"), "关闭硬件接口");
  return stop();
}

/**
 * @brief 停止硬件接口并清理资源
 */
hardware_interface::CallbackReturn AuboHardwareInterface::stop()
{
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "正在停止硬件接口...");

  // 停止控制器
  position_controller_running_ = false;
  velocity_controller_running_ = false;

  // 断开 ServiceInterface 连接
  if (robotService)
  {
    robotService.reset();
  }

  is_connected = false;
  initialized_ = false;
  controllers_initialized_ = false;
  motion_profile_initialized_ = false;
  robot_program_running_ = false;

  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "硬件接口已成功停止");
  return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief ros2_control 的初始化函数
 * 
 * 在硬件接口创建时调用，用于验证硬件配置和初始化基本状态
 * 
 * @param info 包含硬件信息的结构体（从 ros2_control 配置文件中读取）
 * @return 如果初始化成功，则返回 CallbackReturn::SUCCESS；否则返回 CallbackReturn::ERROR
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_init(const hardware_interface::HardwareInfo& info)
{
  // 调用基类的 on_init 函数（必须调用，用于初始化基类状态）
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 保存硬件信息
  info_ = info;
  
  // 初始化状态标志
  initialized_ = false;
  controllers_initialized_ = false;
  position_controller_running_ = false;
  velocity_controller_running_ = false;
  robot_program_running_ = true;  // 假设机器人程序正在运行
  first_read_ = true;

  // 验证每个关节的命令和状态接口配置是否符合预期
  for (const auto& joint : info_.joints)
  {
    // 验证命令接口：每个关节必须有 2 个命令接口（position 和 velocity）
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                   "Joint '%s' has %zu command interfaces found. 2 expected (position and velocity).", 
                   joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证第一个命令接口必须是 position
    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                   "Joint '%s' has '%s' as first command interface. '%s' expected.", 
                   joint.name.c_str(),
                   joint.command_interfaces[0].name.c_str(), 
                   hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证状态接口：每个关节必须有 2 个状态接口（position 和 velocity）
    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                   "Joint '%s' has %zu state interfaces found. 2 expected (position and velocity).", 
                   joint.name.c_str(), joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证第一个状态接口必须是 position
    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                   "Joint '%s' has '%s' as first state interface. '%s' expected.", 
                   joint.name.c_str(),
                   joint.state_interfaces[0].name.c_str(), 
                   hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief ros2_control 生命周期：激活阶段
 * 
 * 连接机器人、读取初始位置、初始化命令值。
 * 
 * @param previous_state 先前的生命周期状态（未使用）
 * @return 激活成功返回 SUCCESS，失败返回 ERROR
 */
hardware_interface::CallbackReturn AuboHardwareInterface::on_activate(const rclcpp_lifecycle::State& previous_state)
{
  (void)previous_state;
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "激活硬件接口...");
  
  // 激活硬件，连接机器人
  if (!OnActive())
  {
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"), "硬件激活失败");
    return hardware_interface::CallbackReturn::ERROR;
  }
  
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  
  // 读取机器人实际关节位置
  readActualQ();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // 如果尚未初始化，则将当前关节位置设置为指令位置
  if (!initialized_)
  {
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_position_commands_[i] = actual_q_copy_[i];
      aubo_velocity_commands_[i] = 0.0;
    }
    initialized_ = true;
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "已初始化关节位置命令");
  }
  
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "硬件接口激活成功");
  return hardware_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 导出状态接口
 * 
 * 将硬件状态（关节位置和速度）注册到 ros2_control 框架
 * ros2_control 通过返回的指针直接访问这些数据，无需复制
 * 
 * @return 状态接口向量，包含所有关节的位置和速度状态
 */
std::vector<hardware_interface::StateInterface> AuboHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i)
  {
    // 导出位置状态接口：ros2_control 通过指针直接读取 actual_q_copy_[i]
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &actual_q_copy_[i]));
    // 导出速度状态接口：ros2_control 通过指针直接读取 joint_velocity_copy_[i]
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joint_velocity_copy_[i]));
  }

  return state_interfaces;
}

/**
 * @brief 导出命令接口
 * 
 * 将命令接口（关节位置和速度命令）注册到 ros2_control 框架
 * 控制器通过返回的指针直接写入命令值
 * 
 * @return 命令接口向量，包含所有关节的位置和速度命令
 */
std::vector<hardware_interface::CommandInterface> AuboHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i)
  {
    // 导出位置命令接口：控制器通过指针直接写入 aubo_position_commands_[i]
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &aubo_position_commands_[i]));
    // 导出速度命令接口：控制器通过指针直接写入 aubo_velocity_commands_[i]
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &aubo_velocity_commands_[i]));
  }

  return command_interfaces;
}

/**
 * @brief 从硬件读取状态数据
 * 
 * 此函数由 ros2_control 框架周期性调用（通常 1kHz）
 * 从机器人读取关节位置和速度，并更新到状态接口指向的内存
 * 
 * @param time 当前时间戳
 * @param period 控制周期
 * @return 成功返回 OK
 */
hardware_interface::return_type AuboHardwareInterface::read(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  (void)period;
  
  if (!is_connected || !robotService)
  {
    return hardware_interface::return_type::OK;
  }

  // 优先从回调函数获取实时路点数据（更高效，避免频繁查询）
  // 如果回调函数没有数据，则主动查询当前路点作为备用
  bool has_waypoint_data = false;
  {
    std::lock_guard<std::mutex> lock(waypoint_mutex_);
    // 检查是否有有效的路点数据（通过检查关节位置是否为零或接近零来判断）
    bool all_zero = true;
    for (size_t i = 0; i < 6; ++i)
    {
      if (std::abs(current_waypoint_.jointpos[i]) > 1e-6)
      {
        all_zero = false;
        break;
      }
    }
    
    // 如果有有效数据或不是首次读取，则使用回调函数的数据
    if (!all_zero || !first_read_)
    {
      has_waypoint_data = true;
      for (size_t i = 0; i < 6; ++i)
      {
        actual_q_[i] = current_waypoint_.jointpos[i];
        actual_q_copy_[i] = current_waypoint_.jointpos[i];  // 更新状态接口指向的内存
      }
    }
  }

  // 如果回调函数没有数据，主动查询当前路点（作为备用方法）
  if (!has_waypoint_data)
  {
    readActualQ();
  }

  // 计算关节速度（通过位置差分）
  if (first_read_)
  {
    // 首次读取：初始化速度为零，记录当前位置和时间
    previous_q_ = actual_q_copy_;
    previous_time_ = time;
    first_read_ = false;
    for (size_t i = 0; i < 6; ++i)
    {
      joint_velocity_[i] = 0.0;
      joint_velocity_copy_[i] = 0.0;  // 更新状态接口指向的内存
    }
  }
  else
  {
    // 非首次读取：通过位置差分计算速度
    double dt = (time - previous_time_).seconds();
    if (dt > 0.0 && dt < 1.0)  // 防止异常时间间隔（如系统时间跳变）
    {
      for (size_t i = 0; i < 6; ++i)
      {
        joint_velocity_[i] = (actual_q_copy_[i] - previous_q_[i]) / dt;
        // 限制速度范围，防止异常值（如位置跳变导致的异常速度）
        const double max_velocity = 10.0;  // rad/s
        if (std::abs(joint_velocity_[i]) > max_velocity)
        {
          joint_velocity_[i] = (joint_velocity_[i] > 0) ? max_velocity : -max_velocity;
        }
        joint_velocity_copy_[i] = joint_velocity_[i];  // 更新状态接口指向的内存
      }
    }
    previous_q_ = actual_q_copy_;
    previous_time_ = time;
  }

  // 如果尚未初始化，则将当前关节位置设置为指令位置（实现平滑启动）
  if (!initialized_)
  {
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_position_commands_[i] = actual_q_copy_[i];  // 命令位置 = 当前位置
      aubo_velocity_commands_[i] = 0.0;
      last_sent_joint_angles_[i] = actual_q_copy_[i];
    }
    initialized_ = true;
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "已初始化关节位置命令");
  }

  // 可选：定期更新诊断信息（每 100 次读取更新一次，约 0.1 秒）
  static int read_count = 0;
  if (++read_count >= 100)
  {
    read_count = 0;
    updateRobotDiagnosis();
  }

  return hardware_interface::return_type::OK;
}

/**
 * @brief 向硬件写入命令数据
 * 
 * 此函数由 ros2_control 框架周期性调用（通常 1kHz）
 * 从命令接口读取控制器写入的命令值，并发送到机器人
 * 
 * @param time 当前时间戳
 * @param period 控制周期
 * @return 成功返回 OK
 */
hardware_interface::return_type AuboHardwareInterface::write(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  (void)time;
  (void)period;
  
  if (!is_connected || !robotService || !initialized_)
  {
    return hardware_interface::return_type::OK;
  }

  // 检查机器人程序是否正在运行
  if (!robot_program_running_)
  {
    return hardware_interface::return_type::OK;
  }

  // 位置控制模式
  if (position_controller_running_)
  {
    // 检查位置命令是否发生变化（避免频繁发送相同命令，减少网络负载）
    bool position_changed = false;
    for (size_t i = 0; i < 6; ++i)
    {
      if (std::abs(aubo_position_commands_[i] - last_sent_joint_angles_[i]) > 0.001)  // 1mrad 阈值
      {
        position_changed = true;
        break;
      }
    }

    if (position_changed)
    {
      // 发送实时位置命令到机器人
      int result = Servoj(aubo_position_commands_);
      if (result == 0)
      {
        // 更新已发送的位置记录
        last_sent_joint_angles_ = aubo_position_commands_;
      }
      else
      {
        // 发送失败，记录警告但不返回错误（继续尝试下次发送）
        static auto clock = std::make_shared<rclcpp::Clock>();
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("AuboHardwareInterface"),
                             *clock, 1000,
                             "发送关节命令失败");
      }
    }
  }
  else if (velocity_controller_running_)
  {
    // 速度控制模式（暂未实现）
    // 注意：aubo SDK 可能不直接支持速度控制
    // 未来可以通过位置积分来实现速度控制（将速度命令积分得到位置命令）
    static auto clock = std::make_shared<rclcpp::Clock>();
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("AuboHardwareInterface"), 
                         *clock, 5000,
                         "速度控制模式暂未实现");
  }

  return hardware_interface::return_type::OK;
}

/**
 * @brief 从机器人主动查询当前关节位置
 * 
 * 作为回调函数的备用方法，当回调函数没有数据时使用
 * 通过 robotServiceGetCurrentWaypointInfo 主动查询当前路点信息
 */
void AuboHardwareInterface::readActualQ()
{
  if (!is_connected || !robotService)
  {
    return;
  }

  // 主动查询当前路点信息（作为回调函数的备用方法）
  aubo_robot_namespace::wayPoint_S current_waypoint;
  ret = robotService->robotServiceGetCurrentWaypointInfo(current_waypoint);
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    std::lock_guard<std::mutex> lock(waypoint_mutex_);
    current_waypoint_ = current_waypoint;
    for (size_t i = 0; i < 6; ++i)
    {
      actual_q_[i] = current_waypoint.jointpos[i];
      actual_q_copy_[i] = current_waypoint.jointpos[i];
    }
  }
}

/**
 * @brief 实时路点回调函数
 * 
 * 由 aubo SDK 在接收到实时路点数据时调用
 * 更新 current_waypoint_，供 read() 函数使用
 * 
 * @param wayPointPtr 指向路点数据的指针
 * @param arg 用户参数（未使用）
 */
void AuboHardwareInterface::RealTimeWaypointCallback(const aubo_robot_namespace::wayPoint_S *wayPointPtr, void *arg)
{
  (void)arg;
  if (wayPointPtr)
  {
    std::lock_guard<std::mutex> lock(waypoint_mutex_);
    current_waypoint_ = *wayPointPtr;
  }
}

/**
 * @brief 实时末端速度回调函数
 * 
 * 由 aubo SDK 在接收到实时末端速度数据时调用。
 * 目前暂未使用，保留用于未来扩展（如末端速度监控、安全限速等）。
 * 
 * @param speed 末端速度值（单位：m/s）
 * @param arg 用户参数（未使用）
 */
void AuboHardwareInterface::RealTimeEndSpeedCallback(double speed, void *arg)
{
  (void)arg;
  std::lock_guard<std::mutex> lock(speed_mutex_);
  current_speed_ = speed;
}

/**
 * @brief 实时关节状态回调函数
 * 
 * 由 aubo SDK 在接收到实时关节状态数据时调用。
 * 更新关节状态信息（电流、速度、电压、温度、错误码等）。
 * 
 * @param jointStatusPtr 指向关节状态数组的指针
 * @param size 关节数量（通常为 6）
 * @param arg 用户参数（未使用）
 */
void AuboHardwareInterface::RealTimeJointStatusCallback(const aubo_robot_namespace::JointStatus *jointStatusPtr, int size, void *arg)
{
  (void)arg;
  if (jointStatusPtr && size > 0)
  {
    std::lock_guard<std::mutex> lock(joint_status_mutex_);
    int copy_size = (size < 6) ? size : 6;  // 确保不超过数组大小
    for (int i = 0; i < copy_size; ++i)
    {
      current_joint_status_[i] = jointStatusPtr[i];
    }
  }
}

/**
 * @brief 机器人事件信息回调函数
 * 
 * 由 aubo SDK 在接收到机器人事件信息时调用。
 * 更新事件信息（事件类型、代码、内容等）。
 * 
 * @param eventInfoPtr 指向事件信息的指针
 * @param arg 用户参数（未使用）
 */
void AuboHardwareInterface::RealTimeEventInfoCallback(const aubo_robot_namespace::RobotEventInfo *eventInfoPtr, void *arg)
{
  (void)arg;
  if (eventInfoPtr)
  {
    std::lock_guard<std::mutex> lock(event_info_mutex_);
    current_event_info_ = *eventInfoPtr;
    
    // 可选：记录重要事件到日志
    if (eventInfoPtr->eventType != 0 || eventInfoPtr->eventCode != 0)
    {
      RCLCPP_WARN(rclcpp::get_logger("AuboHardwareInterface"), 
                  "机器人事件: 类型=%d, 代码=%d, 内容=%s", 
                  eventInfoPtr->eventType, 
                  eventInfoPtr->eventCode, 
                  eventInfoPtr->eventContent.c_str());
    }
  }
}

/**
 * @brief 初始化运动属性
 * 
 * 设置关节运动的最大加速度和最大速度
 * 这些参数影响实时控制的响应速度
 * 在 OnActive() 中调用，确保在发送命令前已初始化
 */
void AuboHardwareInterface::initMotionProfile()
{
  if (!is_connected || !robotService)
  {
    RCLCPP_WARN(rclcpp::get_logger("AuboHardwareInterface"), "机器人未连接，无法初始化运动属性");
    return;
  }

  if (motion_profile_initialized_)
  {
    return;
  }

  // 初始化全局运动属性
  robotService->robotServiceInitGlobalMoveProfile();

  // 设置关节运动最大加速度（rad/s²）
  // 默认值：30 deg/s² ≈ 0.524 rad/s²
  // 为了实时控制，使用较大的加速度值以提高响应速度
  // 注意：可根据实际需求调整此值，但需考虑机器人硬件限制
  aubo_robot_namespace::JointVelcAccParam jointMaxAcc;
  const double default_max_acc = 30.0 * M_PI / 180.0;  // 30 deg/s² 转换为 rad/s²
  for (int i = 0; i < 6; ++i)
  {
    jointMaxAcc.jointPara[i] = default_max_acc;
  }
  ret = robotService->robotServiceSetGlobalMoveJointMaxAcc(jointMaxAcc);
  if (ret != aubo_robot_namespace::InterfaceCallSuccCode)
  {
    RCLCPP_WARN(rclcpp::get_logger("AuboHardwareInterface"), "设置关节最大加速度失败，错误码: %d", ret);
  }
  else
  {
    RCLCPP_DEBUG(rclcpp::get_logger("AuboHardwareInterface"), "已设置关节最大加速度: %.3f rad/s² (%.1f deg/s²)", 
                 default_max_acc, default_max_acc * 180.0 / M_PI);
  }

  // 设置关节运动最大速度（rad/s）
  // 默认值：30 deg/s ≈ 0.524 rad/s
  // 为了实时控制，使用较大的速度值以提高响应速度
  // 注意：可根据实际需求调整此值，但需考虑机器人硬件限制
  aubo_robot_namespace::JointVelcAccParam jointMaxVelc;
  const double default_max_velc = 30.0 * M_PI / 180.0;  // 30 deg/s 转换为 rad/s
  for (int i = 0; i < 6; ++i)
  {
    jointMaxVelc.jointPara[i] = default_max_velc;
  }
  ret = robotService->robotServiceSetGlobalMoveJointMaxVelc(jointMaxVelc);
  if (ret != aubo_robot_namespace::InterfaceCallSuccCode)
  {
    RCLCPP_WARN(rclcpp::get_logger("AuboHardwareInterface"), "设置关节最大速度失败，错误码: %d", ret);
  }
  else
  {
    RCLCPP_DEBUG(rclcpp::get_logger("AuboHardwareInterface"), "已设置关节最大速度: %.3f rad/s (%.1f deg/s)", 
                 default_max_velc, default_max_velc * 180.0 / M_PI);
  }

  motion_profile_initialized_ = true;
  RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "运动属性初始化完成");
}

/**
 * @brief 发送伺服关节命令到机器人
 * 
 * 使用 robotServiceJointMove 接口发送实时位置命令
 * 第二个参数设为 false，表示不等待运动完成，适合实时控制循环
 * 
 * @param joint_position_command 目标关节位置（弧度），6个关节的角度值
 * @return 成功返回 0，失败返回 -1
 */
int AuboHardwareInterface::Servoj(const std::array<double, 6> joint_position_command)
{
  if (!is_connected || !robotService)
  {
    return -1;
  }

  // 确保运动属性已初始化（如果未初始化则初始化）
  if (!motion_profile_initialized_)
  {
    initMotionProfile();
  }

  // 将位置命令转换为数组格式（aubo SDK 需要的格式）
  double joint_angles[6];
  for (size_t i = 0; i < 6; ++i)
  {
    joint_angles[i] = joint_position_command[i];
  }

  // 发送关节位置命令
  // 第二个参数 false 表示不等待运动完成，适合实时控制循环（非阻塞模式）
  // 如果设为 true，则会阻塞直到运动完成，不适合高频实时控制
  ret = robotService->robotServiceJointMove(joint_angles, false);
  
  if (ret != aubo_robot_namespace::InterfaceCallSuccCode)
  {
    static auto clock = std::make_shared<rclcpp::Clock>();
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("AuboHardwareInterface"),
                         *clock, 1000,
                         "发送关节命令失败，错误码: %d", ret);
    return -1;
  }

  return 0;
}

/**
 * @brief 准备控制器模式切换（验证阶段）
 * 
 * 在控制器启动/停止前调用，用于验证模式切换的合法性
 * 解析要启动/停止的接口，检查模式兼容性
 * 
 * @param start_interfaces 要启动的接口列表（如 "joint1/position"）
 * @param stop_interfaces 要停止的接口列表
 * @return 验证通过返回 OK，否则返回 ERROR
 */
hardware_interface::return_type AuboHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces)
{
  hardware_interface::return_type ret_val = hardware_interface::return_type::OK;

  // 初始化模式列表（每个关节一个列表）
  start_modes_ = std::vector<std::vector<std::string>>(info_.joints.size());
  stop_modes_ = std::vector<std::vector<uint32_t>>(info_.joints.size());
  std::vector<std::vector<std::string>> control_modes(info_.joints.size());

  // 评估当前运行的控制器状态（用于后续验证）
  for (auto i = 0u; i < info_.joints.size(); i++)
  {
    if (position_controller_running_)
    {
      control_modes[i] = { hardware_interface::HW_IF_POSITION };
    }
    if (velocity_controller_running_)
    {
      control_modes[i] = { hardware_interface::HW_IF_VELOCITY };
    }
  }

  // 解析要启动的接口（格式：joint_name/interface_type，如 "joint1/position"）
  for (const auto& key : start_interfaces)
  {
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      if (key == info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION)
      {
        start_modes_[i].push_back(hardware_interface::HW_IF_POSITION);
      }
      else if (key == info_.joints[i].name + "/" + hardware_interface::HW_IF_VELOCITY)
      {
        start_modes_[i].push_back(hardware_interface::HW_IF_VELOCITY);
      }
    }
  }

  // 解析要停止的接口（格式：joint_name/interface_type）
  for (const auto& key : stop_interfaces)
  {
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      if (key == info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION)
      {
        stop_modes_[i].push_back(0);  // 0 表示停止位置控制
        // 从当前控制模式列表中移除位置控制
        control_modes[i].erase(
            std::remove_if(control_modes[i].begin(), control_modes[i].end(),
                          [](const std::string& entry) { return entry == hardware_interface::HW_IF_POSITION; }),
            control_modes[i].end());
      }
      else if (key == info_.joints[i].name + "/" + hardware_interface::HW_IF_VELOCITY)
      {
        stop_modes_[i].push_back(1);  // 1 表示停止速度控制
        // 从当前控制模式列表中移除速度控制
        control_modes[i].erase(
            std::remove_if(control_modes[i].begin(), control_modes[i].end(),
                          [](const std::string& entry) { return entry == hardware_interface::HW_IF_VELOCITY; }),
            control_modes[i].end());
      }
    }
  }

  // 验证：所有关节的启动模式必须相同（ros2_control 框架要求）
  // 这是为了确保所有关节使用相同的控制模式，避免混合控制导致的不一致
  if (!std::all_of(start_modes_.begin() + 1, start_modes_.end(),
                   [&](const std::vector<std::string>& other) { return other == start_modes_[0]; }))
  {
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"), "所有关节的启动模式必须相同");
    return hardware_interface::return_type::ERROR;
  }

  controllers_initialized_ = true;
  return ret_val;
}

/**
 * @brief 执行控制器模式切换（实际切换阶段）
 * 
 * 在 prepare_command_mode_switch 验证通过后调用
 * 实际更新控制器运行状态标志，初始化命令值以实现平滑过渡
 * 
 * @param start_interfaces 要启动的接口列表（未使用，信息已在 prepare 阶段保存）
 * @param stop_interfaces 要停止的接口列表（未使用，信息已在 prepare 阶段保存）
 * @return 成功返回 OK
 */
hardware_interface::return_type AuboHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces)
{
  (void)start_interfaces;
  (void)stop_interfaces;

  hardware_interface::return_type ret_val = hardware_interface::return_type::OK;

  // 停止位置控制器（stop_modes_[0][0] == 0 表示停止位置控制）
  if (stop_modes_.size() > 0 && stop_modes_[0].size() > 0 && stop_modes_[0][0] == 0)
  {
    position_controller_running_ = false;
    // 将当前关节位置设置为命令位置（保持当前位置，避免位置突变）
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_position_commands_[i] = actual_q_copy_[i];
    }
  }

  // 停止速度控制器（stop_modes_[0][0] == 1 表示停止速度控制）
  if (stop_modes_.size() > 0 && stop_modes_[0].size() > 0 && stop_modes_[0][0] == 1)
  {
    velocity_controller_running_ = false;
    // 将速度命令置零（安全停止，避免继续运动）
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_velocity_commands_[i] = 0.0;
    }
  }

  // 启动位置控制器
  // 检查 start_modes_[0] 中是否包含位置控制模式
  if (start_modes_.size() > 0 && start_modes_[0].size() > 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), hardware_interface::HW_IF_POSITION) != start_modes_[0].end())
  {
    // 先停止速度控制器（确保同一时间只有一个控制器运行）
    velocity_controller_running_ = false;
    position_controller_running_ = true;
    // 将当前关节位置设置为命令位置（平滑启动，避免位置跳变）
    // 这样控制器启动时不会立即产生大的位置误差
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_position_commands_[i] = actual_q_copy_[i];
    }
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "位置控制器已启动");
  }
  // 启动速度控制器
  // 检查 start_modes_[0] 中是否包含速度控制模式
  else if (start_modes_.size() > 0 && start_modes_[0].size() > 0 &&
           std::find(start_modes_[0].begin(), start_modes_[0].end(), hardware_interface::HW_IF_VELOCITY) != start_modes_[0].end())
  {
    // 先停止位置控制器（确保同一时间只有一个控制器运行）
    position_controller_running_ = false;
    velocity_controller_running_ = true;
    // 将速度命令初始化为零（安全启动，避免突然运动）
    for (size_t i = 0; i < 6; ++i)
    {
      aubo_velocity_commands_[i] = 0.0;
    }
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"), "速度控制器已启动");
  }

  // 清理临时数据（模式切换完成，不再需要这些数据）
  start_modes_.clear();
  stop_modes_.clear();

  return ret_val;
}

// ========== 数据访问接口实现（供 moveit2 和 ros2 使用） ==========

/**
 * @brief 获取当前路点信息（包含位置、姿态、关节信息）
 * 
 * @return 当前路点信息的常量引用
 */
const aubo_robot_namespace::wayPoint_S& AuboHardwareInterface::getCurrentWaypoint() const
{
  std::lock_guard<std::mutex> lock(waypoint_mutex_);
  return current_waypoint_;
}

/**
 * @brief 获取关节状态信息（电流、速度、电压、温度等）
 * 
 * @return 关节状态数组的常量引用
 */
const std::array<aubo_robot_namespace::JointStatus, 6>& AuboHardwareInterface::getJointStatus() const
{
  std::lock_guard<std::mutex> lock(joint_status_mutex_);
  return current_joint_status_;
}

/**
 * @brief 获取最新的事件信息
 * 
 * @return 事件信息的常量引用
 */
const aubo_robot_namespace::RobotEventInfo& AuboHardwareInterface::getEventInfo() const
{
  std::lock_guard<std::mutex> lock(event_info_mutex_);
  return current_event_info_;
}

/**
 * @brief 获取机器人诊断信息
 * 
 * @return 诊断信息的常量引用
 */
const aubo_robot_namespace::RobotDiagnosis& AuboHardwareInterface::getRobotDiagnosis() const
{
  std::lock_guard<std::mutex> lock(diagnosis_mutex_);
  return robot_diagnosis_;
}

/**
 * @brief 更新机器人诊断信息（主动查询）
 * 
 * 从机器人主动查询最新的诊断信息并更新内部存储。
 * 诊断信息包括：CAN通信状态、电源状态、温度、湿度、急停状态、碰撞检测等。
 * 
 * @return 成功返回 true，失败返回 false
 */
bool AuboHardwareInterface::updateRobotDiagnosis()
{
  if (!is_connected || !robotService)
  {
    return false;
  }
  
  aubo_robot_namespace::RobotDiagnosis diagnosis;
  ret = robotService->robotServiceGetRobotDiagnosisInfo(diagnosis);
  
  if (ret == aubo_robot_namespace::InterfaceCallSuccCode)
  {
    std::lock_guard<std::mutex> lock(diagnosis_mutex_);
    robot_diagnosis_ = diagnosis;
    return true;
  }
  else
  {
    static auto clock = std::make_shared<rclcpp::Clock>();
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("AuboHardwareInterface"),
                         *clock, 5000,
                         "获取机器人诊断信息失败，错误码: %d", ret);
    return false;
  }
}

}  // namespace aubo_driver

// 将 AuboHardwareInterface 类导出为 ros2_control 的 SystemInterface 插件
PLUGINLIB_EXPORT_CLASS(aubo_driver::AuboHardwareInterface, hardware_interface::SystemInterface)