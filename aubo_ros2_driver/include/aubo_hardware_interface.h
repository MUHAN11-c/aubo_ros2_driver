/**
 * @file aubo_hardware_interface.h
 * @brief Aubo 机器人硬件接口头文件
 * 
 * 定义 AuboHardwareInterface 类，实现 ros2_control 框架的 SystemInterface。
 * 提供与 Aubo 机器人的连接、状态读取和命令发送功能。
 */

#ifndef AUBO_HARDWARE_INTERFACE_H
#define AUBO_HARDWARE_INTERFACE_H

// System
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <atomic>
#include <mutex>

// ros2_control hardware_interface
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/visibility_control.h"

// ROS
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/time.hpp"

// Aubo SDK
#include "serviceinterface.h"

namespace aubo_driver
{
/**
 * @class AuboHardwareInterface
 * @brief Aubo 机器人硬件接口类，实现 ros2_control 的 SystemInterface
 * 
 * 该类负责：
 * - 管理与 Aubo 机器人的连接和通信
 * - 实现 ros2_control 框架的硬件接口，支持位置和速度控制模式
 * - 通过回调函数高效获取机器人实时状态（关节位置、速度等）
 * - 将控制器命令发送到机器人执行
 * - 收集和存储机器人状态数据（路点、关节状态、事件、诊断信息），供 moveit2 和 ros2 使用
 * 
 * 主要功能：
 * - 生命周期管理：初始化、配置、激活、清理、关闭
 * - 状态读取：从机器人读取关节位置和速度，供控制器使用
 * - 命令发送：将控制器计算的位置/速度命令发送到机器人
 * - 模式切换：支持位置控制和速度控制模式的动态切换
 * - 数据收集：通过回调函数收集路点、关节状态、事件和诊断信息
 * - 数据访问：提供公共接口供 moveit2 和 ros2 应用访问机器人状态数据
 */
class AuboHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(AuboHardwareInterface);
  virtual ~AuboHardwareInterface();

  /**
   * @brief 激活硬件接口，连接并初始化机器人
   * 
   * 执行机器人登录、初始化机械臂、注册回调函数等操作。
   * 在 on_activate() 中调用。
   * 
   * @return 成功返回 true，失败返回 false
   */
  bool OnActive();
  
  /**
   * @brief ros2_control 生命周期：配置阶段
   * 
   * 初始化状态标志和变量，为后续激活做准备。
   * 
   * @param previous_state 先前的生命周期状态
   * @return 配置成功返回 SUCCESS
   */
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state);
  
  /**
   * @brief ros2_control 生命周期：激活阶段
   * 
   * 连接机器人、读取初始位置、初始化命令值。
   * 
   * @param previous_state 先前的生命周期状态
   * @return 激活成功返回 SUCCESS，失败返回 ERROR
   */
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state);
  
  /**
   * @brief ros2_control 生命周期：清理阶段
   * 
   * 断开机器人连接，清理资源。
   * 
   * @param previous_state 先前的生命周期状态
   * @return 清理成功返回 SUCCESS
   */
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state);
  
  /**
   * @brief ros2_control 生命周期：关闭阶段
   * 
   * 断开机器人连接，清理资源。
   * 
   * @param previous_state 先前的生命周期状态
   * @return 关闭成功返回 SUCCESS
   */
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state);
  
  /**
   * @brief ros2_control 生命周期：初始化阶段
   * 
   * 验证硬件配置，初始化基本状态。
   * 
   * @param system_info 硬件配置信息
   * @return 初始化成功返回 SUCCESS，失败返回 ERROR
   */
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& system_info) final;
  
  /**
   * @brief 导出状态接口
   * 
   * 将硬件状态（关节位置和速度）注册到 ros2_control 框架。
   * 
   * @return 状态接口向量
   */
  std::vector<hardware_interface::StateInterface> export_state_interfaces() final;

  /**
   * @brief 导出命令接口
   * 
   * 将命令接口（关节位置和速度命令）注册到 ros2_control 框架。
   * 
   * @return 命令接口向量
   */
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() final;

  /**
   * @brief 从硬件读取状态数据
   * 
   * 周期性读取关节位置和速度，更新状态接口。
   * 
   * @param time 当前时间戳
   * @param period 控制周期
   * @return 成功返回 OK
   */
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) final;
  
  /**
   * @brief 向硬件写入命令数据
   * 
   * 周期性发送控制器命令到机器人。
   * 
   * @param time 当前时间戳
   * @param period 控制周期
   * @return 成功返回 OK
   */
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) final;

  /**
   * @brief 准备控制器模式切换（验证阶段）
   * 
   * 验证模式切换的合法性，解析要启动/停止的接口。
   * 
   * @param start_interfaces 要启动的接口列表
   * @param stop_interfaces 要停止的接口列表
   * @return 验证通过返回 OK，否则返回 ERROR
   */
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces) override;
  
  /**
   * @brief 执行控制器模式切换（实际切换阶段）
   * 
   * 更新控制器运行状态，初始化命令值以实现平滑过渡。
   * 
   * @param start_interfaces 要启动的接口列表
   * @param stop_interfaces 要停止的接口列表
   * @return 成功返回 OK
   */
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces) override;

  /**
   * @brief 从机器人主动查询当前关节位置
   * 
   * 作为回调函数的备用方法，当回调函数没有数据时使用。
   */
  void readActualQ();
  
  /**
   * @brief 发送伺服关节命令到机器人
   * 
   * 使用 robotServiceJointMove 接口发送实时位置命令。
   * 
   * @param joint_position_command 目标关节位置（弧度），6个关节的角度值
   * @return 成功返回 0，失败返回 -1
   */
  int Servoj(const std::array<double, 6> joint_position_command);
  
  /**
   * @brief 实时路点回调函数
   * 
   * 由 aubo SDK 在接收到实时路点数据时调用，更新 current_waypoint_。
   * 
   * @param wayPointPtr 指向路点数据的指针
   * @param arg 用户参数（未使用）
   */
  static void RealTimeWaypointCallback(const aubo_robot_namespace::wayPoint_S *wayPointPtr, void *arg);
  
  /**
   * @brief 实时末端速度回调函数
   * 
   * 由 aubo SDK 在接收到实时末端速度数据时调用。
   * 目前暂未使用，保留用于未来扩展。
   * 
   * @param speed 末端速度值
   * @param arg 用户参数（未使用）
   */
  static void RealTimeEndSpeedCallback(double speed, void *arg);
  
  /**
   * @brief 实时关节状态回调函数
   * 
   * 由 aubo SDK 在接收到实时关节状态数据时调用。
   * 更新关节状态信息（电流、速度、电压、温度等）。
   * 
   * @param jointStatusPtr 指向关节状态数组的指针
   * @param size 关节数量
   * @param arg 用户参数（未使用）
   */
  static void RealTimeJointStatusCallback(const aubo_robot_namespace::JointStatus *jointStatusPtr, int size, void *arg);
  
  /**
   * @brief 机器人事件信息回调函数
   * 
   * 由 aubo SDK 在接收到机器人事件信息时调用。
   * 更新事件信息（事件类型、代码、内容等）。
   * 
   * @param eventInfoPtr 指向事件信息的指针
   * @param arg 用户参数（未使用）
   */
  static void RealTimeEventInfoCallback(const aubo_robot_namespace::RobotEventInfo *eventInfoPtr, void *arg);

  // ========== 数据访问接口（供 moveit2 和 ros2 使用） ==========
  /**
   * @brief 获取当前路点信息（包含位置、姿态、关节信息）
   * 
   * @return 当前路点信息的常量引用
   */
  const aubo_robot_namespace::wayPoint_S& getCurrentWaypoint() const;
  
  /**
   * @brief 获取关节状态信息（电流、速度、电压、温度等）
   * 
   * @return 关节状态数组的常量引用
   */
  const std::array<aubo_robot_namespace::JointStatus, 6>& getJointStatus() const;
  
  /**
   * @brief 获取最新的事件信息
   * 
   * @return 事件信息的常量引用
   */
  const aubo_robot_namespace::RobotEventInfo& getEventInfo() const;
  
  /**
   * @brief 获取机器人诊断信息
   * 
   * @return 诊断信息的常量引用
   */
  const aubo_robot_namespace::RobotDiagnosis& getRobotDiagnosis() const;
  
  /**
   * @brief 更新机器人诊断信息（主动查询）
   * 
   * 从机器人主动查询最新的诊断信息并更新内部存储。
   * 
   * @return 成功返回 true，失败返回 false
   */
  bool updateRobotDiagnosis();

private:
  /**
   * @brief 停止硬件接口并清理资源
   */
  hardware_interface::CallbackReturn stop();
  
  // ========== 控制器模式切换相关 ==========
  /// 要启动的控制器模式列表（在 prepare_command_mode_switch 中填充）
  std::vector<std::vector<std::string>> start_modes_;
  /// 要停止的控制器模式列表（在 prepare_command_mode_switch 中填充）
  std::vector<std::vector<uint32_t>> stop_modes_;
  
  // ========== 机器人连接相关 ==========
  /// 机器人服务接口实例
  std::shared_ptr<ServiceInterface> robotService{ nullptr };
  /// 接口调用返回值
  int ret = aubo_robot_namespace::InterfaceCallSuccCode;
  /// 连接状态标志
  bool is_connected = false;
  /// 机器人的IP地址（从硬件参数中读取）
  std::string robot_ip_;

  // ========== 命令接口数据（由控制器写入） ==========
  /// 关节位置命令数组（6个关节，单位：弧度）
  /// 控制器通过 export_command_interfaces() 返回的指针直接写入
  std::array<double, 6> aubo_position_commands_;
  /// 关节速度命令数组（6个关节，单位：弧度/秒）
  /// 控制器通过 export_command_interfaces() 返回的指针直接写入
  std::array<double, 6> aubo_velocity_commands_;

  // ========== 状态标志 ==========
  /// 控制器是否已初始化（在 prepare_command_mode_switch 中设置）
  bool controllers_initialized_;
  /// 硬件接口是否已初始化（在 read() 首次成功读取后设置）
  bool initialized_;
  /// 机器人程序是否正在运行（用于判断是否可以发送命令）
  std::atomic<bool> robot_program_running_;
  /// 位置控制器是否正在运行（由 perform_command_mode_switch 更新）
  std::atomic<bool> position_controller_running_;
  /// 速度控制器是否正在运行（由 perform_command_mode_switch 更新）
  std::atomic<bool> velocity_controller_running_;

  // ========== 状态接口数据（从硬件读取，供 ros2_control 读取） ==========
  /// 实际关节位置（中间变量，用于计算）
  std::vector<double> actual_q_{ std::vector<double>(6, 0) };
  /// 实际关节位置副本（状态接口指针指向此数组）
  /// ros2_control 通过 export_state_interfaces() 返回的指针直接读取
  std::array<double, 6> actual_q_copy_;
  /// 关节速度（中间变量，用于计算）
  std::vector<double> joint_velocity_{ std::vector<double>(6, 0) };
  /// 关节速度副本（状态接口指针指向此数组）
  /// ros2_control 通过 export_state_interfaces() 返回的指针直接读取
  std::array<double, 6> joint_velocity_copy_;

  // ========== 实时数据回调相关（静态成员，由 SDK 回调函数更新） ==========
  /// 实时路点数据（通过 RealTimeWaypointCallback 更新）
  static aubo_robot_namespace::wayPoint_S current_waypoint_;
  /// 实时末端速度（通过 RealTimeEndSpeedCallback 更新，目前未使用，保留用于未来扩展）
  static double current_speed_;
  /// 实时关节状态数据（通过 RealTimeJointStatusCallback 更新）
  static std::array<aubo_robot_namespace::JointStatus, 6> current_joint_status_;
  /// 实时事件信息（通过 RealTimeEventInfoCallback 更新）
  static aubo_robot_namespace::RobotEventInfo current_event_info_;
  /// 保护 current_waypoint_ 的互斥锁
  static std::mutex waypoint_mutex_;
  /// 保护 current_speed_ 的互斥锁（目前未使用，保留用于未来扩展）
  static std::mutex speed_mutex_;
  /// 保护 current_joint_status_ 的互斥锁
  static std::mutex joint_status_mutex_;
  /// 保护 current_event_info_ 的互斥锁
  static std::mutex event_info_mutex_;
  
  // ========== 机器人诊断信息（通过主动查询获取） ==========
  /// 机器人诊断信息（通过 updateRobotDiagnosis() 主动查询）
  aubo_robot_namespace::RobotDiagnosis robot_diagnosis_;
  /// 保护 robot_diagnosis_ 的互斥锁
  mutable std::mutex diagnosis_mutex_;
  
  // ========== 速度计算相关 ==========
  /// 上一次读取的关节位置（用于计算速度）
  std::array<double, 6> previous_q_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  /// 上一次读取的时间戳（用于计算速度）
  rclcpp::Time previous_time_;
  /// 是否为首次读取（用于初始化速度计算）
  bool first_read_{true};
  
  // ========== 命令发送相关 ==========
  /// 上一次发送的关节角度（用于避免频繁发送相同命令）
  std::array<double, 6> last_sent_joint_angles_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  
  // ========== 运动参数相关 ==========
  /// 运动参数是否已初始化（在 initMotionProfile 中设置）
  bool motion_profile_initialized_{false};
  
  /**
   * @brief 初始化运动属性（最大加速度和最大速度）
   * 
   * 设置关节运动的最大加速度和最大速度，这些参数影响实时控制的响应速度。
   * 在 OnActive() 中调用，确保在发送命令前已初始化运动参数。
   */
  void initMotionProfile();
};

}  // namespace aubo_driver

#endif