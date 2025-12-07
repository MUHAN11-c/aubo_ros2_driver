cmake_minimum_required(VERSION 3.22.1)
set(CMAKE_CXX_STANDARD 17)
cmake_policy(SET CMP0097 NEW)
project(aubo_ros2_driver)

add_definitions( -DROS_BUILD )

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  message("${PROJECT_NAME}: You did not request a specific build type: selecting 'RelWithDebInfo'.")
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

set(ENV{CPM_SOURCE_CACHE} $ENV{HOME}/.cache/CPM)

# 使用本地 aubo_sdk 发布包(二进制方式引入)
set(AUBO_SDK_LOCAL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/aubo_sdk)
set(aubo_sdk_SOURCE_DIR ${AUBO_SDK_LOCAL_DIR})
message("${PROJECT_NAME}: 使用本地 aubo_sdk 目录: ${AUBO_SDK_LOCAL_DIR}")

# 检查本地 SDK 目录是否存在
if(NOT EXISTS ${AUBO_SDK_LOCAL_DIR})
    message(FATAL_ERROR "本地 aubo_sdk 目录不存在: ${AUBO_SDK_LOCAL_DIR}")
endif()

# 创建 aubo_sdk 导入目标
add_library(aubo_sdk SHARED IMPORTED)
set_target_properties(aubo_sdk PROPERTIES
    IMPORTED_LOCATION ${AUBO_SDK_LOCAL_DIR}/lib/libaubo_sdk.so
    INTERFACE_INCLUDE_DIRECTORIES ${AUBO_SDK_LOCAL_DIR}/inc
)

# 创建 aubo_sdk::aubo_sdk 别名（用于兼容 find_package 的命名）
add_library(aubo_sdk::aubo_sdk ALIAS aubo_sdk)
find_package(ament_cmake REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(aubo_dashboard_msgs REQUIRED)
find_package(aubo_msgs REQUIRED)

find_package(Boost REQUIRED)
find_package(Threads REQUIRED)
set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_manager
  controller_manager_msgs
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  std_srvs
  tf2_geometry_msgs
  aubo_msgs
  aubo_dashboard_msgs
)

add_compile_options(-Wall)
add_compile_options(-Wextra)
add_compile_options(-Wno-unused-parameter)


include_directories(
  include
  
  ${Boost_INCLUDE_DIRS}
  ${AUBO_SDK_LOCAL_DIR}/inc
  
)

install(PROGRAMS
  scripts/aubo_client_node.py
  scripts/test_aubo_jsonrpc.py
  DESTINATION lib/${PROJECT_NAME}
)

add_library(aubo_robot_driver_plugin 
  SHARED
  src/aubo_hardware_interface.cpp
)
target_link_libraries(aubo_robot_driver_plugin  aubo_sdk::aubo_sdk)
# 设置 rpath，确保运行时能找到 aubo_sdk 库
set_target_properties(aubo_robot_driver_plugin PROPERTIES
  INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
  BUILD_WITH_INSTALL_RPATH TRUE
)
ament_target_dependencies(aubo_robot_driver_plugin ${${PROJECT_NAME}_EXPORTED_TARGETS} pluginlib ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_include_directories(
  aubo_robot_driver_plugin
  PRIVATE
  include
)
add_executable(aubo_ros2_control_node
  src/aubo_ros2_control_node.cpp
)

ament_target_dependencies(aubo_ros2_control_node 
    controller_manager 
    rclcpp)

pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)
install(
  TARGETS aubo_ros2_control_node 
  DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS aubo_robot_driver_plugin
  DESTINATION lib
)
ament_export_include_directories(
  include
)
ament_export_libraries(
  aubo_robot_driver_plugin
)
install(DIRECTORY include/
  DESTINATION include
)
# 安装 aubo_sdk 库文件及其所有符号链接
install(PROGRAMS 
  ${AUBO_SDK_LOCAL_DIR}/lib/libaubo_sdk.so.2.5.3
  ${AUBO_SDK_LOCAL_DIR}/lib/libaubo_sdk.so.2.5
  ${AUBO_SDK_LOCAL_DIR}/lib/libaubo_sdk.so.2
  ${AUBO_SDK_LOCAL_DIR}/lib/libaubo_sdk.so
  DESTINATION lib
)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
ament_python_install_package(${PROJECT_NAME})

#install(DIRECTORY config launch
#  DESTINATION share/${PROJECT_NAME}
#)

ament_package()

