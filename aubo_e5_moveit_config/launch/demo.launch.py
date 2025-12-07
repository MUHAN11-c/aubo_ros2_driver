"""
AUBO E5 MoveIt Demo 启动文件（详细配置版本）

该文件用于启动AUBO E5机器人的MoveIt演示环境，包括：
- 机器人描述（URDF）和语义描述（SRDF）的加载
- MoveIt规划组配置
- 运动学求解器配置（KDL）
- 轨迹执行控制器配置
- Robot State Publisher（机器人状态发布节点）
- Controller Manager（ROS2控制器管理器）
- Joint State Broadcaster（关节状态广播器）
- AUBO E5 Controller（关节轨迹控制器，用于执行MoveIt规划的轨迹）
- Move Group（MoveIt规划节点）
- RViz可视化工具

使用示例：
--------
ros2 launch aubo_e5_moveit_config demo.launch.py

注意：
- 此配置使用fake硬件（mock_components/GenericSystem），适用于仿真和测试
- 控制器会自动启动，MoveIt可以执行规划的轨迹

作者: AUBO ROS2驱动开发团队
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
import os
import yaml


def load_yaml(package_name, file_path):
    """
    从ROS2包中加载YAML配置文件
    
    参数:
        package_name (str): ROS2包的名称
        file_path (str): 相对于包share目录的文件路径
    
    返回:
        dict: 解析后的YAML内容，如果加载失败则返回None
    """
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    
    try:
        with open(absolute_file_path, "r") as file:
            result = yaml.safe_load(file)
            return result
    except EnvironmentError as e:
        print(f"[load_yaml] 错误: 无法加载YAML文件 {absolute_file_path} - {e}")
        return None


def generate_launch_description():
    """
    生成Launch描述
    
    这是ROS2 Launch系统的入口函数，负责创建所有需要启动的节点和配置。
    
    返回:
        LaunchDescription: 包含所有Launch配置的对象
    """
    
    # ========== 构建MoveIt配置 ==========
    # 使用MoveItConfigsBuilder构建配置对象
    moveit_config = (
        MoveItConfigsBuilder("aubo_e5_10", package_name="aubo_e5_moveit_config")
        .robot_description_kinematics("config/kinematics.yaml")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(
           pipelines=["ompl"] 
        )
        .to_moveit_configs()
    )
    
    # ========== 加载配置文件 ==========
    # 加载运动学配置
    kinematics_yaml = load_yaml(
        "aubo_e5_moveit_config", "config/kinematics.yaml"
    )
    
    # 加载关节限制配置
    joint_limits_yaml = load_yaml(
        "aubo_e5_moveit_config", "config/joint_limits.yaml"
    )
    
    # 加载MoveIt控制器配置
    moveit_controllers_yaml = load_yaml(
        "aubo_e5_moveit_config", "config/moveit_controllers.yaml"
    )
    
    # 加载OMPL规划配置
    ompl_planning_yaml = load_yaml(
        "aubo_e5_moveit_config", "config/ompl_planning.yaml"
    )
    
    # ========== 配置OMPL规划管道 ==========
    # 配置OMPL规划器的基本参数和请求适配器
    # AddTimeOptimalParameterization 适配器是必需的，用于将路径转换为带时间戳的轨迹
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": """default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints""",
            "start_state_max_bounds_error": 0.1,
            "sample_duration": 0.005,
        }
    }
    # 将YAML配置合并到基础配置中
    if ompl_planning_yaml:
        ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)
    
    # ========== 配置轨迹执行参数 ==========
    # 这些参数控制MoveIt如何执行规划的轨迹
    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }
    
    # ========== 配置规划场景监控参数 ==========
    # 这些参数控制MoveIt如何监控和发布规划场景
    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    
    # ========== 加载ROS2控制器配置 ==========
    # 使用ParameterFile传递YAML文件路径给controller_manager
    # 这样controller_manager可以正确解析控制器配置
    ros2_controllers_file = PathJoinSubstitution(
        [FindPackageShare("aubo_e5_moveit_config"), "config", "ros2_controllers.yaml"]
    )
        # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("ros2_control_demo_example_7"),
                    "urdf",
                    "r6bot.urdf.xacro",
                ]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}
    
    # ========== 创建节点 ==========
    
    # 1. Robot State Publisher 节点
    # 发布机器人状态和TF变换
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )
    
    # 2. Controller Manager 节点
    # ROS2控制器管理器，负责管理所有控制器
    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            ParameterFile(ros2_controllers_file, allow_substs=True),
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="both",
    )
    
    # 3. Joint State Broadcaster Spawner 节点
    # 启动joint_state_broadcaster控制器，用于发布关节状态
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "10",
        ],
        output="screen",
    )
    
    # 4. AUBO E5 Controller Spawner 节点
    # 启动aubo_e5_controller控制器，用于执行轨迹
    aubo_e5_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "aubo_e5_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "10",
        ],
        output="screen",
    )
    
    # 5. Move Group 节点
    # MoveIt的核心规划节点，负责运动规划和执行
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            trajectory_execution,
            moveit_controllers_yaml,
            ompl_planning_pipeline_config,
            planning_scene_monitor_parameters,
            joint_limits_yaml,
        ],
    )
    
    # 6. RViz 节点
    # MoveIt的可视化工具
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("aubo_e5_moveit_config"), "config", "moveit.rviz"]
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )
    
    # ========== 使用事件处理器确保启动顺序 ==========
    # 确保controller_manager启动后再启动控制器spawner
    delay_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager_node,
            on_start=[joint_state_broadcaster_spawner],
        )
    )
    
    delay_aubo_e5_controller = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager_node,
            on_start=[aubo_e5_controller_spawner],
        )
    )
    
    # ========== 返回Launch描述 ==========
    return LaunchDescription(
        [
            robot_state_publisher_node,
            controller_manager_node,
            delay_joint_state_broadcaster,
            delay_aubo_e5_controller,
            move_group_node,
            rviz_node,
        ]
    )