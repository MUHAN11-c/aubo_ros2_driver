"""
AUBO机器人MoveIt启动文件（集成控制器）

该文件用于启动AUBO机器人的MoveIt运动规划框架，包括：
- 机器人描述（URDF）和语义描述（SRDF）的加载
- MoveIt规划组配置
- OMPL规划器配置
- 轨迹执行控制器配置
- ROS2控制器管理器（controller_manager）
- 关节轨迹控制器（joint_trajectory_controller）
- RViz可视化
- 必要的TF发布节点

使用示例：
--------
1. 使用fake_hardware（仿真/测试）：
   ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_fake_hardware:=true

2. 使用真实机器人：
   ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 robot_ip:=192.168.127.128 use_fake_hardware:=false

3. 仅用于规划测试（不启动控制器）：
   ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 start_controllers:=false

作者: AUBO ROS2驱动开发团队
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os
import yaml


def load_yaml(package_name, file_path):
    """
    从ROS2包中加载YAML配置文件
    
    该函数用于安全地加载MoveIt配置文件，包括运动学配置、关节限制等。
    
    参数:
        package_name (str): ROS2包的名称，例如 "aubo_moveit_config"
        file_path (str): 相对于包share目录的文件路径，例如 "config/kinematics.yaml"
    
    返回:
        dict: 解析后的YAML内容，如果加载失败则返回None
    
    异常处理:
        捕获EnvironmentError（包括IOError、OSError和WindowsError），
        在加载失败时打印错误信息并返回None
    """
    # 获取ROS2包的share目录路径
    package_path = get_package_share_directory(package_name)
    # 构建YAML文件的绝对路径
    absolute_file_path = os.path.join(package_path, file_path)
    print(f"[load_yaml] 加载YAML文件: package={package_name}, file_path={file_path}")
    print(f"[load_yaml] 完整路径: {absolute_file_path}")

    try:
        # 使用安全加载方式读取YAML文件，避免执行恶意代码
        with open(absolute_file_path, "r") as file:
            result = yaml.safe_load(file)
            print(f"[load_yaml] 成功加载YAML文件，返回值类型: {type(result)}")
            if result:
                print(f"[load_yaml] YAML内容: {result}")
            return result
    except EnvironmentError as e:  # 捕获IOError, OSError和WindowsError的父类
        print(f"[load_yaml] 错误: 无法加载YAML文件 - {e}")
        return None


def launch_setup(context, *args, **kwargs):
    """
    Launch设置函数
    
    该函数是ROS2 Launch系统的核心配置函数，负责：
    1. 解析命令行参数和Launch配置
    2. 加载机器人描述文件（URDF/SRDF）
    3. 配置MoveIt规划参数
    4. 创建并配置所有需要启动的ROS2节点
    
    参数:
        context: Launch上下文对象，包含所有Launch配置信息
        *args: 可变位置参数
        **kwargs: 可变关键字参数
    
    返回:
        list: 包含所有需要启动的Node对象的列表
    """
    print("=" * 80)
    print("[launch_setup] 开始启动配置")
    print("=" * 80)
    
    # ========== 命令行参数配置 ==========
    # 从Launch配置中获取命令行参数，这些参数可以在启动时通过命令行覆盖
    robot_xacro_file = LaunchConfiguration("robot_xacro_file")  # 机器人Xacro文件名
    support_package = LaunchConfiguration("support_package")  # 机器人描述包名称
    moveit_config_package = LaunchConfiguration("moveit_config_package")  # MoveIt配置包名称
    moveit_config_file = LaunchConfiguration("moveit_config_file")  # SRDF配置文件名称
    aubo_type = LaunchConfiguration("aubo_type")  # AUBO机器人型号
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")  # 是否使用fake硬件
    robot_ip = LaunchConfiguration("robot_ip")  # 机器人IP地址
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands")  # 假传感器命令
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")  # 初始关节控制器
    start_controllers = LaunchConfiguration("start_controllers")  # 是否启动控制器
    runtime_config_package = LaunchConfiguration("runtime_config_package")  # 运行时配置包
    controllers_file = LaunchConfiguration("controllers_file")  # 控制器配置文件
    
    # 打印LaunchConfiguration的值（需要通过perform方法获取实际值）
    print("\n[launch_setup] LaunchConfiguration 参数值:")
    print(f"  robot_xacro_file: {robot_xacro_file.perform(context)}")
    print(f"  support_package: {support_package.perform(context)}")
    print(f"  moveit_config_package: {moveit_config_package.perform(context)}")
    print(f"  moveit_config_file: {moveit_config_file.perform(context)}")
    print(f"  aubo_type: {aubo_type.perform(context)}")
    print(f"  use_fake_hardware: {use_fake_hardware.perform(context)}")
    print(f"  robot_ip: {robot_ip.perform(context)}")
    print(f"  start_controllers: {start_controllers.perform(context)}")

    # ========== 机器人描述配置 ==========
    # 构建机器人URDF描述的命令，使用xacro工具处理Xacro文件
    # 构建xacro命令来生成机器人URDF描述
    # 命令格式: xacro <xacro_file_path> aubo_type:=<aubo_type> use_fake_hardware:=<value> ...
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),  # 查找xacro可执行文件路径
            " ",
            PathJoinSubstitution(
                [FindPackageShare(support_package), "urdf/xacro/inc/", robot_xacro_file]  # Xacro文件路径
            ),
            " ",
            "aubo_type:=",  # 传递机器人型号参数
            aubo_type,
            " ",
            "use_fake_hardware:=",  # 传递fake硬件参数
            use_fake_hardware,
            " ",
            "fake_sensor_commands:=",  # 传递假传感器命令参数
            fake_sensor_commands,
            " ",
            "robot_ip:=",  # 传递机器人IP参数
            robot_ip,
            " ",
        ]
    )
    print(f"\n[launch_setup] robot_description_content 类型: {type(robot_description_content)}")
    try:
        robot_desc_cmd_str = robot_description_content.describe()
        print(f"[launch_setup] robot_description_content 描述: {robot_desc_cmd_str}")
    except:
        pass
    
    # 将机器人描述封装为参数字典，供ROS2节点使用
    robot_description = {"robot_description": robot_description_content}
    print(f"[launch_setup] robot_description 类型: {type(robot_description)}")
    print(f"[launch_setup] robot_description 键: {list(robot_description.keys())}")

    # ========== 机器人语义描述配置（SRDF）==========
    # SRDF（Semantic Robot Description Format）包含MoveIt特定的语义信息，
    # 如规划组、末端执行器、虚拟关节等
    robot_description_semantic_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),  # 使用xacro处理SRDF文件
            " ",
            PathJoinSubstitution(
                [FindPackageShare(moveit_config_package), "config", moveit_config_file]  # SRDF文件路径
            ),
        ]
    )
    print(f"\n[launch_setup] robot_description_semantic_content 类型: {type(robot_description_semantic_content)}")
    
    # 执行命令获取SRDF内容（XML字符串）
    semantic_result = robot_description_semantic_content.perform(context)
    print(f"[launch_setup] robot_description_semantic_content.perform() 返回值类型: {type(semantic_result)}")
    print(f"[launch_setup] robot_description_semantic_content.perform() 返回值长度: {len(semantic_result) if semantic_result else 0}")
    if semantic_result:
        print(f"[launch_setup] robot_description_semantic 前200字符: {semantic_result[:200]}...")
    
    # 将SRDF内容封装为参数字典
    robot_description_semantic = {
        "robot_description_semantic": semantic_result
    }
    print(f"[launch_setup] robot_description_semantic 类型: {type(robot_description_semantic)}")
    print(f"[launch_setup] robot_description_semantic 键: {list(robot_description_semantic.keys())}")

    # ========== 运动学配置 ==========
    # 加载运动学求解器配置（如KDL、Trac-IK等）
    # 包含每个规划组的运动学求解器类型和参数
    kinematics_yaml = load_yaml(
        "aubo_moveit_config", "config/kinematics.yaml"
    )
    print(f"\n[launch_setup] kinematics_yaml 类型: {type(kinematics_yaml)}")
    if kinematics_yaml:
        print(f"[launch_setup] kinematics_yaml 内容: {kinematics_yaml}")

    # ========== 关节限制配置 ==========
    # 加载关节限制配置，包括每个关节的速度、加速度、位置限制等
    # 这些限制用于运动规划和安全检查
    joint_limits_result = load_yaml(
        "aubo_moveit_config", "config/joint_limits.yaml"
    )
    print(f"\n[launch_setup] joint_limits load_yaml 返回值类型: {type(joint_limits_result)}")
    if joint_limits_result:
        print(f"[launch_setup] joint_limits 内容: {joint_limits_result}")
    
    # 将关节限制封装为MoveIt期望的格式
    joint_limits_yaml = {
        "robot_description_planning": joint_limits_result  # MoveIt使用此键名
    }
    print(f"[launch_setup] joint_limits_yaml 类型: {type(joint_limits_yaml)}")
    print(f"[launch_setup] joint_limits_yaml 键: {list(joint_limits_yaml.keys())}")

    # ========== OMPL规划器配置 ==========
    # OMPL（Open Motion Planning Library）是MoveIt使用的运动规划库
    # 配置OMPL规划器的基本参数和请求适配器
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",  # 使用OMPL规划器接口
            # 请求适配器链：按顺序处理规划请求
            # - AddTimeOptimalParameterization: 添加时间最优参数化
            # - ResolveConstraintFrames: 解析约束坐标系
            # - FixWorkspaceBounds: 修复工作空间边界
            # - FixStartStateBounds: 修复起始状态边界
            # - FixStartStateCollision: 修复起始状态碰撞
            # - FixStartStatePathConstraints: 修复起始状态路径约束
            "request_adapters": """default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints""",
            "start_state_max_bounds_error": 0.1,  # 起始状态最大边界误差（米）
            "sample_duration": 0.005,  # 采样持续时间（秒）
        }
    }
    # 从YAML文件加载OMPL规划器的详细配置（如RRT、PRM等算法的参数）
    ompl_planning_yaml = load_yaml(
        "aubo_moveit_config", "config/ompl_planning.yaml"
    )
    print(f"\n[launch_setup] ompl_planning_yaml 类型: {type(ompl_planning_yaml)}")
    if ompl_planning_yaml:
        print(f"[launch_setup] ompl_planning_yaml 内容: {ompl_planning_yaml}")
    
    # 将YAML配置合并到基础配置中
    # ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)
    print(f"[launch_setup] ompl_planning_pipeline_config 更新后: {ompl_planning_pipeline_config}")

    # ========== 轨迹执行控制器配置 ==========
    # 加载MoveIt控制器配置，定义如何将规划好的轨迹发送到机器人控制器
    moveit_simple_controllers_yaml = load_yaml(
        "aubo_moveit_config", "config/moveit_controllers.yaml"
    )
    print(f"\n[launch_setup] moveit_simple_controllers_yaml 类型: {type(moveit_simple_controllers_yaml)}")
    if moveit_simple_controllers_yaml:
        print(f"[launch_setup] moveit_simple_controllers_yaml 内容: {moveit_simple_controllers_yaml}")
    
    # 配置MoveIt控制器管理器
    # MoveItSimpleControllerManager是MoveIt提供的简单控制器管理器实现
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,  # 控制器配置
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",  # 管理器类型
    }
    print(f"[launch_setup] moveit_controllers 类型: {type(moveit_controllers)}")
    print(f"[launch_setup] moveit_controllers 内容: {moveit_controllers}")

    # ========== 轨迹执行参数配置 ==========
    # 配置轨迹执行的行为和容差参数
    trajectory_execution = {
        # MoveIt不会自动处理控制器切换，需要外部管理
        "moveit_manage_controllers": False,
        # 允许的执行持续时间缩放因子（1.2表示允许比规划时间多20%）
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        # 允许的目标持续时间裕量（秒），用于处理执行延迟
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        # 允许的起始状态容差（米），用于验证起始位置
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }
    print(f"\n[launch_setup] trajectory_execution 内容: {trajectory_execution}")

    # ========== 规划场景监控器配置 ==========
    # 规划场景监控器负责监控和发布规划场景的变化，包括：
    # - 机器人状态更新
    # - 碰撞对象更新
    # - 几何形状更新
    # - 坐标变换更新
    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,  # 发布规划场景
        "publish_geometry_updates": True,  # 发布几何更新
        "publish_state_updates": True,  # 发布状态更新
        "publish_transforms_updates": True,  # 发布坐标变换更新
        "planning_scene_monitor_options": {
            "name": "planning_scene_monitor",  # 监控器名称
            "robot_description": "robot_description",  # 机器人描述参数名
            "joint_state_topic": "/joint_states",  # 关节状态话题
            "attached_collision_object_topic": "/move_group/planning_scene_monitor",  # 附加碰撞对象话题
            "publish_planning_scene_topic": "/move_group/publish_planning_scene",  # 发布规划场景话题
            "monitored_planning_scene_topic": "/move_group/monitored_planning_scene",  # 监控的规划场景话题
            "wait_for_initial_state_timeout": 10.0,  # 等待初始状态的超时时间（秒）
           }
    }
    print(f"\n[launch_setup] planning_scene_monitor_parameters 内容: {planning_scene_monitor_parameters}")

    # ========== MoveIt Move Group节点 ==========
    # move_group是MoveIt的核心节点，提供运动规划服务
    # 它接收运动规划请求，使用配置的规划器生成轨迹，并管理规划场景
    move_group_node = Node(
        package="moveit_ros_move_group",  # MoveIt move_group包
        executable="move_group",  # 可执行文件名
        output="screen",  # 输出到屏幕
        parameters=[
            robot_description,  # 机器人URDF描述
            robot_description_semantic,  # 机器人SRDF语义描述
            kinematics_yaml,  # 运动学求解器配置
            ompl_planning_pipeline_config,  # OMPL规划器配置
            trajectory_execution,  # 轨迹执行参数
            moveit_controllers,  # 控制器配置
            planning_scene_monitor_parameters,  # 规划场景监控器配置
            joint_limits_yaml,  # 关节限制配置
        ],
    )

    # ========== RViz可视化节点 ==========
    # RViz用于3D可视化机器人模型、规划场景和运动轨迹
    rviz_base = os.path.join(
        get_package_share_directory("aubo_moveit_config"), "config"
    )
    print(f"\n[launch_setup] rviz_base 路径: {rviz_base}")
    
    # RViz配置文件路径，包含显示设置和插件配置
    rviz_config = os.path.join(rviz_base, "view_robot.rviz")
    print(f"[launch_setup] rviz_config 路径: {rviz_config}")
    rviz_node = Node(
        package="rviz2",  # RViz2包
        executable="rviz2",  # RViz2可执行文件
        name="rviz2",  # 节点名称
        output="log",  # 输出到日志文件
        arguments=["-d", rviz_config],  # 指定配置文件
        parameters=[
            robot_description,  # 机器人描述（用于显示机器人模型）
            robot_description_semantic,  # 语义描述（用于显示规划组）
            ompl_planning_pipeline_config,  # 规划器配置
            kinematics_yaml,  # 运动学配置
            joint_limits_yaml,  # 关节限制配置
        ],
    )

    # ========== 静态坐标变换发布节点 ==========
    # 发布从world到base_link的静态坐标变换
    # 参数: x y z roll pitch yaw parent_frame child_frame
    # 这里设置为单位变换（无位移和旋转）
    static_tf_node = Node(
        package="tf2_ros",  # TF2 ROS包
        executable="static_transform_publisher",  # 静态变换发布器
        name="static_transform_publisher",  # 节点名称
        output="log",  # 输出到日志
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"],  # 变换参数
    )

    # ========== 机器人状态发布节点 ==========
    # 根据关节状态和机器人描述发布TF变换树
    # 将关节角度转换为机器人各部分的位姿并发布为TF
    robot_state_pub_node = Node(
        package="robot_state_publisher",  # 机器人状态发布器包
        executable="robot_state_publisher",  # 可执行文件
        name="robot_state_publisher",  # 节点名称
        output="both",  # 同时输出到屏幕和日志
        parameters=[robot_description],  # 需要机器人描述来计算TF
    )
    
    # ========== 关节状态发布GUI节点 ==========
    # 提供图形界面用于手动控制关节角度（用于测试和调试）
    # 在RViz中可以实时看到机器人姿态变化
    joint_state_publisher_node = Node(
        package='joint_state_publisher_gui',  # 关节状态发布器GUI包
        executable='joint_state_publisher_gui',  # GUI可执行文件
        name='joint_state_publisher_gui',  # 节点名称
        parameters=[robot_description]  # 需要机器人描述来知道有哪些关节
        )

    # ========== ROS2控制器配置 ==========
    # 加载控制器配置文件
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", controllers_file]
    )
    print(f"\n[launch_setup] robot_controllers 配置文件: {robot_controllers.perform(context)}")
    
    # ========== AUBO控制节点 ==========
    # 启动ROS2控制节点（controller_manager），管理所有控制器
    # 只有在start_controllers为true时才启动
    aubo_control_node = None
    joint_state_broadcaster_spawner = None
    initial_joint_controller_spawner = None
    
    if start_controllers.perform(context) == "true":
        print("\n[launch_setup] 启动控制器节点...")
        aubo_control_node = Node(
            package="aubo_ros2_driver",
            executable="aubo_ros2_control_node",
            parameters=[robot_description, robot_controllers],
            output="both",
        )
        
        # 启动joint_state_broadcaster控制器
        # 添加超时参数，等待controller_manager服务可用
        joint_state_broadcaster_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "10",  # 等待10秒让controller_manager启动
            ],
        )
        
        # 启动joint_trajectory_controller控制器
        # 添加超时参数，等待controller_manager服务可用
        initial_joint_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                initial_joint_controller,
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "10",  # 等待10秒让controller_manager启动
            ],
        )
    else:
        print("\n[launch_setup] 跳过控制器启动（start_controllers=false）")
        print("  MoveIt将无法执行轨迹，但规划功能仍然可用")

    # ========== 汇总所有节点 ==========
    # 将所有需要启动的节点添加到列表中
    # 重要：controller_manager必须在spawner之前启动
    nodes_to_start = [
        static_tf_node,  # 静态TF发布节点（最先启动，其他节点可能依赖它）
        robot_state_pub_node,  # 机器人状态发布节点
    ]
    
    # 如果启动控制器，添加控制器相关节点
    if start_controllers.perform(context) == "true":
        # 首先启动controller_manager节点
        nodes_to_start.append(aubo_control_node)  # ROS2控制节点（controller_manager）
        
        # 使用事件处理器确保controller_manager启动后再启动spawner
        # 这样可以避免spawner在controller_manager服务可用之前尝试连接
        delay_joint_state_broadcaster = RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=aubo_control_node,
                on_start=[joint_state_broadcaster_spawner],
            )
        )
        
        delay_joint_controller = RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=aubo_control_node,
                on_start=[initial_joint_controller_spawner],
            )
        )
        
        nodes_to_start.append(delay_joint_state_broadcaster)  # 延迟启动关节状态广播器
        nodes_to_start.append(delay_joint_controller)  # 延迟启动关节轨迹控制器
    else:
        # 如果不启动控制器，使用joint_state_publisher_gui进行可视化
        nodes_to_start.append(joint_state_publisher_node)  # 关节状态发布GUI节点
    
    # MoveIt和RViz节点（可以在控制器之后启动）
    nodes_to_start.append(move_group_node)  # MoveIt规划节点
    nodes_to_start.append(rviz_node)  # RViz可视化节点
    
    print(f"\n[launch_setup] 准备启动的节点数量: {len(nodes_to_start)}")
    for i, node in enumerate(nodes_to_start):
        if node is not None:
            print(f"  [{i+1}] {node.name if hasattr(node, 'name') else '未知节点'}")
    print("=" * 80)
    print("[launch_setup] 启动配置完成")
    print("=" * 80)
    
    # 返回节点列表，Launch系统将启动这些节点
    return nodes_to_start


def generate_launch_description():
    """
    生成Launch描述
    
    这是ROS2 Launch系统的入口函数，负责：
    1. 声明所有可用的命令行参数
    2. 创建Launch描述对象
    3. 将参数和启动函数组合在一起
    
    返回:
        LaunchDescription: 包含所有Launch配置的对象
    """
    # 声明命令行参数列表
    declared_arguments = []

    # ========== 声明Launch参数 ==========
    # 这些参数可以通过命令行覆盖，例如：
    # ros2 launch aubo_moveit_config aubo_moveit.launch.py robot_xacro_file:=custom.xacro
    
    # 机器人Xacro文件名参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_xacro_file",
            default_value="aubo_ros2.xacro",  # 默认值
            description="Xacro describing the robot.",  # 参数描述
            choices=["aubo_ros2.xacro"],  # 可选值列表
        )
    )
    
    # 机器人描述包名称参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "support_package",
            default_value="aubo_description",  # 默认包名
            description="Name of the support package",  # 参数描述
            choices=["aubo_description"],  # 可选值
        )
    )
    
    # MoveIt配置包名称参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_config_package",
            default_value="aubo_moveit_config",  # 默认包名
            description="Name of the support package",  # 参数描述
            choices=["aubo_moveit_config"],  # 可选值
        )
    )
    
    # SRDF配置文件名称参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_config_file",
            description="Name of the SRDF file",  # 参数描述
            default_value="aubo_robot.srdf",  # 默认SRDF文件名
            choices=["aubo_robot.srdf"],  # 可选值
        )
    )
    
    # AUBO机器人型号参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "aubo_type",
            default_value="aubo_i5",  # 默认机器人型号
            description="AUBO robot type (e.g., aubo_i5, aubo_i10, etc.)",  # 参数描述
        )
    )
    
    # 是否使用fake硬件参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="true",  # 默认使用fake硬件（安全）
            description="Start robot with fake hardware mirroring command to its states.",  # 参数描述
        )
    )
    
    # 机器人IP地址参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip",
            default_value="None",  # 默认值
            description="IP of robot computer. Used only if 'use_fake_hardware' parameter is false.",  # 参数描述
        )
    )
    
    # 假传感器命令参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "fake_sensor_commands",
            default_value="false",  # 默认值
            description="Enable fake command interfaces for sensors used for simple simulations. Used only if 'use_fake_hardware' parameter is true.",  # 参数描述
        )
    )
    
    # 初始关节控制器参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="joint_trajectory_controller",  # 默认控制器
            description="Robot controller to start.",  # 参数描述
        )
    )
    
    # 是否启动控制器参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "start_controllers",
            default_value="true",  # 默认启动控制器
            description="Whether to start the controller manager and controllers. Set to false for planning-only mode.",  # 参数描述
        )
    )
    
    # 运行时配置包参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="aubo_ros2_driver",  # 默认包名
            description='Package with the controller\'s configuration in "config" folder.',  # 参数描述
        )
    )
    
    # 控制器配置文件参数
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="aubo_controllers.yaml",  # 默认配置文件
            description="YAML file with the controllers configuration.",  # 参数描述
        )
    )

    # 创建并返回Launch描述对象
    # OpaqueFunction用于延迟执行launch_setup函数，直到所有参数解析完成
    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
