from launch import LaunchDescription
from launch.actions import TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 1. 初始化 MoveIt 配置
    moveit_config = MoveItConfigsBuilder("ur5e_robotiq", package_name="ur5e_robotiq_moveit_config").to_moveit_configs()
    
    # 2. 优化轨迹执行参数 (防止因仿真延迟导致的规划器报错)
    moveit_config_dict = moveit_config.to_dict()
    if "trajectory_execution" in moveit_config_dict:
        moveit_config_dict["trajectory_execution"]["allowed_execution_duration_scaling"] = 5.0
        moveit_config_dict["trajectory_execution"]["allowed_goal_duration_margin"] = 5.0

    # 3. 🌟 TF 桥梁：拆分为物理外壳坐标与光学坐标，完美补全光学翻转
    # 3. 🌟 TF 桥梁：拆分为物理外壳坐标与光学坐标，完美补全光学翻转
    camera_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_base_tf",
        # 强制使用命名参数，修正 Z=1.0 高度差，彻底杜绝欧拉角乱序！
        arguments=[
            "--x", "1.2", "--y", "0.0", "--z", "1.0", 
            "--roll", "0.0", "--pitch", "1.0", "--yaw", "3.1415926",
            "--frame-id", "base_link", "--child-frame-id", "camera_link"
        ],
        parameters=[{"use_sim_time": True}]
    )

    camera_optical_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_optical_tf",
        # 光学翻转
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.0", 
            "--roll", "-1.5708", "--pitch", "0.0", "--yaw", "-1.5708",
            "--frame-id", "camera_link", "--child-frame-id", "camera_link_optical"
        ],
        parameters=[{"use_sim_time": True}]
    )

    # 4. MoveGroup 核心节点
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config_dict, 
            {"use_sim_time": True}
        ],
    )
    
    # 5. RViz 可视化
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("ur5e_robotiq_moveit_config"), "config", "moveit.rviz"
    ])
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": True}
        ],
    )
    
    # 6. 逻辑执行节点 (添加 5 秒延时，等待 MoveIt 启动完全后再开始)
    pick_and_place_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ur_pick_place",
                executable="pick_and_place.py",
                name="pick_and_place_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            )
        ],
    )
    
    # 7. 确保所有节点变量在上方全部定义完成后，再统一放入 LaunchDescription 返回
    return LaunchDescription([
        camera_base_tf, 
        camera_optical_tf, 
        move_group_node, 
        rviz_node, 
        pick_and_place_node
    ])