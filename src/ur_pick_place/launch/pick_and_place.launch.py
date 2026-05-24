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

    # 3. 🌟 TF 桥梁：必须发布相机相对于基座的坐标转换
    # 参数对应 SDF 中的: 1.2 0.0 1.8 (x y z) 0 1.0 3.1415926 (r p y)
    # 确保此坐标与你的 pick_place_world.sdf 里的 camera pose 一致
    tf_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_tf_publisher",
        arguments=[
            "1.2", "0.0", "1.8", "0", "1.0", "3.1415926", 
            "base_link", "camera_link_optical"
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
    
    return LaunchDescription([tf_publisher, move_group_node, rviz_node, pick_and_place_node])