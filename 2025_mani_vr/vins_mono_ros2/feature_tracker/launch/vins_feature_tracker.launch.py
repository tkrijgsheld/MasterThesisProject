from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config_pkg_path = get_package_share_directory("config_pkg")

    config_path_cam0 = PathJoinSubstitution([config_pkg_path, "config/config_cam0.yaml"])
    config_path_cam1 = PathJoinSubstitution([config_pkg_path, "config/config_cam1.yaml"])
    # config_path = PathJoinSubstitution([config_pkg_path, "config/euroc/euroc_config.yaml"])

    vins_path = PathJoinSubstitution([config_pkg_path, "config/../"])

    # Define the node0
    feature_tracker_node_0 = Node(
        package="feature_tracker",
        executable="feature_tracker",
        name="feature_tracker",
        namespace="feature_tracker_cam0",
        output="screen",
        parameters=[{"config_file": config_path_cam0, "vins_folder": vins_path}],
    )
    # Define the node1
    feature_tracker_node_1 = Node(
        package="feature_tracker",
        executable="feature_tracker",
        name="feature_tracker",
        namespace="feature_tracker_cam1",
        output="screen",
        parameters=[{"config_file": config_path_cam1, "vins_folder": vins_path}],
    )

    # rviz_config_path = PathJoinSubstitution([config_pkg_path, "config/vins_euroc_rviz.rviz"])
    rviz_config_path = PathJoinSubstitution([config_pkg_path, "config/vins_dual_cams.rviz"])

    rviz_node = Node(
        package="rviz2", executable="rviz2", name="rviz2", arguments=["-d", rviz_config_path], output="screen"
    )

    return LaunchDescription(
        [LogInfo(msg=["[feature tracker launch] config path cam0: ", config_path_cam0]), 
         LogInfo(msg=["[feature tracker launch] config path cam1: ", config_path_cam1]), 
         feature_tracker_node_0, 
         feature_tracker_node_1, 
         rviz_node]
    )
