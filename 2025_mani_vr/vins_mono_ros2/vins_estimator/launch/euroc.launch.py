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

    support_path = PathJoinSubstitution([config_pkg_path, "support_files"])

    # Define the vins_estimator node
    vins_estimator_node_0 = Node(
        package="vins_estimator",
        executable="vins_estimator",
        name="vins_estimator_cam0",
        namespace="vins_estimator_cam0",
        output="screen",
        parameters=[{"config_file": config_path_cam0, "vins_folder": vins_path}],
    )

    # Define the pose_graph node
    pose_graph_node_0 = Node(
        package="pose_graph",
        executable="pose_graph",
        name="pose_graph_cam0",
        namespace="pose_graph_cam0",
        output="screen",
        parameters=[
            {
                "config_file": config_path_cam0,
                "support_file": support_path,
                "visualization_shift_x": 0,
                "visualization_shift_y": 0,
                "skip_cnt": 0,
                "skip_dis": 0.0,
            }
        ],
    )

    # Define the vins_estimator node
    vins_estimator_node_1 = Node(
        package="vins_estimator",
        executable="vins_estimator",
        name="vins_estimator_cam1",
        namespace="vins_estimator_cam1",
        output="screen",
        parameters=[{"config_file": config_path_cam1, "vins_folder": vins_path}],
    )

    # Define the pose_graph node
    pose_graph_node_1 = Node(
        package="pose_graph",
        executable="pose_graph",
        name="pose_graph_cam0",
        namespace="pose_graph_cam1",
        output="screen",
        parameters=[
            {
                "config_file": config_path_cam1,
                "support_file": support_path,
                "visualization_shift_x": 0,
                "visualization_shift_y": 0,
                "skip_cnt": 0,
                "skip_dis": 0.0,
            }
        ],
    )

    return LaunchDescription(
        [
            LogInfo(msg=["[vins estimator launch] config path cam0: ", config_path_cam0]),
            LogInfo(msg=["[vins estimator launch] config path cam1: ", config_path_cam1]),
            LogInfo(msg=["[vins estimator launch] vins path: ", vins_path]),
            LogInfo(msg=["[vins estimator launch] support path: ", support_path]),
            vins_estimator_node_0,
            pose_graph_node_0,
            vins_estimator_node_1,
            pose_graph_node_1,
        ]
    )
