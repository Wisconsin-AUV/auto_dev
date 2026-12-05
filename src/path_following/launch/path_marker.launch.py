from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([FindPackageShare("path_following"), "config", "path_marker.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/bottom_cam/image_raw",
                              description="sensor_msgs/Image topic of the downward-facing camera"),
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="yaml file with the detector settings"),
        Node(
            package="path_following",
            executable="path_marker_node",
            name="path_marker",
            output="screen",
            parameters=[LaunchConfiguration("params_file"), {"image_topic": LaunchConfiguration("image_topic")}],
        ),
    ])
