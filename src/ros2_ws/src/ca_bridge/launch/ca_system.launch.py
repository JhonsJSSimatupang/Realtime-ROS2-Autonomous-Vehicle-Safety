from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("noise_std_m", default_value="0.0"),
        DeclareLaunchArgument("latency_ms", default_value="0.0"),
        DeclareLaunchArgument("drop_prob", default_value="0.0"),
        DeclareLaunchArgument("target_speed_mps", default_value="10.0"),
        Node(
            package="ca_bridge",
            executable="ue_bridge_node",
            name="ue_bridge_node",
            output="screen",
            parameters=[{
                "noise_std_m": LaunchConfiguration("noise_std_m"),
                "latency_ms": LaunchConfiguration("latency_ms"),
                "drop_prob": LaunchConfiguration("drop_prob"),
            }],
        ),
        Node(
            package="ca_bridge",
            executable="collision_avoidance_node",
            name="collision_avoidance_node",
            output="screen",
            parameters=[{
                "target_speed_mps": LaunchConfiguration("target_speed_mps"),
            }],
        ),
    ])
