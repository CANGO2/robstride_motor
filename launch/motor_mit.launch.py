from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    config = PathJoinSubstitution([
        FindPackageShare("rs_motor_ros2"),
        "config",
        "motor_mit.yaml"
    ])

    return LaunchDescription([
        Node(
            package="rs_motor_ros2",
            executable="motor_control_set_node",
            name="motor_control_set_node",
            output="screen",
            parameters=[config]
        )
    ])
