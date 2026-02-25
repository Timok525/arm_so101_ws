from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Expose a few serial args for convenience.
    port_arg = DeclareLaunchArgument(
        "port",
        default_value="/dev/ttyACM0",
        description="Serial port for the SO101 controller",
    )
    baud_arg = DeclareLaunchArgument(
        "baud",
        default_value="1000000",
        description="Serial baudrate",
    )

    so101_display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("so101_urdf"), "launch", "display.launch.py"]
            )
        )
    )

    serial_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("so101_serial_bridge"),
                    "launch",
                    "joint_state_to_serial.launch.py",
                ]
            )
        ),
        launch_arguments={
            "port": LaunchConfiguration("port"),
            "baud": LaunchConfiguration("baud"),
        }.items(),
    )

    return LaunchDescription(
        [
            port_arg,
            baud_arg,
            so101_display,
            serial_bridge,
        ]
    )
