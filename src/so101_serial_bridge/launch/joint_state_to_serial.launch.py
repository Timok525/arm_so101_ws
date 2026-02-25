from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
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

    node = Node(
        package="so101_serial_bridge",
        executable="joint_state_to_serial",
        name="joint_state_to_serial",
        output="screen",
        parameters=[
            {
                # Defaults match test_code scripts; adjust as needed.
                "port": LaunchConfiguration("port"),
                "baud": LaunchConfiguration("baud"),
                "topic": "/joint_states",
                "update_hz": 30.0,
                "joint_names": [
                    "joint_1",
                    "joint_2",
                    "joint_3",
                    "joint_4",
                    "joint_5",
                    "joint_6",
                ],
                "servo_ids": [1, 2, 3, 4, 5, 6],
                "zero_offsets": [2077, 2025, 2079, 2038, 2051, 2208],
                "directions": [1, 1, 1, 1, 1, 1],
                "torque_enable_on_start": True,
                # End-of-control behavior (Ctrl+C / shutdown)
                "return_on_shutdown": True,
                "return_target": "initial",
                "return_sleep_sec": 2.0,
                "torque_disable_on_shutdown": True,
                # If you want to return to the pose before homing, set both:
                "capture_initial_positions_on_start": True,
            }
        ],
    )

    return LaunchDescription([port_arg, baud_arg, node])
