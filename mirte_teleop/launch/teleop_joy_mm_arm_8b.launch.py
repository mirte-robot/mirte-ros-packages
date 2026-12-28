from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


# works for 8BitDo Ultimate 2C controller
# if other controller, maybe change the included launch file to teleop_joy.launch.py
def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="mirte_teleop",
                executable="mirte_master_arm.py",
                name="mirte_master_arm",
                parameters=[
                    {
                        "joy_open_gripper": -1,
                        "joy_close_gripper": -1,
                        "joy_toggle_gripper": 5,  # RB opens / closes the gripper
                        "joy_axis_horizontal": 3,  # right stick left/right
                        "joy_axis_vertical": 4,  # right stick up/down
                        "deadzone": 0.01,
                        "max_pan_angle": 1.0,
                        "filter_alpha": 0.2,
                        "command_epsilon": 0.01,
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("mirte_teleop"),
                        "launch",
                        "teleop_joy_8b.launch.py",
                    )
                )
            ),
        ]
    )
