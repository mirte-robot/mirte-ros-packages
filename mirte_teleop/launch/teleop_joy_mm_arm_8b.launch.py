from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Driving the base and the arm with an 8BitDo Ultimate 2C controller.
# The button and axis numbers differ between Bluetooth and USB (other driver),
# so they are in config/8bitdo_<connection>.yaml:
#   ros2 launch mirte_teleop teleop_joy_mm_arm_8b.launch.py              (Bluetooth)
#   ros2 launch mirte_teleop teleop_joy_mm_arm_8b.launch.py connection:=usb
# For another controller, make a copy of that yaml file with its numbers.
def generate_launch_description():
    connection = LaunchConfiguration("connection")
    buttons_file = [
        FindPackageShare("mirte_teleop"),
        "/config/8bitdo_",
        connection,
        ".yaml",
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "connection",
                default_value="bluetooth",
                choices=["bluetooth", "usb"],
                description="How the controller is connected",
            ),
            Node(
                package="mirte_teleop",
                executable="mirte_master_arm.py",
                name="mirte_master_arm",
                parameters=[
                    {
                        "deadzone": 0.01,
                        "max_pan_angle": 1.0,
                        "filter_alpha": 0.2,
                        "command_epsilon": 0.01,
                    },
                    buttons_file,
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [FindPackageShare("mirte_teleop"), "/launch/teleop_joy_8b.launch.py"]
                ),
                launch_arguments={"connection": connection}.items(),
            ),
        ]
    )
