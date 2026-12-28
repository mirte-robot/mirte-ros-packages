from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Driving the base with an 8BitDo Ultimate 2C controller.
# The button and axis numbers differ between Bluetooth and USB (other driver),
# so they are in config/8bitdo_<connection>.yaml:
#   ros2 launch mirte_teleop teleop_joy_8b.launch.py              (Bluetooth)
#   ros2 launch mirte_teleop teleop_joy_8b.launch.py connection:=usb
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
                package="joy_linux",
                executable="joy_linux_node",
                name="joy_linux_node",
                parameters=[{"deadzone": 0.1, "autorepeat_rate": 20.0}],
            ),
            Node(
                package="teleop_twist_joy",
                executable="teleop_node",
                name="teleop_joy_node",
                parameters=[
                    {
                        "scale_linear.x": 1.0,
                        "scale_linear.y": 1.0,
                        "scale_angular.yaw": 4.0,
                    },
                    buttons_file,
                ],
                remappings=[("/cmd_vel", "/mirte_base_controller/cmd_vel")],
            ),
        ]
    )
