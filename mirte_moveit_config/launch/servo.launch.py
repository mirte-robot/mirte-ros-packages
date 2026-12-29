"""MoveIt Servo for the MIRTE Master arm (see config/mirte_servo.yaml).

Runs next to move_group (which keeps the planning scene). Before Servo moves
the arm, mirte_arm_position_controller must be active and Servo started:
  ros2 control switch_controllers --activate mirte_arm_position_controller --deactivate mirte_arm_controller
  ros2 service call /servo_node/start_servo std_srvs/srv/Trigger
"""

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "mirte_master", package_name="mirte_moveit_config"
    ).to_moveit_configs()

    servo_file = (
        get_package_share_directory("mirte_moveit_config") + "/config/mirte_servo.yaml"
    )
    with open(servo_file, "r") as f:
        servo_params = {"moveit_servo": yaml.safe_load(f)}

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        parameters=[
            servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        output="screen",
    )

    # Servo's own commands as joint state, see scripts/servo_command_state.py
    command_state = Node(
        package="mirte_moveit_config",
        executable="servo_command_state.py",
        name="servo_command_state",
        output="screen",
    )

    return LaunchDescription([command_state, servo_node])
