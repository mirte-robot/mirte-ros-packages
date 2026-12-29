#!/usr/bin/env python3
"""Joystick teleop for the MIRTE Master arm.

The right stick sets a pose of the arm (not a speed): left/right turns the arm
(shoulder_pan), up/down moves shoulder, elbow and wrist together along a fixed
set of poses (see calc_targets). Releasing the stick brings the arm back to
the rest pose. Each joint moves smoothly towards its target: every cycle
(10 Hz) it covers filter_alpha (20 %) of the remaining distance, but not
faster than max_speed (0.8 rad/s).

The wrist is not in the poses: it is computed from shoulder and elbow, so the
gripper keeps the same angle (horizontal by default, parameter gripper_tilt).
Shoulder, elbow and wrist turn around parallel axes, so the angle of the
gripper is simply shoulder + elbow + wrist.

The angles go to ros2_control: one message per cycle with all arm joints to
the position controller (JointGroupPositionController, mirte_arm_position_controller).
That controller is switched on when the stick is used, and MoveIt switches back
to its own controller (mirte_arm_controller) when it executes a plan. The
gripper goes through the gripper action, the same as MoveIt.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Float64MultiArray
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListControllers, SwitchController


class MirteMasterArm(Node):
    def __init__(self):
        super().__init__("mirte_master_arm_gamepad_teleop")

        self.declare_parameter("joy_open_gripper", 5)
        self.declare_parameter("joy_close_gripper", 7)
        # One button that opens or closes the gripper, -1 = not used.
        # Any of the three gripper buttons can be set to -1 to switch it off.
        self.declare_parameter("joy_toggle_gripper", -1)
        self.declare_parameter("joy_axis_horizontal", 2)
        self.declare_parameter("joy_axis_vertical", 5)
        self.declare_parameter("deadzone", 0.01)
        self.declare_parameter("max_pan_angle", 1.0)
        self.declare_parameter("filter_alpha", 0.2)
        self.declare_parameter("command_epsilon", 0.01)
        # Maximum speed of each joint (rad/s)
        self.declare_parameter("max_speed", 0.8)
        # Angle of the gripper (rad): 0 = horizontal, positive = pointing down
        self.declare_parameter("gripper_tilt", 0.0)
        # Limits of wrist_joint (rad), as in the robot description
        self.declare_parameter("wrist_limits", [-1.53, 1.93])
        # Gripper positions (gripper_joint, rad), the same as the open/close
        # states of MoveIt (mirte_moveit_config/config/mirte_master.srdf)
        self.declare_parameter("gripper_open", 0.349)
        self.declare_parameter("gripper_close", -0.28)
        self.declare_parameter("gripper_joint", "gripper_joint")
        # The position controller and its joints, in the order of its config
        # (mirte_bringup/config/control/mirte_master_arm_control.yaml)
        self.declare_parameter("controller", "mirte_arm_position_controller")
        self.declare_parameter(
            "joints",
            ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"],
        )
        # Controllers on the same joints, switched off when this one is switched on
        self.declare_parameter("other_controllers", ["mirte_arm_controller"])

        self.joy_open_gripper = self.get_parameter("joy_open_gripper").value
        self.joy_close_gripper = self.get_parameter("joy_close_gripper").value
        self.joy_toggle_gripper = self.get_parameter("joy_toggle_gripper").value
        self.joy_axis_horizontal = self.get_parameter("joy_axis_horizontal").value
        self.joy_axis_vertical = self.get_parameter("joy_axis_vertical").value
        self.deadzone = self.get_parameter("deadzone").value
        self.max_pan_angle = self.get_parameter("max_pan_angle").value
        self.filter_alpha = self.get_parameter("filter_alpha").value
        self.command_epsilon = self.get_parameter("command_epsilon").value
        self.max_speed = self.get_parameter("max_speed").value
        self.gripper_tilt = self.get_parameter("gripper_tilt").value
        self.wrist_limits = self.get_parameter("wrist_limits").value
        self.gripper_open = self.get_parameter("gripper_open").value
        self.gripper_close = self.get_parameter("gripper_close").value
        self.gripper_joint = self.get_parameter("gripper_joint").value
        self.controller = self.get_parameter("controller").value
        self.joints = self.get_parameter("joints").value
        self.other_controllers = self.get_parameter("other_controllers").value

        self.joy_sub = self.create_subscription(Joy, "/joy", self.joy_callback, 1)
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.command_pub = self.create_publisher(
            Float64MultiArray, f"/{self.controller}/commands", 10
        )
        self.list_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.switch_client = self.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self.gripper_action_client = ActionClient(
            self, GripperCommand, "/mirte_gripper_controller/gripper_cmd"
        )

        self.prev_open_button = 0
        self.prev_close_button = 0
        self.prev_toggle_button = 0
        self.gripper_goal_active = False
        self.gripper_goal = None  # the last position that was sent
        # Where the gripper stopped when something blocked it while closing
        # (eg. an object it holds), None = not blocked.
        self.gripper_blocked_at = None

        # Current arm angles (the filtered targets), in the order of self.joints.
        # Taken from /joint_states when the controller is switched on, so the
        # arm starts from where it is (eg. after a MoveIt move).
        self.measured = {}
        self.angles = None
        self.controller_active = False
        self.switch_pending = False

        self.axes = []
        self.buttons = []
        self.timer = self.create_timer(0.1, self.joy_calc)  # 10 Hz
        # MoveIt (or the user) may switch to another controller: check now and then
        self.check_timer = self.create_timer(1.0, self.check_controller)
        self.get_logger().info("MirteMasterArm node started, listening to /joy")

    def joy_callback(self, msg: Joy):
        self.axes = msg.axes
        self.buttons = msg.buttons

    def joint_state_callback(self, msg: JointState):
        self.measured.update(zip(msg.name, msg.position))

    # --- Controller switching ---

    def check_controller(self):
        if not self.list_client.service_is_ready():
            return
        future = self.list_client.call_async(ListControllers.Request())
        future.add_done_callback(self.list_response_callback)

    def list_response_callback(self, future):
        try:
            controllers = future.result().controller
        except Exception as e:
            self.get_logger().warn(f"Could not list controllers: {e}")
            return
        active = any(
            c.name == self.controller and c.state == "active" for c in controllers
        )
        if self.controller_active and not active:
            self.get_logger().info(
                f"{self.controller} was switched off (eg. by MoveIt), "
                "the stick switches it on again"
            )
        self.controller_active = active

    def activate_controller(self):
        if self.switch_pending:
            return
        if not self.switch_client.service_is_ready():
            self.get_logger().warn("controller_manager not available", once=True)
            return
        request = SwitchController.Request()
        request.activate_controllers = [self.controller]
        request.deactivate_controllers = self.other_controllers
        request.strictness = SwitchController.Request.BEST_EFFORT
        self.switch_pending = True
        future = self.switch_client.call_async(request)
        future.add_done_callback(self.switch_response_callback)

    def switch_response_callback(self, future):
        self.switch_pending = False
        try:
            ok = future.result().ok
        except Exception as e:
            self.get_logger().error(f"Switching controllers failed: {e}")
            return
        if not ok:
            self.get_logger().error(f"Could not switch on {self.controller}")
            return
        # Start from where the arm is now
        if all(j in self.measured for j in self.joints):
            self.angles = [self.measured[j] for j in self.joints]
            self.controller_active = True
            self.get_logger().info(f"{self.controller} switched on")
        else:
            self.get_logger().warn("No joint states yet, cannot start")

    # --- Arm ---

    def joy_calc(self):
        self.calc_gripper()
        axes = self.axes

        if len(axes) <= max(self.joy_axis_horizontal, self.joy_axis_vertical):
            self.get_logger().warn("Not enough axes in Joy message", once=True)
            return

        targets = self.calc_targets(
            axes[self.joy_axis_horizontal], axes[self.joy_axis_vertical]
        )

        if not self.controller_active or self.angles is None:
            # Only take over the arm when the stick is used, so the arm stays
            # where MoveIt put it while the stick is not touched.
            stick_used = (
                abs(axes[self.joy_axis_horizontal]) > self.deadzone
                or abs(axes[self.joy_axis_vertical]) > self.deadzone
            )
            if stick_used:
                self.activate_controller()
            return

        # Pan, shoulder and elbow move towards the pose of the stick
        changed = False
        for i, target in enumerate(targets):
            if abs(target - self.angles[i]) > self.command_epsilon:
                self.angles[i] = self.filter_towards(self.angles[i], target)
                changed = True
            else:
                self.angles[i] = target

        # The wrist follows shoulder and elbow, so the gripper keeps its angle
        wrist = self.calc_wrist(self.angles[1], self.angles[2])
        if abs(wrist - self.angles[3]) > self.command_epsilon:
            # The wrist may need to move as fast as shoulder and elbow
            # together, hence twice max_speed. This only limits the first move
            # when the arm is taken over in another pose (eg. after MoveIt).
            max_step = 2 * self.max_speed * 0.1
            step = max(-max_step, min(max_step, wrist - self.angles[3]))
            self.angles[3] += step
            changed = True

        if changed:
            msg = Float64MultiArray()
            msg.data = [float(a) for a in self.angles]
            self.command_pub.publish(msg)

    def calc_targets(self, horiz, vert):
        """Target angles [pan, shoulder, elbow] for a stick position."""
        # Right stick left/right: turn the arm
        if abs(horiz) > self.deadzone:
            pan = horiz * self.max_pan_angle
        else:
            pan = 0.0
        pan = max(-self.max_pan_angle, min(self.max_pan_angle, pan))

        # Right stick up/down: shoulder and elbow together, along a
        # piecewise-linear path through a few poses (stick -1 ... 1).
        # Angles as in the robot description (URDF) and MoveIt: positive pitch
        # tips the arm forward and down, negative lifts it up and back.
        if abs(vert) > self.deadzone:
            shoulder = self.interpolate_piecewise(
                vert, [(-1.0, 0.0), (-0.6, -0.5), (0.0, 0.5), (0.4, 1.5), (1.0, 1.5)]
            )
            elbow = self.interpolate_piecewise(
                vert, [(-1.0, 0.3), (-0.6, 1.6), (0.0, 1.0), (0.4, 1.5), (1.0, 1.0)]
            )
        else:
            # Rest pose
            shoulder, elbow = 0.5, 1.0
        return [pan, shoulder, elbow]

    def calc_wrist(self, shoulder, elbow):
        """Wrist angle that gives the gripper the angle gripper_tilt."""
        # The gripper is horizontal when shoulder + elbow + wrist = pi/2
        # (checked with the robot description: tool frame gripper_tcp)
        wrist = math.pi / 2 + self.gripper_tilt - shoulder - elbow
        return max(self.wrist_limits[0], min(self.wrist_limits[1], wrist))

    def filter_towards(self, current, target):
        # Move filter_alpha of the remaining distance, but never faster than
        # max_speed, so big moves (eg. to the rest pose) stay slow and smooth
        step = self.filter_alpha * (target - current)
        max_step = self.max_speed * 0.1  # per cycle (10 Hz)
        step = max(-max_step, min(max_step, step))
        return current + step

    def interpolate_piecewise(self, x, points):
        # points must be sorted by x: [(x0, y0), (x1, y1), ...]
        if x <= points[0][0]:
            return points[0][1]
        if x >= points[-1][0]:
            return points[-1][1]

        for i in range(len(points) - 1):
            x0, y0 = points[i]
            x1, y1 = points[i + 1]

            if x0 <= x <= x1:
                t = (x - x0) / (x1 - x0)
                return y0 + t * (y1 - y0)

        return points[-1][1]

    # --- Gripper ---

    def send_gripper_request(self, position):
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = 10.0

        self.gripper_goal = position
        self.gripper_action_client.wait_for_server()
        self.get_logger().info(f"Sending gripper command: {position}")
        return self.gripper_action_client.send_goal_async(goal_msg)

    def button(self, index):
        """State of a button (0 or 1). A button number of -1 means not used."""
        if index < 0:
            return 0
        if index >= len(self.buttons):
            self.get_logger().warn("Not enough buttons in Joy message", once=True)
            return 0
        return self.buttons[index]

    def calc_gripper(self):
        open_button = self.button(self.joy_open_gripper)
        close_button = self.button(self.joy_close_gripper)
        toggle_button = self.button(self.joy_toggle_gripper)

        open_pressed = open_button and not self.prev_open_button
        close_pressed = close_button and not self.prev_close_button
        toggle_pressed = toggle_button and not self.prev_toggle_button

        self.prev_open_button = open_button
        self.prev_close_button = close_button
        self.prev_toggle_button = toggle_button

        if self.gripper_goal_active:
            return

        if toggle_pressed:
            # Close when the gripper is more than halfway open, else open. Uses
            # the measured position, so it is also right after a MoveIt move.
            halfway = (self.gripper_open + self.gripper_close) / 2
            position = self.measured.get(self.gripper_joint, self.gripper_close)
            # Something wide between the fingers keeps the gripper more than
            # halfway open: then it is closed as far as it can, so open it.
            blocked = (
                self.gripper_blocked_at is not None
                and abs(position - self.gripper_blocked_at) < 0.05
            )
            if position > halfway and not blocked:
                close_pressed = True
            else:
                open_pressed = True

        if open_pressed and not close_button:
            self.gripper_goal_active = True
            future = self.send_gripper_request(self.gripper_open)
            future.add_done_callback(self.goal_response_callback)

        elif close_pressed and not open_button:
            self.gripper_goal_active = True
            future = self.send_gripper_request(self.gripper_close)
            future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info("Gripper goal rejected")
            self.gripper_goal_active = False
            return

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f"Gripper result: {result}")
        blocked = result.stalled and not result.reached_goal
        if self.gripper_goal == self.gripper_close and blocked:
            self.gripper_blocked_at = result.position
        else:
            self.gripper_blocked_at = None
        self.gripper_goal_active = False


def main(args=None):
    rclpy.init(args=args)
    node = MirteMasterArm()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
