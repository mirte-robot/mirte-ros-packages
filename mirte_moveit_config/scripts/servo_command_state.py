#!/usr/bin/env python3
"""Joint state for MoveIt Servo, made from the commands it sends to the arm.

Why: Servo computes every step from the current joint state ("where the arm is
now" + a small step). It expects the arm to be where it was told within a few
milliseconds. The MIRTE servos lag about 0.2 s, the elbow more than the
shoulder, so with the measured /joint_states Servo keeps building on a lagging
position and Cartesian motions bend (eg. forward becomes forward and down).

What: this node publishes a JointState with the positions Servo last sent to
mirte_arm_position_controller, so Servo builds on its own commands. When no
command came for a while (not jogging, or MoveIt moved the arm), it follows the
measured /joint_states again, so jogging always starts from where the arm is.

Servo reads it via joint_topic in config/mirte_servo.yaml.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class ServoCommandState(Node):
    def __init__(self):
        super().__init__("servo_command_state")
        # Same joints, in the same order, as mirte_arm_position_controller
        self.joints = self.declare_parameter(
            "joints",
            ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"],
        ).value
        # Follow the measured state again after this long without commands (s)
        self.idle_time = self.declare_parameter("idle_time", 0.5).value
        rate = self.declare_parameter("publish_rate", 20.0).value

        self.positions = None  # what Servo should build on
        self.last_command = None  # time of the last command

        self.create_subscription(JointState, "/joint_states", self.measured_cb, 10)
        self.create_subscription(
            Float64MultiArray,
            "/mirte_arm_position_controller/commands",
            self.command_cb,
            10,
        )
        self.pub = self.create_publisher(
            JointState, "/mirte_arm_position_controller/command_joint_states", 10
        )
        self.create_timer(1.0 / rate, self.publish)

    def jogging(self):
        if self.last_command is None:
            return False
        idle = (self.get_clock().now() - self.last_command).nanoseconds * 1e-9
        return idle < self.idle_time

    def measured_cb(self, msg):
        # Not jogging: follow the real arm
        if self.jogging():
            return
        measured = dict(zip(msg.name, msg.position))
        if all(j in measured for j in self.joints):
            self.positions = [measured[j] for j in self.joints]

    def command_cb(self, msg):
        # Jogging: use what Servo commanded
        if len(msg.data) == len(self.joints):
            self.positions = list(msg.data)
            self.last_command = self.get_clock().now()

    def publish(self):
        if self.positions is None:
            return  # no measured state yet
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joints
        msg.position = self.positions
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ServoCommandState())


if __name__ == "__main__":
    main()
