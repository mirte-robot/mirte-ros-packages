"""
Check the hardware of a MIRTE Master, while ROS (mirte-ros) runs.

    ros2 run mirte_test mirte_master_hw_check

It checks one part after the other (see HWCheck.check_all) and ends with a table
of what works. The exit code is 0 when everything is OK, and 1 when something
failed.

The wheels and the arm move: put the robot on a stand first. At the start the arm
becomes loose, so you can point it upwards by hand.

To add a check: write a function that raises CheckFailed when something is
wrong, and run it from check_all. The helpers at the start of HWCheck wait for
messages and call services; they never wait forever.
"""

import math
import sys
import time
from contextlib import contextmanager

import rclpy
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import Twist
from mirte_msgs.msg import Encoder, ServoPosition
from mirte_msgs.srv import SetMotorSpeed, SetOLEDText, SetServoAngleWithTime
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState, Imu, LaserScan, PointCloud2, Range
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

WHEELS = ["front_left", "front_right", "rear_left", "rear_right"]
WHEEL_SPEED = 30  # %
WHEEL_TICKS = 100  # the encoder has to count at least this much

DRIVE_SPEED = 0.3  # m/s
DRIVE_DISTANCE = 0.5  # m, that the odometry has to measure within DRIVE_TIME
DRIVE_TIME = 15  # seconds: at a low speed the PID controller starts slowly

SONARS = ["rear_left", "rear_right"]
SONAR_CHANGE = 0.1  # m, that the distance has to change (by moving your hand)
SONAR_TIME = 20  # seconds, to hold your hand in front of the sonar

PID_CONTROLLER = "/mirte_base_pid_controller"
WHEEL_JOINTS = [f"{wheel}_wheel_joint" for wheel in WHEELS]

SERVOS = ["shoulder_pan", "shoulder_lift", "elbow", "wrist"]  # "gripper"
SERVO_SPEED = 0.5  # rad/s, so the arm moves slowly
SERVO_ERROR = 0.1  # rad, how far a servo can be from the asked angle


class CheckFailed(Exception):
    """Something does not work: the text says what."""


class HWCheck(Node):
    def __init__(self):
        super().__init__("check_node")
        self.results = []  # (part, OK or not, what is wrong)
        self.service_clients = {}

    # --- Helpers

    def run(self, part, check, *args):
        """Run one check, and remember the result for the table at the end."""
        print(f"\n--- {part}")
        problem = ""
        try:
            check(*args)
        except CheckFailed as error:
            problem = str(error)
        except Exception as error:  # a bug: go on with the other checks
            problem = f"{type(error).__name__}: {error}"
        self.results.append((part, not problem, problem))
        print(f"FAILED: {problem}" if problem else "OK")
        return not problem

    def spin_until(self, done, timeout):
        """Handle messages until done() is true, or until the time is up."""
        end = time.monotonic() + timeout
        while not done():
            if time.monotonic() > end:
                return False
            # No sleep here: every call handles only one message, so with a
            # sleep the messages come in faster than they are handled.
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    @contextmanager
    def listen(self, msg_type, topic, callback):
        """
        Subscribe to a topic, only inside the with block.

        Subscriptions that stay slow down all checks after it: this made the
        check of the depth camera fail.
        """
        if not self.spin_until(lambda: self.count_publishers(topic) > 0, 3):
            raise CheckFailed(f"topic {topic} does not exist")
        subscription = self.create_subscription(msg_type, topic, callback, 1)
        try:
            yield
        finally:
            self.destroy_subscription(subscription)

    def wait_for_message(self, msg_type, topic, timeout, accept=None, wrong=""):
        """Return the first message (for which accept(message) is true)."""
        received = []
        accepted = []

        def callback(msg):
            received.append(msg)
            if accept is None or accept(msg):
                accepted.append(msg)

        with self.listen(msg_type, topic, callback):
            self.spin_until(lambda: accepted, timeout)
        if not received:
            raise CheckFailed(f"no messages on {topic} in {timeout} seconds")
        if not accepted:
            raise CheckFailed(wrong)
        return accepted[0]

    def call_service(self, srv_type, name, request):
        """Call a service, and return its answer."""
        if name not in self.service_clients:
            self.service_clients[name] = self.create_client(srv_type, name)
        client = self.service_clients[name]
        if not client.wait_for_service(timeout_sec=3.0):
            raise CheckFailed(f"service {name} does not exist")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            client.remove_pending_request(future)
            raise CheckFailed(f"service {name} does not answer")
        return future.result()

    # --- Wheels

    def set_wheel_speed(self, wheel, speed):
        self.call_service(
            SetMotorSpeed,
            f"/io/motor/{wheel}/set_speed",
            SetMotorSpeed.Request(speed=speed),
        )

    def enable_base_control(self, enable):
        """
        Switch the control of the wheels (PID) off, or on again.

        When it is off, the PID does not see that it has no effect: it keeps
        adding up its error (the I of PID). So clear that before switching it on.
        """
        name = "/mirte_base_control/set_enabled"
        if enable:
            self.clear_pid()
        self.call_service(SetBool, name, SetBool.Request(data=enable))

    def clear_pid(self):
        """
        Make the PID controller of the wheels forget its added up error.

        Without this it keeps giving the motors some power after driving: too
        little to turn, but you hear it. The controller has no reset (switching
        it off and on does not help), but with a limit of 0 there is nothing left.
        """
        names = [
            f"gains.{joint}.{limit}"
            for joint in WHEEL_JOINTS
            for limit in ["i_clamp_max", "i_clamp_min"]
        ]
        limits = self.call_service(
            GetParameters,
            f"{PID_CONTROLLER}/get_parameters",
            GetParameters.Request(names=names),
        ).values
        try:
            self.set_pid([Parameter(name, value=0.0) for name in names])
            self.spin_until(lambda: False, 1)  # also until the wheels stand still
        finally:
            self.set_pid(
                [
                    Parameter(name, value=limit.double_value)
                    for name, limit in zip(names, limits)
                ]
            )

    def set_pid(self, parameters):
        answer = self.call_service(
            SetParameters,
            f"{PID_CONTROLLER}/set_parameters",
            SetParameters.Request(
                parameters=[parameter.to_parameter_msg() for parameter in parameters]
            ),
        )
        if not all(result.successful for result in answer.results):
            raise CheckFailed("the settings of the PID controller cannot be changed")

    def check_wheels(self):
        # Without the PID controller, which would work against the test
        if not self.run("wheel control off", self.enable_base_control, False):
            return
        try:
            for wheel in WHEELS:
                self.run(f"wheel {wheel}", self.check_wheel, wheel)
        finally:  # also after Ctrl+C
            enabled = self.run("wheel control on", self.enable_base_control, True)
        if enabled:
            self.run("driving", self.check_driving)

    def check_wheel(self, wheel):
        print(f"The {wheel} wheel should turn forward")
        topic = f"/io/encoder/{wheel}"
        ticks = []
        with self.listen(Encoder, topic, lambda msg: ticks.append(msg.value)):
            if not self.spin_until(lambda: ticks, 5):
                raise CheckFailed(f"no messages on {topic}")
            start = ticks[-1]
            end = time.monotonic() + 5
            try:
                while abs(ticks[-1] - start) < WHEEL_TICKS and time.monotonic() < end:
                    self.set_wheel_speed(wheel, WHEEL_SPEED)
                    self.spin_until(lambda: False, 0.1)
            finally:
                self.set_wheel_speed(wheel, 0)
            moved = ticks[-1] - start
        if abs(moved) < WHEEL_TICKS:
            raise CheckFailed(
                f"the motor does not turn, or its encoder does not count ({moved} "
                f"ticks, should be {WHEEL_TICKS})"
            )
        if moved < 0:
            raise CheckFailed(
                "the encoder counts backwards: if the wheel turned forward, invert "
                "the encoder in the config, otherwise the motor"
            )

    def check_driving(self):
        print(f"All wheels should turn forward ({DRIVE_SPEED} m/s)")
        positions = []
        publisher = self.create_publisher(Twist, "/mirte_base_controller/cmd_vel", 1)

        def distance():
            return math.dist(positions[0], positions[-1])

        def update(msg):
            position = msg.pose.pose.position
            positions.append((position.x, position.y))

        topic = "/mirte_base_controller/odom"
        try:
            with self.listen(Odometry, topic, update):
                if not self.spin_until(lambda: positions, 5):
                    raise CheckFailed(f"no messages on {topic}")
                if not self.spin_until(lambda: publisher.get_subscription_count(), 3):
                    raise CheckFailed("the base controller does not listen to cmd_vel")
                forward = Twist()
                forward.linear.x = DRIVE_SPEED
                start = time.monotonic()
                while (
                    distance() < DRIVE_DISTANCE
                    and time.monotonic() - start < DRIVE_TIME
                ):
                    publisher.publish(forward)
                    self.spin_until(lambda: False, 0.1)
                seconds = time.monotonic() - start
                print(f"The odometry measured {distance():.2f} m in {seconds:.1f} s")
                if distance() < DRIVE_DISTANCE:
                    raise CheckFailed(
                        f"the odometry measured {distance():.2f} m in {DRIVE_TIME} "
                        f"seconds, should be {DRIVE_DISTANCE} m"
                    )
        finally:
            for _ in range(5):  # stop, also after a problem or Ctrl+C
                publisher.publish(Twist())
                time.sleep(0.05)
            self.destroy_publisher(publisher)
            self.enable_base_control(False)  # silent motors, see clear_pid
            self.enable_base_control(True)

    # --- Arm

    def enable_arm_control(self, enable):
        """
        Switch the control of the arm off, or on again.

        When it is switched on, it moves the arm to its last target at full
        speed. So first (while it is still off) make the angles where the arm is
        now the target.
        """
        if enable:
            self.move_arm([self.servo_angle(servo) for servo in SERVOS], 1)
        for controller in ["mirte_arm_control", "mirte_gripper_control"]:
            self.call_service(
                SetBool, f"/{controller}/set_enabled", SetBool.Request(data=enable)
            )

    def lock_servos(self, lock):
        """Lock the servos of the arm where they are now, or make them loose."""
        for servo in SERVOS:
            angle = self.servo_angle(servo)
            self.call_service(
                SetBool,
                f"/io/servo/hiwonder/{servo}/set_enable",
                SetBool.Request(data=lock),
            )
            if lock:  # hold this angle, and not an earlier one
                self.send_servo(servo, angle, 0.5)

    def place_arm(self):
        """Let the user point the arm upwards by hand."""
        input("Hold the arm, as it becomes loose and can fall. Then press Enter: ")
        self.enable_arm_control(False)
        try:
            self.lock_servos(False)
            input("Point the arm straight up by hand, hold it there and press Enter: ")
        finally:  # also after Ctrl+C
            self.lock_servos(True)
            self.enable_arm_control(True)
        print("The arm is locked: you can let go")

    def servo_angle(self, servo):
        """Return the angle where the servo is now (rad)."""
        return self.wait_for_message(
            ServoPosition,
            f"/io/servo/hiwonder/{servo}/position",
            5,
            lambda msg: msg.raw != 0,  # 0: not measured
            "the servo does not measure its position",
        ).angle

    def send_servo(self, servo, angle, seconds):
        self.call_service(
            SetServoAngleWithTime,
            f"/io/servo/hiwonder/{servo}/set_angle_with_time",
            SetServoAngleWithTime.Request(angle=angle, time=seconds),
        )

    def move_servo(self, servo, angle):
        """Move a servo slowly, and check that it gets there."""
        seconds = max(abs(angle - self.servo_angle(servo)) / SERVO_SPEED, 0.5)
        self.send_servo(servo, angle, seconds)
        time.sleep(seconds + 0.3)
        measured = self.servo_angle(servo)
        if abs(measured - angle) > SERVO_ERROR:
            raise CheckFailed(
                f"the servo is at {measured:.2f} rad, should be {angle:.2f} rad"
            )

    def check_servo(self, servo):
        print(f"The {servo} servo should move a bit")
        for angle in [0.2, -0.1]:  # rad
            self.move_servo(servo, angle)

    def move_arm(self, angles, seconds):
        """Send the arm to these angles with the arm controller, and wait."""
        # The teleop uses another controller, which stays on when the teleop stops
        answer = self.call_service(
            SwitchController,
            "/controller_manager/switch_controller",
            SwitchController.Request(
                activate_controllers=["mirte_arm_controller"],
                deactivate_controllers=["mirte_arm_position_controller"],
                strictness=SwitchController.Request.BEST_EFFORT,
            ),
        )
        if not answer.ok:
            raise CheckFailed("mirte_arm_controller cannot be switched on")
        point = JointTrajectoryPoint(positions=angles)
        point.time_from_start.sec = seconds
        topic = "/mirte_arm_controller/joint_trajectory"
        publisher = self.create_publisher(JointTrajectory, topic, 1)
        try:
            if not self.spin_until(lambda: publisher.get_subscription_count(), 3):
                raise CheckFailed(f"nothing listens to {topic}")
            publisher.publish(
                JointTrajectory(
                    joint_names=[f"{servo}_joint" for servo in SERVOS], points=[point]
                )
            )
            time.sleep(seconds + 1)
        finally:
            self.destroy_publisher(publisher)

    def check_arm_trajectory(self):
        print("The arm should move slowly to its zero position (straight up)")
        farthest = max(abs(self.servo_angle(servo)) for servo in SERVOS)
        seconds = max(math.ceil(farthest / SERVO_SPEED), 3)
        self.move_arm([0.0] * len(SERVOS), seconds)
        for servo in SERVOS:
            angle = self.servo_angle(servo)
            if abs(angle) > SERVO_ERROR:
                raise CheckFailed(f"{servo} is at {angle:.2f} rad, should be 0 rad")

    def check_arm(self):
        # The servos can only be moved one by one when the controller is off
        if not self.run("arm control off", self.enable_arm_control, False):
            return
        try:
            for servo in SERVOS:
                self.run(f"servo {servo}", self.check_servo, servo)
        finally:  # also after Ctrl+C
            enabled = self.run("arm control on", self.enable_arm_control, True)
        if enabled:
            self.run("arm trajectory", self.check_arm_trajectory)

    # --- Sensors

    def check_sonar(self, sonar):
        topic = f"/io/distance/{sonar}"
        self.wait_for_message(Range, topic, 3)  # is it there at all?
        print(
            f"Move your hand towards and away from the {sonar} sonar "
            f"(5 to 50 cm), within {SONAR_TIME} seconds"
        )
        ranges = []

        def update(msg):
            if math.isfinite(msg.range):  # infinite: nothing in range
                ranges.append(msg.range)

        def changed():
            return ranges and max(ranges) - min(ranges) >= SONAR_CHANGE

        with self.listen(Range, topic, update):
            if self.spin_until(changed, SONAR_TIME):
                return
        if not ranges:
            raise CheckFailed("it sends messages, but saw nothing in range")
        raise CheckFailed(
            f"the distance did not change enough ({min(ranges):.2f} to "
            f"{max(ranges):.2f} m)"
        )

    def check_oled(self):
        for text in ["Hello World", "Hello World 2"]:
            print(f"The OLED should show: {text}")
            answer = self.call_service(
                SetOLEDText, "/io/oled/oled/set_text", SetOLEDText.Request(text=text)
            )
            if not answer.status:
                raise CheckFailed("the OLED does not show the text")
            time.sleep(2)

    def check_battery(self):
        battery = self.wait_for_message(
            BatteryState,
            "/io/power/power_watcher",
            5,
            lambda msg: math.isfinite(msg.voltage) and math.isfinite(msg.current),
            "it sends messages, but without a voltage and current",
        )
        print(f"{battery.voltage:.2f} V, {battery.current:.2f} A")
        if not 10 <= battery.voltage <= 15:
            raise CheckFailed(f"{battery.voltage:.2f} V, should be 10 to 15 V")
        if not 0.1 <= battery.current <= 10:
            raise CheckFailed(f"{battery.current:.2f} A, should be 0.1 to 10 A")

    def check_camera(self):
        self.wait_for_message(PointCloud2, "/camera/depth/points", 10)

    def check_lidar(self):
        # The first message can take about 5 seconds
        self.wait_for_message(LaserScan, "/scan", 15)

    def check_imu(self):
        values = set()

        def changes(msg):
            acceleration = msg.linear_acceleration
            value = (acceleration.x, acceleration.y, acceleration.z)
            if value != (0, 0, 0):  # all 0: the sensor is not connected
                values.add(value)
            return len(values) > 1  # real measurements always change a bit

        self.wait_for_message(
            Imu,
            "/io/imu/movement/data",
            5,
            changes,
            "it sends messages, but the values are 0 or do not change",
        )

    # --- All checks

    def check_all(self):
        self.run("placing the arm", self.place_arm)
        self.check_wheels()
        for sonar in SONARS:
            self.run(f"sonar {sonar}", self.check_sonar, sonar)
        self.run("OLED", self.check_oled)
        self.run("battery", self.check_battery)
        self.check_arm()
        self.run("depth camera", self.check_camera)
        self.run("lidar", self.check_lidar)
        self.run("IMU", self.check_imu)

    def print_results(self):
        print("\n=== Results")
        for part, ok, problem in self.results:
            print(f"{part:<22} {'OK' if ok else 'FAILED  ' + problem}")
        failed = sum(not ok for _, ok, _ in self.results)
        print(f"\n{len(self.results) - failed} OK, {failed} failed")
        print(f"MAC address: {mac_address()}")


def mac_address():
    """Return the MAC address of the WiFi."""
    try:
        with open("/sys/class/net/wlan0/address") as file:
            return file.read().strip()
    except OSError:
        return "no WiFi found"


def confirm_stand():
    print("The wheels will turn and the arm will move.")
    print("Put the robot on a stand (wheels in the air), with space for the arm.")
    try:
        input("Press Enter to start, or Ctrl+C to stop: ")
    except EOFError:  # not started from a terminal: nobody can confirm
        print("\nStart this from a terminal")
        sys.exit(1)


def main(args=None):
    # Ctrl+C is handled here and not by ROS, so the wheels can still be stopped
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = HWCheck()
    exit_code = 1
    try:
        confirm_stand()
        node.check_all()
        if all(ok for _, ok, _ in node.results):
            exit_code = 0
        node.print_results()
    except KeyboardInterrupt:
        print("\nStopped")
        if node.results:
            node.print_results()
        exit_code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
