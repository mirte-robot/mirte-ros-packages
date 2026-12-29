# Mirte teleop

Sample teleoperation launch and scripts for MIRTE pioneer and master.


## Teleop Key:
This is an ugly hack to get input from the user, the launch file doesn't actually launch. Don't include this one in other launch files!


# Arm teleop

The arm script sends the joint angles to ros2_control, to the position controller `mirte_arm_position_controller` (a JointGroupPositionController, see `mirte_bringup/config/control/mirte_master_arm_control.yaml`). It switches that controller on (and `mirte_arm_controller` off) as soon as the stick is used, and starts from where the arm is. MoveIt switches back to `mirte_arm_controller` by itself when it executes a plan, so MoveIt and the joystick can be used one after the other. The gripper goes through the gripper action (`/mirte_gripper_controller/gripper_cmd`), like MoveIt.

## Teleop joy mm arm:
Default settings are for an PS4 controller directly connected to the robot.
Change includes to use xbox controller (probably)
- drive:
  - left stick for forward and rotate
  - arrow buttons for move left right
  - need to hold L1 for it to move (LB on the 8BitDo).
- Arm:
  - right stick to move the arm. 
  - Rotation is left-right
  - Up down moves shoulder and elbow together through a few fixed poses (see `calc_targets` in the script). The wrist follows, so the gripper stays horizontal (parameter `gripper_tilt`). Releasing the stick brings the arm back to its rest pose.
  - The stick sets a pose, not a speed. The arm moves smoothly towards it (20 % of the remaining distance every 0.1 s, parameter `filter_alpha`).
  - Open gripper with X, close with O (PS4). With the 8BitDo launch file RB opens and closes it (one button, `joy_toggle_gripper`).

## Teleop joy ps4:
PS4 controller works differently internally (/dev/jsX) than before, so joy-linux is required to read those inputs.
Uses L1 (left button) as enable for cmd_vel.


## Mirte master arm script:
Controls the arm as described above (mm arm). Parameters (eg. `gripper_open` / `gripper_close`) are set in the launch files, see `teleop_joy_mm_arm_8b.launch.py`.

## 8BitDo Ultimate 2C
The button and axis numbers of this controller differ between Bluetooth and USB (another driver), so they are in a yaml file per connection: `config/8bitdo_bluetooth.yaml` and `config/8bitdo_usb.yaml`. Choose with the launch argument `connection` (default `bluetooth`):
```bash
ros2 launch mirte_teleop teleop_joy_mm_arm_8b.launch.py                  # Bluetooth
ros2 launch mirte_teleop teleop_joy_mm_arm_8b.launch.py connection:=usb
```
Hold LB to drive, right stick for the arm, RB opens and closes the gripper. For another controller, copy one of the yaml files and change the numbers (`ros2 topic echo /joy` shows which button is which).



# Connecting bluetooth controller directly to robot
Make sure that bluez, teleop-twist-joy, joy and joy-linux are installed on the robot:
```bash
sudo apt install bluez bluetooth ros-humble-teleop-twist-joy ros-humble-joy ros-humble-joy-linux
```

Connect bluetooth controller:
```bash
sudo bluetoothctl
        scan on
        # hold and press share and PS button till fast blink
        # find MAC of controller:
        devices
        pair <MAC>
        connect <MAC>
        trust <MAC>
        exit
```
The controller should now have a blue bar and there should be a `/dev/input/js0` file.


Sometimes you'll need to restart the bluetooth service after it to auto-connect and show up as `/dev/input/jsX`

```bash
sudo systemctl restart bluetooth.service
```

## Kernel issue
If after a reboot the `/dev/input/jsX` file doesn't appear, then it might be that the kernel is missing the driver for it. (Known issue)

```bash
sudo apt-mark unhold "*" # normally we don't want to upgrade kernel packages
sudo apt update
sudo apt upgrade -y # will update kernel packages
sudo reboot
```

After rebooting and pressing the Playstation button, it now should appear.


## Autostart on boot
Add 
```python
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        [
                            PathJoinSubstitution(
                                [
                                    FindPackageShare("mirte_teleop"),
                                    "launch",
                                    "teleop_joy_mm_arm.launch.py",
                                ]
                            )
                        ]
                    )
                )
```
to `src/mirte-ros-packages/mirte_bringup/launch/minimal_master.launch.py`, line 300.
