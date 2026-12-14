from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import subprocess
import re


def generate_launch_description():
    video_regex = re.compile(r"video\d+")
    video_devices = [
        device
        for device in Path("/dev").glob("video*")
        if video_regex.match(device.name)
        and (Path("/sys/class/video4linux") / device.name / "name").read_text().strip()
        != "cedrus"
    ]
    if len(video_devices) < 1:
        return LaunchDescription()
    video_device = video_devices[0]
    nodes = [
        DeclareLaunchArgument(
            "video_device",
            default_value=TextSubstitution(text=str(video_device)),
            description="The Linux video device of the camera",
            choices=list(str(device) for device in Path("/dev").glob("video*")),
        ),
        Node(
            package="web_video_server",
            executable="web_video_server",
            name="web_video_server",
            parameters=[
                {
                    # raw: theora only works for the first viewer (later viewers miss
                    # its header packets and get no image).
                    "default_transport": "raw",
                    "port": 8181,
                    "default_stream_type": "ros_compressed",
                    # IPv4: nginx proxies it on /ros-video/ to 127.0.0.1
                    "address": "127.0.0.1",
                }
            ],
        ),
    ]
    for device in video_devices:
        cmd = f'v4l2-ctl --device={device} --all | grep "Format Video Capture"'
        out = subprocess.run(
            ["bash", "-c", cmd],
            check=False,
            capture_output=True,
        )
        if out.returncode != 0:
            continue
        print(device, out.stdout.decode())
        device_name = device.name
        nodes.append(
            Node(
                package="usb_cam",
                executable="usb_cam_node_exe",
                name=device_name,
                namespace=device_name,
                # The camera sometimes does not deliver a frame in time when it
                # restarts (lazy publishing) and the node exits: start it again.
                respawn=True,
                respawn_delay=2.0,
                parameters=[
                    {
                        "pixel_format": "yuyv2rgb",
                        "video_device": str(device),
                        "image_width": 320,
                        "image_height": 240,
                        "framerate": 10.0,
                    }
                ],
            )
        )
    return LaunchDescription(nodes)
