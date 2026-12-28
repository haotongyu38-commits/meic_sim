"""Launch from source using ros2 launch ./scripts/br_live.launch.py."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)
    args = [sys.executable, str(Path(__file__).resolve().with_name("live_br.py"))]
    for key in ("direction","seed","offset","yaw"):
        args += ["--"+key,get(key)]
    if get("block")=="true":
        args.append("--block")
    if get("judge")=="true":
        args.append("--judge")
    return [ExecuteProcess(cmd=args,output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("direction",default_value="up",choices=["up","down"]),
        DeclareLaunchArgument("block",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("judge",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("seed",default_value="7"),
        DeclareLaunchArgument("offset",default_value="0"),
        DeclareLaunchArgument("yaw",default_value="0"),
        OpaqueFunction(function=start),
    ])
