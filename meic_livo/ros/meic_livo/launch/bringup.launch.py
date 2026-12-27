from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory("meic_livo")) / "config"
    defaults = {
        "params": str(config / "meic.yaml"),
        "field": str(config / "field.example.yaml"),
        "dataset_dir": "",
        "model": "",
        "serial": "false",
        "manual_tf": "false",
        "execute": "false",
        "use_sim_time": "false",
    }
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    def node(name, options=None, condition=None):
        return Node(
            package="meic_livo", executable=name, name=name, output="screen",
            parameters=[LaunchConfiguration("params"), {"use_sim_time": sim_time, **(options or {})}],
            condition=condition,
        )

    field = {"field": ParameterValue(LaunchConfiguration("field"), value_type=str)}
    return LaunchDescription(args + [
        node("mapper"),
        node("manual_tf", field, condition=IfCondition(LaunchConfiguration("manual_tf"))),
        node("capture", {**field, "dataset_dir": ParameterValue(
            LaunchConfiguration("dataset_dir"), value_type=str)}),
        node("autonomy", {
            **field, "model": ParameterValue(LaunchConfiguration("model"), value_type=str),
            "execute": ParameterValue(LaunchConfiguration("execute"), value_type=bool),
        }),
        node("uart", condition=IfCondition(LaunchConfiguration("serial"))),
    ])
