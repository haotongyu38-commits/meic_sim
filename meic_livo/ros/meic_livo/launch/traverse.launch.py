"""YAML terrain mission. Dry runs have no hardware connection or velocity topic."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from meic_livo.routes import load_plan


def assemble(context, share):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    live = get("execute") == "true"
    sim = get("use_sim_time") == "true"
    if live and sim:
        raise ValueError("Real traverse execution cannot use simulation time")
    route = load_plan(get("route"), live=live).choices[0][0].route
    options = {key: ParameterValue(get(key), value_type=str) for key in ("route",)}
    options["use_sim_time"] = sim
    params = []
    if live:
        params.append(get("params"))
        options.update(command_timeout_s=.08, link_timeout_s=.15)
    nodes = [Node(package="meic_livo", executable="traverse_uart" if live else "traverse", output="screen",
                  parameters=[*params, options])]
    if get("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", name="traverse_rviz", output="screen",
                          arguments=["-d", str(share / "rviz/debug.rviz"), "-f", route.frame],
                          parameters=[{"use_sim_time": sim}],
                          remappings=[("/meic_debug/cloud", route.cloud_topic)]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("meic_livo"))
    args = [
        DeclareLaunchArgument("params", default_value=str(share / "config/meic.yaml")),
        DeclareLaunchArgument("route", default_value=str(share / "config/routes.example.yaml")),
        DeclareLaunchArgument("execute", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=assemble, args=[share])])
