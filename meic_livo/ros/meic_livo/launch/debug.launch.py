from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def settings(path, node):
    with open(path, encoding="utf-8") as file:
        config = yaml.safe_load(file) or {}
    return {
        **config.get("/**", {}).get("ros__parameters", {}),
        **config.get(node, {}).get("ros__parameters", {}),
        **config.get(f"/{node}", {}).get("ros__parameters", {}),
    }


def assemble(context, share):
    def get(key):
        return LaunchConfiguration(key).perform(context)

    def flag(key):
        return get(key).lower() == "true"

    params, field = get("params"), get("field")
    mapper = {
        **settings(share / "config/meic.yaml", "mapper"),
        **settings(params, "mapper"),
    }
    use_sim_time, demo = flag("use_sim_time"), flag("demo")
    if demo and use_sim_time:
        raise ValueError("Use demo:=true with wall-clock time, or use bag replay with demo:=false")

    launch_args = {
        "params": params, "field": field, "dataset_dir": get("dataset_dir"), "model": get("model"),
        "serial": "false", "execute": "false", "manual_tf": get("manual_tf"),
        "use_sim_time": get("use_sim_time"),
    }
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/bringup.launch.py")),
        launch_arguments=launch_args.items(),
    )]
    camera_root = "/camera/front"
    expected_rgb = f"{camera_root}/color/image_raw"
    expected_info = f"{camera_root}/color/camera_info"
    expected_depth = f"{camera_root}/aligned_depth_to_color/image_raw"

    if demo:
        manual = {
            **settings(share / "config/meic.yaml", "manual_tf"),
            **settings(params, "manual_tf"),
        }
        world = manual["odom_frame"] if flag("manual_tf") else mapper["map_frame"]
        demo_remaps = [(source, mapper[key]) for source, key in (
            ("/cloud_registered", "cloud_topic"), (expected_rgb, "rgb_topic"),
            (expected_info, "camera_info_topic"), (expected_depth, "depth_topic"),
        ) if mapper[key] and mapper[key] != source]
        actions.append(Node(package="meic_livo", executable="demo_inputs", name="demo_inputs",
                            remappings=demo_remaps,
                            parameters=[{"world_frame": world, "base_frame": mapper["base_frame"]}]))
    elif flag("start_camera") and not use_sim_time:
        driver = Path(get_package_share_directory("realsense2_camera")) / "launch/rs_launch.py"
        camera = {
            "camera_namespace": "camera", "camera_name": "front", "device_type": "D455",
            "enable_color": "true", "enable_depth": "true", "enable_sync": "true",
            "align_depth.enable": "true",
            "rgb_camera.color_profile": get("rgb_profile"),
            "depth_module.depth_profile": get("depth_profile"),
        }
        serial = get("camera_serial")
        if serial:
            if not re.fullmatch(r"_?[0-9]+", serial):
                raise ValueError("camera_serial must be the D455 numeric serial number")
            camera["serial_no"] = "_" + serial.lstrip("_")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)), launch_arguments=camera.items(),
        ))
        if (mapper["rgb_topic"], mapper["camera_info_topic"], mapper["depth_topic"]) != (
                expected_rgb, expected_info, expected_depth):
            actions.append(LogInfo(msg="D455 publishes /camera/front/*. Match mapper topics to the driver, "
                                        "or pass start_camera:=false to reuse your camera node."))

    if flag("rviz"):
        actions.append(Node(
            package="rviz2", executable="rviz2", name="meic_rviz", output="screen",
            arguments=["-d", get("rviz_config"), "-f", mapper["map_frame"]],
            parameters=[{"use_sim_time": use_sim_time}],
            remappings=[("/meic_debug/cloud", mapper["cloud_topic"])],
        ))
    if flag("viewer"):
        actions.append(Node(
            package="meic_livo", executable="debug_view", name="debug_view", output="screen",
            parameters=[{
                "field": ParameterValue(field, value_type=str),
                "use_sim_time": use_sim_time,
                "rgb_topic": ParameterValue(mapper["rgb_topic"], value_type=str),
                "map_frame": ParameterValue(mapper["map_frame"], value_type=str),
                "x_min": float(mapper["x_min"]), "y_min": float(mapper["y_min"]),
                "resolution": float(mapper["resolution"]),
                "z_edges": [float(z) for z in mapper["z_edges"]],
                "viewer_hz": float(get("viewer_hz")),
                "allow_capture": bool(get("dataset_dir")),
                "allow_calibration": flag("manual_tf") and not use_sim_time,
            }],
        ))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("meic_livo"))
    defaults = {
        "params": (str(share / "config/meic.yaml"), "ROS parameter file"),
        "field": (str(share / "config/field.example.yaml"), "Field waypoints and manual TF anchors"),
        "dataset_dir": ("", "Dataset session; enables the viewer's Capture button"),
        "model": ("", "Optional policy model for decision preview"),
        "start_camera": ("true", "Launch the local front D455"),
        "camera_serial": ("", "Optional D455 serial number"),
        "rgb_profile": ("640x480x30", "D455 RGB width x height x FPS"),
        "depth_profile": ("640x480x30", "D455 depth width x height x FPS"),
        "viewer_hz": ("30.0", "Debug dashboard refresh target in Hz"),
        "manual_tf": ("false", "Enable manual start-pose calibration"),
        "rviz": ("true", "Open RViz2"),
        "viewer": ("true", "Open the debug dashboard"),
        "rviz_config": (str(share / "rviz/debug.rviz"), "RViz2 preset"),
        "demo": ("false", "Use synthetic RGB-D, point cloud, TF and BR state"),
        "use_sim_time": ("false", "Use rosbag /clock; local D455 is skipped"),
    }
    args = [DeclareLaunchArgument(key, default_value=value, description=description,
                                  choices=["true", "false"] if value in ("true", "false") else None)
            for key, (value, description) in defaults.items()]
    return LaunchDescription(args + [OpaqueFunction(function=assemble, args=[share])])
