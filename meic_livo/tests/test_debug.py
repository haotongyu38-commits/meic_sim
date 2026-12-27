from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from PIL import ImageColor
import yaml

from meic_livo.debug_render import GREEN, SIZE, MapSpec, map_pixels, render_dashboard


SHARE = Path(__file__).resolve().parents[1] / "ros/meic_livo"


class RendererTests(unittest.TestCase):
    def test_composite_preserves_visible_color_below_uncolored_geometry(self):
        cells = np.zeros((2, 4, 5, 7), dtype=np.uint8)
        cells[0, 0, 0] = [215, 25, 15, 255, 255, 255, 255]
        cells[1, 0, 0, 3] = 255
        cells[1, 1, 1] = [0, 0, 0, 255, 255, 255, 255]

        combined, occupied, colored = map_pixels(cells, -1)
        np.testing.assert_array_equal(combined[-1, 0], (215, 25, 15))
        np.testing.assert_array_equal(combined[-2, 1], (0, 0, 0))
        upper, _, _ = map_pixels(cells, 1)
        np.testing.assert_array_equal(upper[-1, 0], (89, 110, 132))
        self.assertEqual((occupied, colored), (2, 2))

    def test_render_renders_map_and_both_live_camera_slots(self):
        spec = MapSpec(-5, -4, 0.05, (0.04, 0.2, 0.35))
        self.assertEqual(spec.point(-5, -4, 160, 200, (0, 0, 100, 80)), (0, 80))
        self.assertEqual(spec.point(0, 0, 160, 200, (0, 0, 100, 80)), (50, 40))
        cells = np.zeros((2, 160, 200, 7), dtype=np.uint8)
        cells[0, 75:85, 95:105] = [210, 60, 22, 255, 255, 255, 255]
        raw = np.full((100, 160, 3), (5, 22, 220), dtype=np.uint8)
        projection = np.full((100, 160, 3), (240, 136, 13), dtype=np.uint8)
        dashboard = render_dashboard(
            raw, projection, cells, spec, 0, (1.0, 0.0, 0.25), {"tower_a": (2, 2, 0)},
            [("RGB", "LIVE", GREEN)], "inspect:tower_a", "start_a", True, "Ready",
        )
        self.assertEqual(dashboard.size, SIZE)
        self.assertEqual(dashboard.getpixel((280, 245)), (5, 22, 220))
        self.assertEqual(dashboard.getpixel((280, 570)), (240, 136, 13))
        self.assertEqual(dashboard.getpixel((953, 421)), (210, 60, 22))
        self.assertEqual(dashboard.getpixel((0, 0)), ImageColor.getrgb("#0c1421"))


class LaunchAssemblyTests(unittest.TestCase):
    @staticmethod
    def load_launch(filename="debug.launch.py"):
        def holder(action):
            return lambda *args, **kwargs: SimpleNamespace(action=action, positional=args, **kwargs)

        config = lambda key: SimpleNamespace(perform=lambda context: context[key])
        stubs = {
            "ament_index_python.packages": {"get_package_share_directory": lambda name: (
                str(SHARE) if name == "meic_livo" else "/drivers/realsense2_camera")},
            "launch": {"LaunchDescription": list},
            "launch.actions": {action: holder(action) for action in (
                "DeclareLaunchArgument", "IncludeLaunchDescription", "LogInfo", "OpaqueFunction")},
            "launch.launch_description_sources": {"PythonLaunchDescriptionSource": str},
            "launch.substitutions": {"LaunchConfiguration": config},
            "launch_ros.actions": {"Node": holder("Node")},
            "launch_ros.parameter_descriptions": {"ParameterValue": lambda value, **_: value},
        }
        modules = {}
        for name, fields in stubs.items():
            modules[name] = ModuleType(name)
            vars(modules[name]).update(fields)
        spec = spec_from_file_location("meic_debug_launch_test", SHARE / "launch" / filename)
        module = module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(module)
        return module

    def setUp(self):
        self.launch = self.load_launch()
        declared = self.launch.generate_launch_description()
        self.args = {a.positional[0]: a.default_value for a in declared if a.action == "DeclareLaunchArgument"}

    def test_single_launch_opens_d455_rviz_and_viewer_without_actuation(self):
        actions = self.launch.assemble({**self.args, "camera_serial": "00123"}, SHARE)
        app, camera, rviz, viewer = actions
        self.assertEqual(dict(app.launch_arguments)["execute"], "false")
        self.assertEqual(dict(app.launch_arguments)["serial"], "false")
        self.assertEqual(dict(camera.launch_arguments)["serial_no"], "_00123")
        self.assertEqual(dict(camera.launch_arguments)["align_depth.enable"], "true")
        self.assertEqual(dict(camera.launch_arguments)["rgb_camera.color_profile"], "640x480x30")
        self.assertEqual(dict(camera.launch_arguments)["depth_module.depth_profile"], "640x480x30")
        self.assertEqual(viewer.parameters[0]["viewer_hz"], 30.0)
        self.assertEqual((rviz.executable, viewer.executable), ("rviz2", "debug_view"))
        with (SHARE / "rviz/debug.rviz").open() as handle:
            config = yaml.safe_load(handle)
        pointcloud = next(display for display in config["Visualization Manager"]["Displays"]
                          if display["Class"] == "rviz_default_plugins/PointCloud2")
        self.assertEqual(rviz.remappings, [(pointcloud["Topic"]["Value"], "/cloud_registered")])

    def test_reuse_camera_and_custom_topics_and_bag_clock(self):
        with TemporaryDirectory() as root:
            params = Path(root) / "local.yaml"
            params.write_text('mapper:\n  ros__parameters:\n    cloud_topic: /meic/cloud_unfiltered\n'
                              '    map_frame: field\n    rgb_topic: /other/color/image_raw\n')
            args = {**self.args, "params": str(params), "use_sim_time": "true"}
            actions = self.launch.assemble(args, SHARE)
        app, rviz, viewer = actions
        self.assertEqual(dict(app.launch_arguments)["use_sim_time"], "true")
        self.assertEqual(rviz.arguments[-1], "field")
        self.assertEqual(rviz.remappings, [("/meic_debug/cloud", "/meic/cloud_unfiltered")])
        self.assertEqual(viewer.parameters[0]["rgb_topic"], "/other/color/image_raw")

    def test_demo_uses_odometry_when_manual_field_calibration_is_enabled(self):
        args = {**self.args, "demo": "true", "manual_tf": "true", "dataset_dir": "/tmp/session"}
        _, demo, _, viewer = self.launch.assemble(args, SHARE)
        self.assertEqual(demo.executable, "demo_inputs")
        self.assertEqual(demo.parameters[0]["world_frame"], "camera_init")
        self.assertTrue(viewer.parameters[0]["allow_calibration"])
        self.assertTrue(viewer.parameters[0]["allow_capture"])


    def test_ramp_start_is_passive_and_hardware_gated(self):
        launch = self.load_launch("ramp.launch.py")
        args = {a.positional[0]: a.default_value for a in launch.generate_launch_description()
                if a.action == "DeclareLaunchArgument"}
        passive, rviz = launch.assemble(args, SHARE)
        self.assertEqual((passive.executable, rviz.executable), ("ramp", "rviz2"))
        self.assertEqual(rviz.remappings[0][1], "/cloud_registered")
        for invalid in ({"execute": "true"}, {"direction": "down"},
                        {"execute": "true", "use_sim_time": "true"}):
            with self.assertRaises(ValueError):
                launch.assemble({**args, **invalid}, SHARE)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "survey.yaml"
            cfg = yaml.safe_load(Path(args["route"]).read_text())
            cfg.update(surveyed=True, brake_verified=True)
            path.write_text(yaml.safe_dump(cfg))
            actions = launch.assemble({**args, "route": str(path), "execute": "true",
                                       "rviz": "false", "profile": "training", "direction": "down"}, SHARE)
            self.assertEqual([a.executable for a in actions], ["ramp_uart"])
            self.assertEqual(actions[0].parameters[-1]["command_timeout_s"], .08)

    def test_route_launch_only_opens_hardware_after_checks(self):
        for name in ("stairs", "traverse"):
            launch = self.load_launch(name+".launch.py")
            args = {a.positional[0]: a.default_value for a in launch.generate_launch_description()
                    if a.action == "DeclareLaunchArgument"}
            node, rviz = launch.assemble(args, SHARE)
            self.assertEqual((node.executable, rviz.executable), (name, "rviz2"))
            for sim in ("true", "false"):
                with self.assertRaises(ValueError):
                    launch.assemble(dict(args, execute="true", use_sim_time=sim), SHARE)
