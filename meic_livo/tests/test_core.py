from array import array
from pathlib import Path
from types import SimpleNamespace
import argparse
import json
import math
import os
import select
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
from meic_livo.calibration import field_transform, stable_pose
from meic_livo.dataset import train
from meic_livo.grid import Grid, cloud_xyz, visible_points
from meic_livo.policy import Field, FORMAT, Model, features, probabilities
from meic_livo.protocol import (STATUS, Decoder, READY, HOLDING, encode, Drive, Flag,
                                CommandDecoder, Link, BRAKE_OK, REQUEST, EXECUTE, SUCCEEDED)


ROOT = Path(__file__).resolve().parents[1]


class ProtocolTests(unittest.TestCase):
    def test_control_wire_vector(self):
        packet = Drive(.12, -.03, Flag.DRIVE).wire(42)
        self.assertEqual(packet, bytes.fromhex(
            "4D 45 49 43 02 01 0A 00 2A 00 00 00 00 00 78 00 E2 FF 01 11 CA 35"))
        self.assertEqual(len(packet), 22)
        self.assertEqual(encode(STATUS, 7, 57, 1, 12345, 150, 2, 42, 0), bytes.fromhex(
            "4d 45 49 43 02 81 0f 00 07 00 39 01 39 30 00 00 96 00 00 00 02 2a 00 00 00 22 ab"))

    def test_command_stream_crc_semantics_replay_and_wrap(self):
        d = CommandDecoder()
        a, b = Drive().wire(65535), Drive(.075, 0., Flag.LEDGE).wire(0, 9, True)
        invalid = bytearray(b)
        invalid[-1] ^= 1
        self.assertFalse(d.feed(b'123MEI'))
        frames = d.feed(a[3:] + invalid + a + b + a)
        self.assertEqual([f.seq for f in frames], [65535, 0])
        self.assertEqual(frames[1].drive, Drive(.075, 0., Flag.LEDGE))
        self.assertTrue(frames[1].bits & EXECUTE)
        self.assertFalse(d.feed(encode(1, 1, 0, 5, 0, 0, 2)))
        self.assertFalse(d.feed(encode(1, 2, 8, 10, 0, 2, 53)))
        self.assertFalse(d.feed(encode(1, 3, 9, 0, 0, 255, 1)))
        with self.assertRaises(ValueError):
            Drive(.01,0,Flag.LEDGE).wire(1,9)

    def test_ack_and_transaction_guards(self):
        link = Link(.15)
        cmd = CommandDecoder()
        request = Drive(flag=Flag.STAIRS)
        a = cmd.feed(link.issue(request, 5.))[0]
        self.assertTrue(a.task and a.bits & REQUEST)
        def report(ack, status, task):
            return (57, status, task, 100, 2, ack, 0)
        self.assertIsNone(link.accept(1, report(a.seq, 1, a.task), 5.16))
        self.assertIsNone(link.accept(1, report((a.seq+1)&65535, 1, a.task), 5.01))
        with self.assertRaises(ValueError):
            link.accept(1, report(a.seq, 1, a.task^123), 5.01)
        with self.assertRaises(ValueError):
            link.accept(1, report(a.seq, 2, a.task), 5.01)
        self.assertTrue(link.accept(65535, report(a.seq, 1, a.task), 5.02))
        self.assertIsNone(link.accept(0, report(a.seq, 1, a.task), 5.03))
        b = cmd.feed(link.issue(Drive(.1,0,Flag.STAIRS), 5.04))[0]
        self.assertEqual(b.task, a.task)
        self.assertTrue(b.bits & EXECUTE)
        self.assertTrue(link.accept(0, report(b.seq, 2, a.task), 5.05))
        link.issue(Drive(), 5.06)
        self.assertIsNone(link.accept(1, report(b.seq, 2, a.task), 5.07))

    def test_fragmented_header_corrupt_frame_and_back_to_back_frame(self):
        values = (57, 1, 33, 150, 2, 12, 0)
        valid = encode(STATUS, 9, *values)
        damaged = bytearray(valid)
        damaged[-1] ^= 1
        decoder = Decoder()
        self.assertEqual(decoder.feed(b"noiseME"), [])
        self.assertEqual(decoder.feed(b"I"), [])
        payload = b"C" + valid[4:] + damaged + valid + valid
        output = []
        for value in payload:
            output += decoder.feed(bytes([value]))
        self.assertEqual(output, [(STATUS, 9, values)] * 3)
        self.assertGreaterEqual(decoder.errors, 1)

    @unittest.skipUnless(os.name == "posix", "PTY requires POSIX")
    def test_mock_mcu_over_pty(self):
        proc = subprocess.Popen([sys.executable, str(ROOT / "scripts/mock_mcu.py")],
                                stdout=subprocess.PIPE)
        try:
            self.assertTrue(select.select([proc.stdout], [], [], 3.0)[0])
            port = proc.stdout.readline().decode().strip()
            fd = os.open(port, os.O_RDWR | os.O_NONBLOCK)
            try:
                decoder, link = Decoder(), Link(.15)
                end = time.monotonic() + 2
                drive = Drive()
                while time.monotonic() < end:
                    os.write(fd, link.issue(drive, time.monotonic(), 99))
                    if select.select([fd], [], [], .02)[0]:
                        for _, seq, result in decoder.feed(os.read(fd, 256)):
                            r = link.accept(seq, result, time.monotonic())
                            self.assertTrue(r.bits & READY and r.bits & BRAKE_OK)
                            drive = Drive(flag=Flag.ACQUIRE)
                            if r.status == SUCCEEDED:
                                self.assertEqual((r.task, r.echo), (99, Flag.ACQUIRE))
                                self.assertTrue(r.bits & HOLDING and link.running)
                                return
                self.fail("Mock MCU did not report a successful task and held-object bit")
            finally:
                os.close(fd)
        finally:
            proc.terminate()
            proc.communicate(timeout=3)


class MappingTests(unittest.TestCase):
    def test_binary_cloud_endianness_and_padded_rows(self):
        rows = bytearray(56)
        for i, xyz in enumerate([(1, 2, 3), (4, 5, 6), (7, 8, 9), (10, 11, 12)]):
            offset = i // 2 * 28 + i % 2 * 12
            rows[offset:offset + 12] = np.asarray(xyz, dtype=">f4").tobytes()
        msg = SimpleNamespace(
            data=array("B", rows), height=2, width=2, is_bigendian=True, row_step=28,
            point_step=12, fields=[SimpleNamespace(name=name, datatype=7, count=1, offset=i * 4)
                                   for i, name in enumerate("xyz")])
        np.testing.assert_array_equal(cloud_xyz(msg, 4), np.arange(1, 13).reshape(4, 3))

    def test_color_and_geometry_expire_independently(self):
        grid = Grid(-1, -1, 30, 30, 0.1, [0.0, 0.35, 0.70], 8, 4)
        inside, cells = grid.cells_for(np.asarray([[0.03, 0.02, 0.11], [0.03, 0.02, 0.55]]))
        self.assertTrue(inside.all())
        grid.hit(cells, 10)
        grid.paint(cells, np.array([[255, 0, 0], [0, 0, 255]]), 10)
        result = grid.render(11).reshape(-1, 7)[cells]
        np.testing.assert_array_equal(result[:, :3], [[255, 0, 0], [0, 0, 255]])
        grid.hit(cells, 14)
        result = grid.render(15).reshape(-1, 7)[cells]
        np.testing.assert_array_equal(result[:, 3:5], [[255, 0], [255, 0]])
        self.assertFalse(grid.render(23).any())

    def test_lidar_reobservation_does_not_inherit_color_from_expired_geometry(self):
        grid = Grid(0, 0, 8, 8, 0.1, [0.0, 0.2], 2, 8)
        _, cells = grid.cells_for(np.array([[0.02, 0.02, 0.1]]))
        grid.hit(cells, 10)
        grid.paint(cells, np.array([[200, 20, 30]]), 10)
        grid.hit(cells, 13)
        np.testing.assert_array_equal(grid.render(13).reshape(-1, 7)[cells, 3:5], [[255, 0]])

    def test_outside_grid_return_can_occlude_a_target_pixel(self):
        pixel = np.array([1, 1, 2])
        depth = np.array([2., 0.4, 3.])
        np.testing.assert_array_equal(visible_points(pixel, pixel, depth, (4, 4), 0.12),
                                      [False, True, True])

    def test_depth_clears_only_visible_old_hit(self):
        grid = Grid(0, 0, 8, 8, 0.1, [0.0, 0.2], 8, 4)
        _, cells = grid.cells_for(np.array([[0.02, 0.02, 0.1], [0.13, 0.02, 0.1]]))
        grid.hit(cells, 10)
        def project(points):
            i = np.arange(len(points))
            return i, i, np.zeros_like(i), np.array([1., 1.])
        grid.clear_visible(11, project, lambda u, v: np.array([1.8, 0.5]), 0.12)
        np.testing.assert_array_equal(grid.render(11).reshape(-1, 7)[cells, 3], [0, 255])


class CalibrationTests(unittest.TestCase):
    def test_offset_maps_odom_pose_to_selected_field_anchor(self):
        odom_pose = (1.0, 2.0, 0.5, -math.pi / 2)
        anchor = (4.0, -1.0, 0.3, 0.0)
        np.testing.assert_allclose(field_transform(anchor, odom_pose),
                                   (6.0, -2.0, -0.2, math.pi / 2), atol=1e-12)

    def test_stability_rejects_gaps_motion_and_stale_odom(self):
        pose = (1.0, 2.0, 0.5, -math.pi + 0.01)
        still = [(4.2, (*pose[:3], math.pi - 0.01)), (4.45, pose),
                 (4.7, pose), (4.95, pose)]
        limits = (0.6, 0.3, 0.025, 0.05)
        self.assertEqual(stable_pose(still, 5.0, *limits), pose)
        self.assertIsNone(stable_pose(still, 5.5, *limits))
        self.assertIsNone(stable_pose([still[0], *still[2:]], 5.0, *limits))
        self.assertIsNone(stable_pose([*still[:3], (4.95, (3.0, *pose[1:]))], 5.0, *limits))


class TrainingTests(unittest.TestCase):
    def test_unseen_action_is_masked_before_softmax(self):
        _, p = probabilities(np.array([[0.0]]), np.zeros((1, 1)), np.zeros(1),
                             np.zeros((1, 3)), np.array([1000.0, 0.0, 0.0]),
                             trained=np.array([False, True, True]))
        np.testing.assert_array_equal(p, [[0.0, 0.5, 0.5]])

    def test_training_session_to_runtime_model(self):
        field_path = ROOT / "ros/meic_livo/config/field.example.yaml"
        field = Field(field_path)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            for split in ("train", "val"):
                session = path / split
                session.mkdir()
                for i in range(16):
                    cells = np.zeros((1, 8, 8, 7), dtype=np.uint8)
                    label = "wait" if i % 2 else "acquire:handoff"
                    if label != "wait":
                        cells[:, :4, :, :] = 255
                    data = {"field": field.id, "format": FORMAT, "grid": "test",
                            "x": 0, "y": 0, "yaw": 0, "holding": False,
                            "remaining_s": -1, "last_status": 0}
                    np.savez_compressed(session / f"{i}.npz", cells=cells, metadata=json.dumps(data))
                    (session / f"{i}.label").write_text(label)
            model_path = path / "model.npz"
            train(argparse.Namespace(
                field=field_path, train=[path / "train"], val=[path / "val"],
                out=model_path, seed=42, epochs=35, lr=0.05))
            model = Model(model_path, field)
            cells = np.zeros((1, 8, 8, 7), dtype=np.uint8)
            cells[:, :4, :, :] = 255
            example = features(cells, 0, 0, 0, False, -1, 0)
            self.assertEqual(model.select(example, False, 0.5)[0], "acquire:handoff")
            self.assertEqual(model.select(example, True, 0.5)[0], "wait")
