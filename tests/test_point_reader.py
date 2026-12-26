import io
import json
from pathlib import Path
import runpy
import struct
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from viz.extract_animated import read_points_from_msg


def cloud(points, *, big_endian=False, double=False):
    fmt = (">" if big_endian else "<") + ("3d" if double else "3f")
    size = 8 if double else 4
    fields = [SimpleNamespace(name=name, offset=i * size, datatype=8 if double else 7, count=1)
              for i, name in enumerate("zyx")]
    rows = [struct.pack(fmt, z, y, x) + bytes(4) for x, y, z in points]
    return SimpleNamespace(width=1, height=len(rows), data=b"".join(rows),
                           fields=fields, point_step=3 * size, row_step=3 * size + 4,
                           is_bigendian=big_endian)


class PointReaderTests(unittest.TestCase):
    def test_organized_cloud_padding_and_field_order(self):
        points = [(1, 2, 3), (-4, 5, 6)]
        for big in (False, True):
            for double in (False, True):
                msg = cloud(points, big_endian=big, double=double)
                np.testing.assert_array_equal(read_points_from_msg(msg), points)

    def test_filters_empty_and_nonfinite_points(self):
        msg = cloud([(0, 0, 0), (np.nan, 1, 2), (1, 2, np.inf), (1, 0, 3)])
        np.testing.assert_array_equal(read_points_from_msg(msg), [[1, 0, 3]])

    def test_bad_stride_or_truncated_data(self):
        msg = cloud([(1, 2, 3)])
        msg.data = msg.data[:-1]
        with self.assertRaisesRegex(ValueError, "truncated"):
            read_points_from_msg(msg)

    def test_empty_cloud_can_omit_fields(self):
        msg = cloud([])
        msg.fields.clear()
        self.assertEqual(read_points_from_msg(msg).shape, (0, 3))

    def test_mixed_width_padded_cloud(self):
        fields = [SimpleNamespace(name=k, offset=o, datatype=d, count=1)
                  for k, o, d in (("y", 4, 8), ("z", 12, 7), ("x", 0, 7))]
        msg = SimpleNamespace(width=2, height=1, point_step=16, row_step=36,
                              is_bigendian=True, fields=fields,
                              data=struct.pack(">fdffdf4x", 11, 22, 33, -4, 2, -10))
        np.testing.assert_array_equal(read_points_from_msg(msg), [[11, 22, 33], [-4, 2, -10]])

    def test_nonempty_cloud_needs_one_scalar_per_axis(self):
        for case in ("missing", "duplicate", "vector", "zero_count", "missing_count", "wrong_type"):
            with self.subTest(case=case):
                msg = cloud([(11, 22, 33)])
                if case == "missing":
                    msg.fields.pop()
                elif case == "duplicate":
                    msg.fields.append(SimpleNamespace(name="x", offset=0, datatype=7, count=1))
                elif case == "missing_count":
                    del msg.fields[0].count
                elif case == "wrong_type":
                    msg.fields[0].datatype = 6
                else:
                    msg.fields[0].count = 2 if case == "vector" else 0
                with self.assertRaisesRegex(ValueError, "XYZ"):
                    read_points_from_msg(msg)

    def test_xyz_offsets_stay_disjoint_and_inside_record(self):
        for offset in (0, 4, 12, 20):
            with self.subTest(offset=offset):
                msg = cloud([(11, 22, 33)], big_endian=True, double=True)
                msg.fields[2].offset = offset
                with self.assertRaisesRegex(ValueError, "XYZ"):
                    read_points_from_msg(msg)

    def test_sampling_budget(self):
        msg = cloud([(1, 2, 3)] * 20)
        self.assertEqual(read_points_from_msg(msg, max_points=3).shape, (3, 3))
        with self.assertRaises(ValueError):
            read_points_from_msg(msg, max_points=0)

    def test_valid_rows_after_empty_prefix(self):
        expected = [(i, 1, 1) for i in range(1, 5)]
        msg = cloud([(0, 0, 0)] * 8 + expected, big_endian=True, double=True)
        np.testing.assert_array_equal(read_points_from_msg(msg, max_points=4), expected)

    def test_sample_spans_chunks_and_is_repeatable(self):
        # Odd width, padded rows and more than one block of points.
        msg = cloud([(i, 1, 1) for i in range(100_000)])
        sample = read_points_from_msg(msg, max_points=128)
        self.assertEqual(sample.shape, (128, 3))
        self.assertGreater(sample[:, 0].max(), 90_000)
        self.assertTrue(np.all(np.diff(sample[:, 0]) > 0))
        np.testing.assert_array_equal(read_points_from_msg(msg, max_points=128), sample)


class FrameSamplingTests(unittest.TestCase):
    def extract(self, total, budget):
        # Frame index is stored as X so that we can inspect the exact selection.
        frames = [("points", cloud([(i, 1, 1)]), i) for i in range(total)]
        bag = SimpleNamespace(get_message_count=lambda topic_filters: total,
                              read_messages=lambda topics: iter(frames),
                              close=lambda: None)
        with TemporaryDirectory() as directory:
            output = Path(directory) / "frames.html"
            script = Path(__file__).resolve().parents[1] / "viz" / "extract_animated.py"
            args = [str(script), "synthetic.bag", "points", str(output), str(budget)]
            with patch.dict(sys.modules, rosbag=SimpleNamespace(Bag=lambda path: bag)), \
                    patch.object(sys, "argv", args), patch("sys.stdout", new=io.StringIO()):
                runpy.run_path(str(script), run_name="__main__")
            data = output.read_text().split("const FRAMES = ")[1].split(";", 1)[0]
            return [frame[0][0] for frame in json.loads(data)]

    def test_malformed_frame_names_index_and_closes_bag(self):
        msg = cloud([(11, 22, 33)])
        msg.fields[0].offset = msg.fields[1].offset
        closed = []
        bag = SimpleNamespace(get_message_count=lambda topic_filters: 1,
                              read_messages=lambda topics: iter([("points", msg, 0)]),
                              close=lambda: closed.append(True))
        script = Path(__file__).resolve().parents[1] / "viz" / "extract_animated.py"
        with TemporaryDirectory() as directory:
            output = Path(directory) / "bad.html"
            args = [str(script), "synthetic.bag", "points", str(output), "1"]
            with patch.dict(sys.modules, rosbag=SimpleNamespace(Bag=lambda path: bag)), \
                    patch.object(sys, "argv", args), patch("sys.stdout", new=io.StringIO()):
                with self.assertRaisesRegex(SystemExit, "frame 0.*XYZ"):
                    runpy.run_path(str(script), run_name="__main__")
            self.assertFalse(output.exists())
            self.assertEqual(closed, [True])

    def test_bag_coverage_for_non_exact_division(self):
        self.assertEqual(self.extract(9, 4), [0, 2, 5, 8])

    def test_single_frame_and_oversized_budget(self):
        self.assertEqual(self.extract(5, 1), [0])
        self.assertEqual(self.extract(3, 8), [0, 1, 2])
