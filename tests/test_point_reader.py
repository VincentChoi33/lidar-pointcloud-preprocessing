import struct
import unittest
from types import SimpleNamespace

import numpy as np

from viz.extract_animated import read_points_from_msg


def cloud(points, *, big_endian=False, double=False):
    fmt = (">" if big_endian else "<") + ("3d" if double else "3f")
    size = 8 if double else 4
    fields = [SimpleNamespace(name=name, offset=i * size, datatype=8 if double else 7)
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

    def test_sampling_budget(self):
        msg = cloud([(1, 2, 3)] * 20)
        self.assertEqual(read_points_from_msg(msg, max_points=3).shape, (3, 3))
        with self.assertRaises(ValueError):
            read_points_from_msg(msg, max_points=0)
