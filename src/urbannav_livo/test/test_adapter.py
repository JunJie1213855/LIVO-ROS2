"""Run after sourcing Humble: python3 -m unittest discover -s .../test -v."""
import importlib.util
import pathlib
import struct
import unittest

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

path = pathlib.Path(__file__).resolve().parents[1] / 'scripts/urbannav_adapter.py'
spec = importlib.util.spec_from_file_location('urbannav_adapter', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class AdapterTest(unittest.TestCase):
    def cloud(self):
        fields = [('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
                  ('z', 8, PointField.FLOAT32), ('intensity', 16, PointField.FLOAT32),
                  ('ring', 20, PointField.UINT16)]
        m = PointCloud2(height=1, width=8, point_step=32, row_step=256)
        m.header.stamp.sec = 123
        m.fields = [PointField(name=n, offset=o, datatype=t, count=1) for n,o,t in fields]
        payload = bytearray(256)
        # Rings 0 and 31, interleaved in clockwise acquisition order.
        for i in range(8):
            angle = -(i // 2) * np.pi / 2
            struct.pack_into('<fff', payload, 32*i, np.cos(angle), np.sin(angle), 1.0)
            struct.pack_into('<fH', payload, 32*i+16, 42.0, 31 if i%2 else 0)
        m.data = bytes(payload)
        return m

    def test_preserves_all_original_points_and_header(self):
        msg = self.cloud()
        out = module.adapt_cloud(msg, .1)
        self.assertEqual(out.header, msg.header)
        self.assertEqual(out.width, msg.width)
        self.assertEqual(out.row_step, out.width * out.point_step)
        self.assertEqual(len(out.data), out.row_step)
        before = sorted(bytes(msg.data[i:i+32]) for i in range(0,len(msg.data),32))
        after = sorted(bytes(out.data[i:i+32]) for i in range(0,len(out.data),40))
        self.assertEqual(before, after)

    def test_ring31_and_timing_units(self):
        out = module.adapt_cloud(self.cloud(), .1)
        times = [struct.unpack_from('<If', bytes(out.data), i*40+32) for i in range(8)]
        sec = np.array([p[1] for p in times])
        self.assertTrue(np.all(np.diff(sec) >= 0))
        self.assertAlmostEqual(sec[-1], .075, places=6)
        for us,s in times:
            self.assertLess(abs(us*1e-6-s), 1e-6)
        self.assertEqual(out.fields[-1].name, 'time')

    def test_refuses_to_overwrite_measured_timing(self):
        msg = self.cloud()
        msg.fields.append(PointField(name='time',offset=24,datatype=PointField.FLOAT32,count=1))
        with self.assertRaises(ValueError):
            module.adapt_cloud(msg, .1)


if __name__ == '__main__':
    unittest.main()
