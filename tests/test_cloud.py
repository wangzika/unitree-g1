import os
import struct
import tempfile
import unittest
from map_utils import encode_cloud, pcd_xyz


class CloudTests(unittest.TestCase):
    def test_binary_retains_xyz_and_bounds(self):
        meta, data = encode_cloud([(1,2,-.5),(-1,4,3)])
        self.assertEqual(meta['count'],2)
        self.assertEqual(meta['bounds'],dict(min=[-1,2,-.5],max=[1,4,3]))
        self.assertEqual(struct.unpack('<6f',data),(1,2,-.5,-1,4,3))

    def test_nonfinite_points_filtered(self):
        meta, data = encode_cloud([(float('nan'),0,0),(1,2,3)])
        self.assertEqual(meta['count'],1)
        self.assertEqual(len(data),12)

    def test_empty_cloud_rejected(self):
        with self.assertRaises(ValueError): encode_cloud([])

    def test_pcd_real_height_survives_decode(self):
        with tempfile.NamedTemporaryFile() as f:
            f.write(b'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n')
            f.write(struct.pack('<6f',1,2,-.5,-1,4,3));f.flush()
            self.assertEqual(pcd_xyz(f.name),[(1,2,-.5),(-1,4,3)])

    def test_ascii_pcd_supported(self):
        with tempfile.NamedTemporaryFile() as f:
            f.write(b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 -.5 10\n-1 4 3 20\n');f.flush()
            self.assertEqual(pcd_xyz(f.name),[(1.,2.,-.5),(-1.,4.,3.)])


if __name__ == '__main__':
    unittest.main()
