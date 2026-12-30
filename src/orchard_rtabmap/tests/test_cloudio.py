"""ROS-independent regression tests: python3 -m unittest discover -s tests -v."""
import sqlite3
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from orchard_rgbd.cloudio import cloud_arrays,write_ply,validate_database


def cloud(big=False):
    endian='>' if big else '<'
    records=[(1.,2.,3.,0x00112233),(1.01,2.,3.,0x00445566),
             (float('nan'),0.,0.,0),(4.,5.,6.,0x00AABBCC)]
    data=b''.join(struct.pack(endian+'fffI',*r) for r in records[:2])+b'PAD!'
    data+=b''.join(struct.pack(endian+'fffI',*r) for r in records[2:])+b'PAD!'
    fields=[S(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','rgb'))]
    return S(width=2,height=2,point_step=16,row_step=36,data=data,fields=fields,is_bigendian=big)


class CloudTests(unittest.TestCase):
    def test_padded_rows_and_packed_rgb_both_endians(self):
        for big in (False,True):
            xyz,rgb=cloud_arrays(cloud(big),voxel=0)
            np.testing.assert_allclose(xyz,[[1,2,3],[1.01,2,3],[4,5,6]])
            np.testing.assert_array_equal(rgb,[[17,34,51],[68,85,102],[170,187,204]])

    def test_voxel_and_limit(self):
        xyz,_=cloud_arrays(cloud(),voxel=.05)
        self.assertEqual(len(xyz),2)
        xyz,_=cloud_arrays(cloud(),voxel=0,max_points=2)
        self.assertLessEqual(len(xyz),2)

    def test_invalid_layout_rejected(self):
        m=cloud();m.data=m.data[:-1]
        with self.assertRaises(ValueError):cloud_arrays(m)
        m=cloud();m.row_step=1
        with self.assertRaises(ValueError):cloud_arrays(m)
        m=cloud();m.fields=m.fields[1:]
        with self.assertRaises(ValueError):cloud_arrays(m)

    def test_binary_ply_and_overwrite_protection(self):
        with tempfile.TemporaryDirectory() as d:
            xyz,rgb=cloud_arrays(cloud(),voxel=0)
            p=write_ply(Path(d)/'map.ply',xyz,rgb)
            header,payload=p.read_bytes().split(b'end_header\n')
            self.assertIn(b'element vertex 3',header)
            self.assertEqual(len(payload),3*15)
            self.assertEqual(struct.unpack('<fffBBB',payload[:15]),(1.,2.,3.,17,34,51))
            with self.assertRaises(FileExistsError):write_ply(p,xyz,rgb)

    def test_database_requires_saved_nodes(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'map.db'
            with self.assertRaises(ValueError):validate_database(p)
            self.assertFalse(p.exists())
            with sqlite3.connect(p) as db:db.execute('CREATE TABLE Node(id INTEGER)')
            with self.assertRaises(ValueError):validate_database(p)
            with sqlite3.connect(p) as db:db.execute('INSERT INTO Node VALUES (1)')
            self.assertEqual(validate_database(p),1)
            p.write_bytes(b'corrupted sqlite')
            with self.assertRaises(sqlite3.DatabaseError):validate_database(p)

if __name__=='__main__':unittest.main()
