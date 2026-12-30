"""PointCloud2 binary layout -> bounded, colored PLY; no ROS runtime needed."""
from pathlib import Path
import math
import sqlite3
import numpy as np


def cloud_arrays(msg,voxel=0.05,max_points=300000):
    if msg.width<=0 or msg.height<=0 or msg.point_step<=0:raise ValueError('empty cloud')
    if msg.row_step<msg.width*msg.point_step:raise ValueError('invalid row_step')
    if len(msg.data)<msg.row_step*msg.height:raise ValueError('truncated cloud data')
    if voxel<0 or max_points<=0:raise ValueError('invalid export limits')
    fields={f.name:f for f in msg.fields};endian='>' if msg.is_bigendian else '<'
    types={1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}
    def field(name,dtype=None):
        f=fields[name]
        if f.datatype not in types or f.count!=1:raise ValueError('unsupported field '+name)
        dt=np.dtype(dtype or endian+types[f.datatype])
        if f.offset<0 or f.offset+dt.itemsize>msg.point_step:raise ValueError('invalid field offset')
        return np.ndarray((msg.height,msg.width),dtype=dt,buffer=msg.data,offset=f.offset,
                          strides=(msg.row_step,msg.point_step)).reshape(-1)
    if not all(k in fields for k in ('x','y','z')):raise ValueError('XYZ fields missing')
    xyz=np.column_stack([field(k) for k in ('x','y','z')]).astype(np.float32)
    color=next((k for k in ('rgb','rgba') if k in fields),None)
    if color:
        packed=field(color,endian+'u4')
        rgb=np.column_stack([(packed>>16)&255,(packed>>8)&255,packed&255]).astype(np.uint8)
    elif all(k in fields for k in ('r','g','b')):
        rgb=np.column_stack([field(k) for k in ('r','g','b')]).astype(np.uint8)
    else:rgb=np.full((len(xyz),3),180,dtype=np.uint8)
    good=np.isfinite(xyz).all(axis=1);xyz=xyz[good];rgb=rgb[good]
    if not len(xyz):raise ValueError('cloud contains no finite XYZ points')
    if voxel>0:
        keys=np.floor(xyz/voxel).astype(np.int64)
        _,indices=np.unique(keys,axis=0,return_index=True)
        indices.sort();xyz=xyz[indices];rgb=rgb[indices]
    if len(xyz)>max_points:
        step=math.ceil(len(xyz)/max_points);xyz=xyz[::step];rgb=rgb[::step]
    return xyz,rgb


def write_ply(path,xyz,rgb):
    target=Path(path).expanduser()
    if target.exists():raise FileExistsError('Refusing to overwrite '+str(target))
    target.parent.mkdir(parents=True,exist_ok=True)
    data=np.empty(len(xyz),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('red','u1'),('green','u1'),('blue','u1')])
    for i,k in enumerate(('x','y','z')):data[k]=xyz[:,i]
    for i,k in enumerate(('red','green','blue')):data[k]=rgb[:,i]
    header=('ply\nformat binary_little_endian 1.0\n'+'element vertex '+str(len(xyz))+'\n'+
            'property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with target.open('xb') as f:f.write(header.encode('ascii'));f.write(data.tobytes())
    return target


def validate_database(path):
    p=Path(path).expanduser().resolve()
    if not p.is_file() or p.stat().st_size==0:raise ValueError('Database missing or empty: '+str(p))
    with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True,timeout=10) as db:
        if db.execute('PRAGMA quick_check').fetchone()[0]!='ok':raise ValueError('SQLite integrity check failed')
        count=db.execute('SELECT count(*) FROM Node').fetchone()[0]
    if count<=0:raise ValueError('Database contains no saved mapping nodes')
    return count
