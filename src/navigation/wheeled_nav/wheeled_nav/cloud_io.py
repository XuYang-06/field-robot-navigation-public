"""Validated float32 PointCloud2 I/O shared by terrain adapters."""
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def cloud_array(msg):
    if (msg.is_bigendian or msg.point_step<=0 or msg.row_step<msg.width*msg.point_step or
            len(msg.data)<msg.row_step*msg.height):
        raise ValueError('invalid point cloud envelope')
    fields = {f.name:f for f in msg.fields}
    if any(n not in fields or fields[n].datatype!=PointField.FLOAT32 or fields[n].count!=1 or
           fields[n].offset<0 or fields[n].offset+4>msg.point_step for n in ('x','y','z')):
        raise ValueError('cloud requires float32 xyz')
    return np.column_stack([np.ndarray((msg.height,msg.width),dtype='<f4',buffer=msg.data,
        offset=fields[n].offset,strides=(msg.row_step,msg.point_step)).ravel() for n in ('x','y','z')])


def cloud(points, stamp):
    p = np.ascontiguousarray(points,dtype='<f4').reshape((-1,4))
    m = PointCloud2()
    m.header.frame_id='map'; m.header.stamp=stamp
    m.height=1; m.width=len(p); m.point_step=16; m.row_step=16*len(p)
    m.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1)
              for i,n in enumerate(('x','y','z','intensity'))]
    m.is_dense=True; m.data=p.tobytes()
    return m

