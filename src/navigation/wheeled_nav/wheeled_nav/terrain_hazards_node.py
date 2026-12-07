"""Add measured negative terrain to the wheeled A*/Hybrid map, never motion."""
from collections import deque
import hashlib
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from wheeled_nav.cloud_io import cloud_array, cloud
from wheeled_nav.terrain_evidence import Terrain, negative_terrain, NEGATIVE_OBSTACLE


class TerrainHazards(Node):
    def __init__(self):
        super().__init__('wheeled_terrain_hazards')
        self.p = {key: self.declare_parameter(key,value).value for key,value in {
            'resolution': .10, 'max_range': 6., 'ground_band': .08, 'step_height': .10,
            'drop_height': .12, 'roughness': .10, 'max_slope': .35, 'robot_height': 1.80,
            'ground_confirmations': 3, 'support_radius': .42, 'update_period': .5}.items()}
        self.sensor_height=self.declare_parameter('sensor_height',.85).value
        self.offset=np.array([self.declare_parameter('sensor_offset_x',.30).value,
                              self.declare_parameter('sensor_offset_y',.20).value])
        self.free_height=self.declare_parameter('free_height',.04).value
        if (any(not math.isfinite(v) or v<=0 for v in self.p.values()) or
                not np.isfinite(self.offset).all() or not math.isfinite(self.sensor_height) or self.sensor_height<=0 or
                not math.isfinite(self.free_height) or self.free_height<0 or
                self.p['ground_band']>=min(self.p['drop_height'],self.p['step_height'])):
            raise ValueError('invalid terrain parameters')
        retained=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output=self.create_publisher(PointCloud2,'/wheeled_nav/planning_terrain',retained)
        self.debug=self.create_publisher(PointCloud2,'/wheeled_nav/negative_obstacles',retained)
        self.status=self.create_publisher(String,'/wheeled_nav/terrain_status',10)
        self.create_subscription(PointCloud2,'/far_pcd_terrain_adapter/terrain_cloud',self.on_source,retained)
        self.create_subscription(PointCloud2,'/registered_scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/state_estimation',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Bool,'/localization_ready',self.on_ready,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.reset,10)
        self.create_timer(self.p['update_period'],self.tick)
        self.pending=None; self.source=None; self.digest=None; self.terrain=None
        self.history=deque(maxlen=300); self.ready=False; self.ready_time=0.
        self.last_scan=0.; self.last_update=0.; self.dirty=False; self.note='WAIT_TERRAIN'
        self.pose_fence=0.

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def fresh(self,stamp):
        return stamp>0 and -.05<=self.get_clock().now().nanoseconds*1e-9-stamp<=.8

    def on_ready(self,m):
        self.ready=m.data; self.ready_time=time.monotonic()

    def reset(self,m):
        if m.header.frame_id.lstrip('/')!='map':
            return
        # A new localization frame invalidates accumulated live coordinates.
        if self.terrain is not None:
            self.terrain=Terrain(self.terrain.config)
        self.history.clear(); self.ready=False; self.last_scan=0.; self.dirty=True
        self.pose_fence=self.get_clock().now().nanoseconds*1e-9

    def on_odom(self,m):
        stamp=self.stamp(m); p=m.pose.pose.position; q=m.pose.pose.orientation
        norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        if (m.header.frame_id.lstrip('/')!='map' or stamp<=self.pose_fence or not self.fresh(stamp) or
                not np.isfinite([p.x,p.y,p.z,norm]).all() or not .9<norm<1.1 or
                (self.history and stamp<=self.history[-1][0])):
            return
        heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        c,s=math.cos(heading),math.sin(heading)
        body=np.array([p.x,p.y])-np.array([[c,-s],[s,c]]).dot(self.offset)
        self.history.append((stamp,body,p.z))

    def on_source(self,m):
        if m.header.frame_id.lstrip('/')=='map':
            self.pending=m

    def load_source(self,m):
        digest=hashlib.sha256(bytes(m.data)).digest()
        if digest==self.digest:
            return
        points=cloud_array(m)
        field=next((f for f in m.fields if f.name=='intensity'),None)
        if (field is None or field.datatype!=PointField.FLOAT32 or field.count!=1 or
                field.offset<0 or field.offset+4>m.point_step or len(points)>2000000):
            raise ValueError('invalid terrain intensity or point budget')
        intensity=np.ndarray((m.height,m.width),dtype='<f4',buffer=m.data,
            offset=field.offset,strides=(m.row_step,m.point_step)).ravel()
        source=np.column_stack((points,intensity))
        source=source[np.isfinite(source).all(axis=1)]
        ground=source[(source[:,3]>=0)&(source[:,3]<=self.free_height)]
        if len(ground)<20:
            raise ValueError('terrain has no usable ground')
        r=self.p['resolution']
        lo=np.floor(source[:,:2].min(axis=0)/r)*r-r
        hi=np.ceil(source[:,:2].max(axis=0)/r)*r+2*r
        if not np.isfinite(np.r_[lo,hi]).all() or (hi<=lo).any() or np.prod(np.ceil((hi-lo)/r))>2000000:
            raise ValueError('terrain exceeds 2 million cell budget')
        bounds=np.r_[lo,hi]
        if self.terrain is None or not np.allclose(bounds,self.terrain.bounds,atol=1e-6,rtol=0):
            config={'arena':{'bounds':bounds.tolist()},'terrain':self.p,'survey':{'coverage_resolution':.5}}
            old=self.terrain
            self.terrain=Terrain(config)
            if old is not None:
                yy,xx=np.nonzero(old.seen|old.negative)
                ij=self.terrain.indices(np.column_stack((old.x[yy,xx],old.y[yy,xx])))
                inside=(ij>=0).all(axis=1)&(ij<[self.terrain.width,self.terrain.height]).all(axis=1)
                ix,iy=ij[inside].T; yy,xx=yy[inside],xx[inside]
                for name in ('state','streak','z','seen','negative','drop_streak'):
                    getattr(self.terrain,name)[iy,ix]=getattr(old,name)[yy,xx]
        t=self.terrain
        elevation=np.full(t.state.shape,np.inf)
        ij=t.indices(ground[:,:2])
        np.minimum.at(elevation,(ij[:,1],ij[:,0]),ground[:,2])
        self.static_mask=negative_terrain(elevation,np.isfinite(elevation),r,
                                         self.p['drop_height'],self.p['max_slope'],self.p['ground_band'])
        self.static_z=elevation
        self.source=source; self.digest=digest; self.dirty=True; self.note='MAP_READY'

    def on_scan(self,m):
        stamp=self.stamp(m); now=time.monotonic()
        if (self.terrain is None or not self.ready or now-self.ready_time>1. or not self.history or
                m.header.frame_id.lstrip('/')!='map' or stamp<=self.pose_fence or not self.fresh(stamp) or stamp<=self.last_scan or
                now-self.last_update<self.p['update_period']):
            return
        near=min(self.history,key=lambda x:abs(x[0]-stamp))
        if abs(near[0]-stamp)>.10:
            return
        try:
            points=cloud_array(m)
        except ValueError as error:
            self.note=str(error); return
        self.last_scan=stamp; self.last_update=now
        before=np.count_nonzero(self.terrain.negative)
        if self.terrain.integrate(points,near[1],near[2],self.sensor_height):
            self.note='LIVE_OK'
            self.dirty |= before!=np.count_nonzero(self.terrain.negative)
        else:
            self.note='NO_GROUND_REFERENCE'

    def tick(self):
        if self.pending is not None:
            msg=self.pending; self.pending=None
            try:
                self.load_source(msg)
            except (ValueError,OverflowError) as error:
                self.note=str(error)
        if self.source is None:
            return
        if self.dirty:
            t=self.terrain; mask=self.static_mask|t.negative
            y,x=np.nonzero(mask)
            z=np.where(self.static_mask[y,x],self.static_z[y,x],t.z[y,x])
            hazards=np.column_stack((t.x[y,x],t.y[y,x],z,np.full(len(x),NEGATIVE_OBSTACLE)))
            stamp=self.get_clock().now().to_msg()
            self.output.publish(cloud(np.vstack((self.source,hazards)),stamp))
            self.debug.publish(cloud(hazards,stamp)); self.dirty=False
        self.status.publish(String(data=json.dumps({'state':self.note,
            'static_negative_cells':int(self.static_mask.sum()),
            'live_negative_cells':int(self.terrain.negative.sum()),
            'live_age':None if not self.last_scan else self.get_clock().now().nanoseconds*1e-9-self.last_scan})))


def main(args=None):
    rclpy.init(args=args)
    node=TerrainHazards()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()
