#!/usr/bin/env python3
"""Online terrain and coverage adapter; motion stays in the existing follower."""
import copy
from collections import deque
import json
import math
from pathlib import Path as FilePath
import time

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2
from wheeled_nav.cloud_io import cloud_array, cloud
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger, SetBool
from tf2_ros import StaticTransformBroadcaster
from survey_core import Survey, Terrain, validate_config


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))




class SurveyNode(Node):
    def __init__(self):
        super().__init__('task1_survey')
        filename=self.declare_parameter('config_path','').value
        with open(filename,encoding='utf-8') as f:
            self.config=validate_config(yaml.safe_load(f))
        self.output=FilePath(self.declare_parameter('output_directory','').value)
        if not self.output.is_absolute():
            raise ValueError('output_directory must be absolute')
        self.output.mkdir(parents=True,exist_ok=True)
        self.sensor_height=float(self.declare_parameter('sensor_height',.85).value)
        self.offset=np.array([self.declare_parameter('sensor_offset_x',.30).value,
                              self.declare_parameter('sensor_offset_y',.20).value])
        if not np.isfinite(self.offset).all() or not math.isfinite(self.sensor_height) or self.sensor_height<=0:
            raise ValueError('invalid sensor geometry')
        self.active=bool(self.declare_parameter('autostart',True).value)
        self.terrain=Terrain(self.config); self.mission=Survey(self.config)
        self.transform=None; self.body=None; self.sensor_z=None
        self.ready=False; self.ready_time=0.; self.scan_time=0.; self.scan_stamp=0.
        self.odom_time=0.; self.odom_stamp=0.; self.last_integrate=0.; self.last_save=0.
        self.history=deque(maxlen=500)
        self.last_goal=None; self.planner_state=''; self.save_future=None; self.saved=False
        self.save_error=''; self.last_state=''; self.latest_terrain_stamp=None
        self.transforms=StaticTransformBroadcaster(self)
        retained=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub=self.create_publisher(Odometry,'/state_estimation',qos_profile_sensor_data)
        self.body_pub=self.create_publisher(PoseStamped,'/survey/body_pose',qos_profile_sensor_data)
        self.scan_pub=self.create_publisher(PointCloud2,'/registered_scan',qos_profile_sensor_data)
        self.terrain_pub=self.create_publisher(PointCloud2,'/survey/terrain',retained)
        self.negative_pub=self.create_publisher(PointCloud2,'/wheeled_nav/negative_obstacles',retained)
        self.local_pub=self.create_publisher(PointCloud2,'/terrain_map',10)
        self.coverage_pub=self.create_publisher(OccupancyGrid,'/survey/coverage',retained)
        self.route_pub=self.create_publisher(Path,'/survey/nominal_route',retained)
        self.goal_pub=self.create_publisher(PointStamped,'/go2_ground_nav/clicked_goal',10)
        self.reset_pub=self.create_publisher(Empty,'/go2_ground_nav/reset_navigation',10)
        self.status_pub=self.create_publisher(String,'/survey/status',10)
        self.create_subscription(Odometry,'/survey/odom_local',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/survey/scan_local',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Bool,'/localization_ready',self.on_ready,10)
        self.create_subscription(String,'/hybrid_astar/status',self.on_planner,10)
        self.create_service(SetBool,'/survey/set_active',self.set_active)
        self.create_service(Trigger,'/survey/save',self.save_request)
        self.save_client=self.create_client(Trigger,'/online_map/save')
        self.create_timer(1.,self.tick)
        self.publish_route()
        (self.output/'config.yaml').write_text(yaml.safe_dump(self.config,allow_unicode=True))

    def on_ready(self,m):
        self.ready=m.data; self.ready_time=time.monotonic()

    def on_planner(self,m):
        self.planner_state=m.data

    def set_active(self,request,response):
        self.active=request.data
        self.reset_pub.publish(Empty()); self.last_goal=None; self.mission.goal=None
        response.success=True; response.message='active' if self.active else 'paused; mapping continues'
        return response

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def fresh(self,stamp,limit=.8):
        return stamp>0 and -.05<=self.get_clock().now().nanoseconds*1e-9-stamp<=limit

    def on_odom(self,m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        stamp=self.stamp(m)
        if (m.header.frame_id.lstrip('/')!='camera_init' or not self.fresh(stamp) or stamp<=self.odom_stamp or
                not np.isfinite([p.x,p.y,p.z,norm]).all() or not .9<norm<1.1):
            return
        angle=yaw(q)
        if self.transform is None:
            sx,sy,heading=self.config['arena']['start_body_xyyaw']
            rotation=heading-angle
            c,s=math.cos(rotation),math.sin(rotation)
            R=np.array([[c,-s],[s,c]])
            desired=np.array([sx,sy])+np.array([[math.cos(heading),-math.sin(heading)],
                [math.sin(heading),math.cos(heading)]]).dot(self.offset)
            self.transform=(R,desired-R.dot([p.x,p.y]),self.sensor_height-p.z,rotation)
            tf=TransformStamped(); tf.header.frame_id='map'; tf.child_frame_id='camera_init'
            tf.header.stamp=m.header.stamp
            tf.transform.translation.x=float(self.transform[1][0]); tf.transform.translation.y=float(self.transform[1][1])
            tf.transform.translation.z=self.transform[2]
            tf.transform.rotation.z=math.sin(rotation/2); tf.transform.rotation.w=math.cos(rotation/2)
            self.transforms.sendTransform(tf)
        R,t,zshift,angle_shift=self.transform
        out=copy.deepcopy(m); out.header.frame_id='map'
        mapped=R.dot([p.x,p.y])+t
        out.pose.pose.position.x=float(mapped[0]); out.pose.pose.position.y=float(mapped[1])
        out.pose.pose.position.z=p.z+zshift
        c,s=math.cos(angle_shift/2),math.sin(angle_shift/2)
        out.pose.pose.orientation.x=c*q.x-s*q.y; out.pose.pose.orientation.y=s*q.x+c*q.y
        out.pose.pose.orientation.z=c*q.z+s*q.w; out.pose.pose.orientation.w=c*q.w-s*q.z
        rot=np.eye(6); rot[:2,:2]=R; rot[3:5,3:5]=R
        cov=rot.dot(np.asarray(m.pose.covariance).reshape(6,6)).dot(rot.T)
        out.pose.covariance=cov.ravel().tolist()
        heading=angle+angle_shift
        centre=mapped-np.array([[math.cos(heading),-math.sin(heading)],[math.sin(heading),math.cos(heading)]]).dot(self.offset)
        self.body=(float(centre[0]),float(centre[1]),heading); self.sensor_z=out.pose.pose.position.z
        self.odom_time=time.monotonic(); self.odom_stamp=stamp
        self.history.append((stamp,self.body,self.sensor_z))
        self.odom_pub.publish(out)
        body_pose=PoseStamped(); body_pose.header=out.header
        body_pose.pose.position.x=self.body[0]; body_pose.pose.position.y=self.body[1]
        body_pose.pose.position.z=self.sensor_z-self.sensor_height
        body_pose.pose.orientation=out.pose.pose.orientation
        self.body_pub.publish(body_pose)

    def on_scan(self,m):
        stamp=self.stamp(m)
        if (self.transform is None or m.header.frame_id.lstrip('/')!='camera_init' or
                stamp<=self.scan_stamp or not self.fresh(stamp)):
            return
        try:
            points=cloud_array(m)
        except ValueError as e:
            self.get_logger().warning(str(e)); return
        points=points[np.isfinite(points).all(axis=1)]
        if len(points)<20:
            return
        R,t,zshift,_=self.transform
        points[:,:2]=points[:,:2].dot(R.T)+t; points[:,2]+=zshift
        self.scan_pub.publish(cloud(np.column_stack((points,np.zeros(len(points)))),m.header.stamp))
        self.scan_time=time.monotonic(); self.scan_stamp=stamp
        if self.scan_time-self.last_integrate<self.config['terrain']['update_period']:
            return
        near=min(self.history,key=lambda p:abs(p[0]-stamp))
        if abs(near[0]-stamp)>.10:
            return
        self.last_integrate=self.scan_time
        if self.terrain.integrate(points,near[1],near[2],self.sensor_height):
            self.latest_terrain_stamp=m.header.stamp
            terrain=self.terrain.cloud()
            if len(terrain):
                message=cloud(terrain,m.header.stamp)
                self.terrain_pub.publish(message); self.local_pub.publish(message)
                self.negative_pub.publish(cloud(terrain[terrain[:,3]==-2],m.header.stamp))

    def publish_route(self):
        m=Path(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg()
        for x,y in self.mission.route:
            p=PoseStamped(); p.header=m.header; p.pose.position.x=float(x); p.pose.position.y=float(y)
            p.pose.orientation.w=1.; m.poses.append(p)
        self.route_pub.publish(m)

    def report(self):
        return {'state':self.mission.state,'active':self.active,'coverage_observed_fraction':self.terrain.coverage_fraction(),
            'robot_id':self.config.get('assignment',{}).get('robot_id','wheel_1'),
            'assigned_bounds':self.config.get('assignment',{}).get('bounds'),
            'coverage_metric':'0.5m bins containing actual accepted returns; not certified 3D accuracy',
            'guide_index':self.mission.index,'guide_count':len(self.mission.route),
            'blocked_guides':self.mission.unvisited_guides,'goal':self.last_goal,
            'unknown_cells':int(np.count_nonzero(self.terrain.state==-1)),
            'rock_cells':int(np.count_nonzero(self.terrain.state==1)),
            'drop_cells':int(np.count_nonzero(self.terrain.state==2)),
            'accepted_scans':self.terrain.accepted_scans,'map_saved':self.saved,'save_error':self.save_error,
            'camera_status':'UNCONFIGURED; marker corrections disabled',
            'map_frame':'map','transform_map_from_camera_init':None if self.transform is None else
            {'xy':self.transform[1].tolist(),'z':self.transform[2],'yaw':self.transform[3]}}

    def save(self):
        self.saved=False
        np.savez_compressed(self.output/'survey_grid.npz',state=self.terrain.state,z=self.terrain.z,
                            observed=self.terrain.seen,origin=self.terrain.origin,resolution=self.terrain.r)
        (self.output/'report.json').write_text(json.dumps(self.report(),indent=2))
        if self.save_future is None and self.save_client.service_is_ready():
            self.save_error=''
            self.save_future=self.save_client.call_async(Trigger.Request())
            self.save_future.add_done_callback(self.saved_map)
        elif self.save_future is None:
            self.save_error='map save service unavailable'
        self.last_save=time.monotonic()

    def saved_map(self,future):
        try:
            response=future.result(); self.saved=response.success
            self.save_error='' if response.success else response.message
        except Exception as e:
            self.saved=False; self.save_error=str(e)
        self.save_future=None
        (self.output/'report.json').write_text(json.dumps(self.report(),indent=2))

    def save_request(self,request,response):
        self.save(); response.success=True
        response.message='grid/report saved; PCD save requested, inspect /survey/status map_saved/save_error'
        return response

    def tick(self):
        now=time.monotonic()
        healthy=(self.ready and now-self.ready_time<.75 and now-self.scan_time<.8 and now-self.odom_time<.5
                 and self.latest_terrain_stamp is not None and self.fresh(
                     self.latest_terrain_stamp.sec+self.latest_terrain_stamp.nanosec*1e-9,1.2))
        if not self.active:
            self.mission.state='PAUSED'
        elif not healthy:
            self.mission.state='WAIT_LIVE_INPUTS'
        else:
            goal=self.mission.select(self.terrain,self.body,now,self.planner_state)
            if goal!=self.last_goal:
                if goal is None:
                    self.reset_pub.publish(Empty())
                else:
                    m=PointStamped(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg()
                    m.point.x,m.point.y=goal; self.goal_pub.publish(m)
                self.last_goal=goal
        if self.mission.state in ('PAUSED','WAIT_LIVE_INPUTS') and self.last_goal is not None:
            self.reset_pub.publish(Empty()); self.last_goal=None; self.mission.goal=None
        observed=self.terrain.coverage()
        grid=OccupancyGrid(); grid.header.frame_id='map'; grid.header.stamp=self.get_clock().now().to_msg()
        grid.info.resolution=float(self.config['survey']['coverage_resolution'])
        grid.info.height,grid.info.width=observed.shape
        grid.info.origin.position.x=float(self.terrain.origin[0]); grid.info.origin.position.y=float(self.terrain.origin[1])
        grid.info.origin.orientation.w=1.; grid.data=np.where(observed,0,-1).astype(np.int8).ravel().tolist()
        self.coverage_pub.publish(grid)
        if self.terrain.accepted_scans and (now-self.last_save>60 or
                (self.mission.state!=self.last_state and self.mission.state in ('COVERAGE_REACHED','PARTIAL_NO_FRONTIER'))):
            self.save()
        self.status_pub.publish(String(data=json.dumps(self.report(),separators=(',',':'))))
        if self.last_state!=self.mission.state:
            self.get_logger().info(self.mission.state); self.last_state=self.mission.state


def main():
    rclpy.init(); node=None
    try:
        node=SurveyNode(); rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.reset_pub.publish(Empty())
            node.save()
            # The periodic checkpoint remains valid if the recorder exits first.
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
