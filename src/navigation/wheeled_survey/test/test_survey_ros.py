#!/usr/bin/env python3
"""Isolated real ROS nodes with synthetic sensors; no USB bridge or final topic."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID']='201'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['RMW_IMPLEMENTATION']='rmw_fastrtps_cpp'
import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from survey_node import SurveyNode, cloud, cloud_array
from survey_core import Terrain
from test_survey_core import configuration, scene


class SurveyROSTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='survey_ros_')
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.config=configuration()
        self.config['terrain'].update(update_period=.10,max_range=6.)
        self.config['arena']['bounds']=[0.,0.,7.,6.]
        self.config['survey']['target_coverage']=1.
        (self.root/'config.yaml').write_text(yaml.safe_dump(self.config))
        self.node=rclpy.create_node('survey_isolated_test')
        self.addCleanup(self.node.destroy_node)
        self.odom=self.node.create_publisher(Odometry,'/survey/odom_local',10)
        self.scan=self.node.create_publisher(PointCloud2,'/survey/scan_local',10)
        self.ready=self.node.create_publisher(Bool,'/localization_ready',10)
        self.goal=self.node.create_publisher(PointStamped,'/go2_ground_nav/clicked_goal',10)
        self.status={}; self.terrain=None; self.path=None; self.command=None; self.mapped_odom=None
        retained=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String,'/survey/status',lambda m:setattr(self,'status',json.loads(m.data)),10)
        self.node.create_subscription(PointCloud2,'/survey/terrain',lambda m:setattr(self,'terrain',m),retained)
        self.node.create_subscription(NavPath,'/hybrid_astar/path',lambda m:setattr(self,'path',m),retained)
        self.node.create_subscription(TwistStamped,'/wheeled_nav/cmd_vel_raw',lambda m:setattr(self,'command',m),10)
        self.node.create_subscription(Odometry,'/state_estimation',lambda m:setattr(self,'mapped_odom',m),qos_profile_sensor_data)
        self.is_ready=True; self.send_sensors=True
        self.fake_terrain=Terrain(self.config)
        self.points=scene(self.fake_terrain)
        self.timer=self.node.create_timer(.05,self.publish)
        self.processes=[]; self.logs=[]
        self.addCleanup(self.stop)
        self.spawn([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/survey_node.py')],{
            'config_path':str(self.root/'config.yaml'),'output_directory':str(self.root/'output'),
            'sensor_offset_x':'0.0','sensor_offset_y':'0.0'})
        hybrid=Path(get_package_prefix('wheeled_hybrid_nav'))/'lib/wheeled_hybrid_nav'
        self.spawn([str(hybrid/'hybrid_planner')],{'static_map_only':'true','planning_algorithm':'astar2d',
            'resolution':'0.1','support_fill_radius':'0.0','planning_radius':'0.26',
            'sensor_offset_x':'0.0','sensor_offset_y':'0.0'},
            ['-r','/far_pcd_terrain_adapter/terrain_cloud:=/survey/terrain'])
        self.spawn([sys.executable,str(hybrid/'hybrid_follower.py')],{
            'sensor_offset_x':'0.0','sensor_offset_y':'0.0','max_speed':'0.2'})
        recorder=Path(get_package_prefix('online_mapping_navigation'))/'lib/online_mapping_navigation/online_map_recorder'
        self.spawn([str(recorder)],{'output_file':str(self.root/'output/map.pcd')})

    def spawn(self,args,params,extra=()):
        log=tempfile.TemporaryFile(mode='w+'); self.logs.append(log)
        command=args+['--ros-args']
        for key,value in params.items(): command+=['-p',key+':='+value]
        command+=list(extra)
        self.processes.append(subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))

    def stop(self):
        for p in self.processes:
            if p.poll() is None: os.killpg(p.pid,signal.SIGINT)
        for p in self.processes:
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL); p.wait(timeout=3)
        for log in self.logs: log.close()

    def publish(self):
        self.ready.publish(Bool(data=self.is_ready))
        if not self.send_sensors: return
        stamp=self.node.get_clock().now().to_msg()
        o=Odometry(); o.header.frame_id='camera_init'; o.header.stamp=stamp
        o.child_frame_id='aft_mapped'; o.pose.pose.orientation.w=1.; o.pose.pose.position.z=.85
        self.odom.publish(o)
        p=self.points.copy(); p[:,:2]-=[1.,1.]
        m=cloud(np.column_stack((p,np.zeros(len(p)))),stamp); m.header.frame_id='camera_init'
        self.scan.publish(m)

    def pump(self,seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until: rclpy.spin_once(self.node,timeout_sec=.03)

    def wait(self,predicate,timeout=15):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            if predicate(): return
            self.pump(.05)
        for log in self.logs:
            log.flush(); log.seek(0); print(log.read()[-4500:])
        self.fail('timed out; status='+str(self.status))

    def call(self,kind,name,request):
        client=self.node.create_client(kind,name)
        self.wait(lambda:client.service_is_ready())
        f=client.call_async(request); self.wait(f.done)
        return f.result()

    def test_online_goals_hazards_route_commands_pause_and_map_save(self):
        self.wait(lambda:self.status.get('accepted_scans',0)>=3 and self.terrain is not None)
        self.assertGreater(self.status['rock_cells'],0); self.assertGreater(self.status['drop_cells'],0)
        self.assertGreater(self.status['unknown_cells'],0)
        self.wait(lambda:self.status.get('goal') is not None)
        self.wait(lambda:self.command is not None and
                  abs(self.command.twist.linear.x)+abs(self.command.twist.angular.z)>.01)
        self.assertAlmostEqual(self.mapped_odom.pose.pose.position.x,1.)
        self.assertAlmostEqual(self.mapped_odom.pose.pose.position.y,1.)
        response=self.call(SetBool,'/survey/set_active',SetBool.Request(data=False))
        self.assertTrue(response.success)
        self.wait(lambda:self.status.get('state')=='PAUSED')
        self.wait(lambda:self.command is not None and abs(self.command.twist.linear.x)+abs(self.command.twist.angular.z)<1e-8)
        # A longer requested leg must bend around both the rock and low ground.
        target=PointStamped(); target.header.frame_id='map'; target.header.stamp=self.node.get_clock().now().to_msg()
        target.point.x=5.; target.point.y=1.0; self.goal.publish(target)
        self.wait(lambda:self.path is not None and len(self.path.poses)>1 and
                  abs(self.path.poses[-1].pose.position.x-5.)<.3)
        route=np.array([[p.pose.position.x,p.pose.position.y] for p in self.path.poses])
        self.assertGreater(np.max(np.abs(route[:,1]-1.)),.5)
        reference=Terrain(self.config)
        for _ in range(3): reference.integrate(self.points,(1,1,0),.85,.85)
        support=reference.support()
        for a,b in zip(route[:-1],route[1:]):
            for f in np.linspace(0,1,max(2,int(np.linalg.norm(a-b)/.025))):
                x,y=reference.indices(a+f*(b-a)); self.assertTrue(support[y,x])
        self.is_ready=False
        self.wait(lambda:self.command is not None and abs(self.command.twist.linear.x)+abs(self.command.twist.angular.z)<1e-8)
        response=self.call(Trigger,'/survey/save',Trigger.Request())
        self.assertTrue(response.success)
        self.wait(lambda:(self.root/'output/map.pcd').exists())
        self.wait(lambda:json.loads((self.root/'output/report.json').read_text()).get('map_saved'))
        header=(self.root/'output/map.pcd').read_bytes()[:500]
        self.assertIn(b'DATA binary',header)
        old_map=(self.root/'output/map.pcd').read_bytes()
        (self.root/'output/map.pcd.tmp').mkdir()
        failed=self.call(Trigger,'/online_map/save',Trigger.Request())
        self.assertFalse(failed.success)
        self.assertEqual((self.root/'output/map.pcd').read_bytes(),old_map)
        self.assertEqual(self.node.count_publishers('/wheeled_nav/cmd_vel'),0)
        self.assertEqual(self.node.count_publishers('/rostoc/status'),0)


class GeometryTest(unittest.TestCase):
    def test_initial_pose_is_body_centre_with_real_nonzero_sensor_lever_arm(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp); c=configuration()
            c['arena']['start_body_xyyaw']=[3.,4.,math.pi/2]
            (root/'config.yaml').write_text(yaml.safe_dump(c))
            rclpy.init(args=['--ros-args','-p','config_path:='+str(root/'config.yaml'),
                            '-p','output_directory:='+str(root/'out')])
            node=None
            try:
                node=SurveyNode()
                m=Odometry(); m.header.frame_id='camera_init'; m.header.stamp=node.get_clock().now().to_msg()
                m.pose.pose.position.x=.5; m.pose.pose.position.y=1.; m.pose.pose.position.z=.9
                m.pose.pose.orientation.z=math.sin(.2/2); m.pose.pose.orientation.w=math.cos(.2/2)
                node.on_odom(m)
                np.testing.assert_allclose(node.body,[3.,4.,math.pi/2],atol=1e-8)
                R,t,z,angle=node.transform
                np.testing.assert_allclose(R.dot([.5,1.])+t,[3.-.20,4.+.30],atol=1e-8)
                self.assertAlmostEqual(.9+z,.85)
                before=node.body
                node.on_odom(m)  # Repeated source stamps cannot move the frame.
                self.assertEqual(node.body,before)
                malformed=PointCloud2(); malformed.point_step=4
                with self.assertRaises(ValueError): cloud_array(malformed)
            finally:
                if node is not None: node.destroy_node()
                rclpy.shutdown()


if __name__=='__main__': unittest.main()
