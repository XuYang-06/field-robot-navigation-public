"""Actual terrain node -> native planner, isolated and without follower/USB."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
import numpy as np

os.environ.update(ROS_DOMAIN_ID='194',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
for key in ('CYCLONEDDS_URI','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    os.environ.pop(key,None)
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from geometry_msgs.msg import PointStamped,PoseWithCovarianceStamped
from nav_msgs.msg import GridCells,OccupancyGrid,Odometry,Path as NavPath
from std_msgs.msg import Bool
from wheeled_nav.terrain_hazards_node import TerrainHazards
from wheeled_nav.cloud_io import cloud


class TerrainROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node=TerrainHazards(); self.addCleanup(self.node.destroy_node)
        retained=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grids={}; self.circles={}; self.path=None
        self.node.create_subscription(OccupancyGrid,'/hybrid_astar/costmap',lambda m:self.grids.__setitem__((m.header.stamp.sec,m.header.stamp.nanosec),m),retained)
        self.node.create_subscription(GridCells,'/hybrid_astar/collision_obstacles',lambda m:self.circles.__setitem__((m.header.stamp.sec,m.header.stamp.nanosec),m),retained)
        self.node.create_subscription(NavPath,'/hybrid_astar/path',lambda m:setattr(self,'path',m),retained)
        self.goal=self.node.create_publisher(PointStamped,'/go2_ground_nav/clicked_goal',10)
        self.odom=self.node.create_publisher(Odometry,'/state_estimation',10)
        self.ready=self.node.create_publisher(Bool,'/localization_ready',10)
        self.node.create_timer(.1,self.inputs)
        self.log=tempfile.TemporaryFile(mode='w+'); self.addCleanup(self.log.close)
        executable=os.environ.get('HYBRID_PLANNER_EXEC',str(Path(get_package_prefix('wheeled_hybrid_nav'))/'lib/wheeled_hybrid_nav/hybrid_planner'))
        self.process=subprocess.Popen([str(executable),'--ros-args','-p','planning_algorithm:=astar2d',
            '-p','static_map_only:=true','-p','planning_radius:=0.26',
            '-r','/far_pcd_terrain_adapter/terrain_cloud:=/wheeled_nav/planning_terrain'],
            stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
        self.addCleanup(self.stop)
        y,x=np.mgrid[-4.:4.:.1,-2.:8.:.1]
        self.floor=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size),np.zeros(x.size)))
        self.wait(lambda:self.node.output.get_subscription_count()>0 and self.goal.get_subscription_count()>0)

    def stop(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid,signal.SIGINT)
            try:self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid,signal.SIGKILL); self.process.wait(timeout=3)

    def pump(self,seconds=.1):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(self.node,timeout_sec=.01)

    def wait(self,predicate,timeout=12):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end and self.process.poll() is None:
            self.pump()
        if not predicate():
            self.log.seek(0);self.fail(self.log.read())

    def inputs(self):
        m=Odometry();m.header.frame_id='map';m.header.stamp=self.node.get_clock().now().to_msg()
        m.pose.pose.position.x=.30;m.pose.pose.position.y=.20;m.pose.pose.position.z=.85
        m.pose.pose.orientation.w=1.
        self.node.on_odom(m);self.odom.publish(m)
        self.node.on_ready(Bool(data=True));self.ready.publish(Bool(data=True))

    def source(self,points):
        self.node.on_source(cloud(points,self.node.get_clock().now().to_msg()));self.node.tick()
        self.wait(lambda:bool(self.grids))

    def send_goal(self):
        m=PointStamped();m.header.frame_id='map';m.header.stamp=self.node.get_clock().now().to_msg()
        m.point.x=6.;m.point.y=0.;self.goal.publish(m)
        self.wait(lambda:self.path is not None and len(self.path.poses)>0)

    def test_live_pit_overrides_static_free_ground_and_native_route_detours(self):
        self.source(self.floor);self.send_goal()
        self.assertLess(max(abs(p.pose.position.y) for p in self.path.poses),.2)
        pit=self.floor.copy(); pit[(pit[:,0]>2.6)&(pit[:,0]<3.4)&(abs(pit[:,1])<.5),2]=-.3
        old=cloud(pit,self.node.get_clock().now().to_msg());old.header.stamp.sec-=3
        self.node.on_scan(old);self.assertFalse(self.node.terrain.negative.any())
        for _ in range(3):
            self.pump(.55);self.inputs()
            self.node.on_scan(cloud(pit,self.node.get_clock().now().to_msg()));self.node.tick()
        self.assertTrue(self.node.terrain.negative.any())
        self.wait(lambda:self.path is not None and max((abs(p.pose.position.y) for p in self.path.poses),default=0)>.8)
        for _ in range(3):
            self.pump(.55);self.inputs();self.node.on_scan(cloud(self.floor,self.node.get_clock().now().to_msg()))
        self.assertTrue(self.node.terrain.negative.any())
        common=self.grids.keys()&self.circles.keys(); self.assertTrue(common)
        grid=self.grids[max(common)]; circles=self.circles[max(common)]
        self.assertTrue(any(p.z<-.2 for p in circles.cells))
        x=int((3-grid.info.origin.position.x)/grid.info.resolution)
        y=int((.7-grid.info.origin.position.y)/grid.info.resolution)
        self.assertEqual(grid.data[y*grid.info.width+x],-1)
        reset=PoseWithCovarianceStamped();reset.header.frame_id='map';self.node.reset(reset)
        self.assertFalse(self.node.terrain.negative.any())
        self.assertEqual(self.node.count_publishers('/wheeled_nav/cmd_vel'),0)

    def test_static_bowl_without_live_scan_and_invalid_message(self):
        bowl=self.floor.copy()
        bowl[:,2]=-.35*np.maximum(0,1-((bowl[:,0]-3)**2+bowl[:,1]**2)/1.5**2)
        self.source(bowl)
        self.assertTrue(self.node.static_mask.any())
        self.assertFalse(self.node.terrain.negative.any())
        self.send_goal()
        self.assertGreater(max(abs(p.pose.position.y) for p in self.path.poses),1.)
        digest=self.node.digest
        bad=cloud(self.floor,self.node.get_clock().now().to_msg());bad.fields[3].offset=bad.point_step
        with self.assertRaises(ValueError):self.node.load_source(bad)
        self.assertEqual(self.node.digest,digest)
        huge=self.floor.copy();huge[:,:2]=1e30
        with self.assertRaises(ValueError):self.node.load_source(cloud(huge,self.node.get_clock().now().to_msg()))
        self.assertEqual(self.node.digest,digest)


if __name__=='__main__':unittest.main()
