#!/usr/bin/env python3
"""Exercise the full launch in a private domain with sensors/USB disabled."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
import yaml
os.environ['ROS_DOMAIN_ID']='202'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['RMW_IMPLEMENTATION']='rmw_fastrtps_cpp'
import rclpy
from std_msgs.msg import String
from test_survey_core import configuration


class LaunchTest(unittest.TestCase):
    def test_preview_launch_starts_all_nodes_without_final_control_or_usb(self):
        root=Path(__file__).resolve().parents[4]
        with tempfile.TemporaryDirectory(prefix='survey_launch_') as temporary:
            folder=Path(temporary); (folder/'config.yaml').write_text(yaml.safe_dump(configuration()))
            with (folder/'launch.log').open('w+') as log:
                process=subprocess.Popen(['ros2','launch',str(root/'scripts/wheeled_survey.launch.py'),
                    'config:='+str(folder/'config.yaml'),'output_directory:='+str(folder/'out'),
                    'enable_motion:=false','start_sensors:=false','start_rviz:=false'],
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                rclpy.init(); node=rclpy.create_node('survey_launch_observer'); statuses=[]
                node.create_subscription(String,'/rostoc/status',lambda m:statuses.append(json.loads(m.data)),10)
                try:
                    deadline=time.monotonic()+20
                    expected={'task1_survey','hybrid_planner','hybrid_follower','online_map_recorder',
                              'online_mapping_health_monitor','wheeled_command_gate'}
                    while (time.monotonic()<deadline and process.poll() is None and
                           (not statuses or not expected.issubset(set(node.get_node_names())) or
                            not node.count_publishers('/wheeled_nav/cmd_vel_checked'))):
                        rclpy.spin_once(node,timeout_sec=.1)
                    log.flush(); log.seek(0); output=log.read()
                    self.assertIsNone(process.poll(),output)
                    self.assertTrue(statuses,output)
                    self.assertTrue(statuses[-1]['dry_run'])
                    self.assertEqual(node.count_publishers('/wheeled_nav/cmd_vel'),0)
                    self.assertGreaterEqual(node.count_publishers('/wheeled_nav/cmd_vel_checked'),1)
                    names=set(node.get_node_names())
                    for name in expected:
                        self.assertIn(name,names,output)
                    # Every launch child is in this process group; none may own
                    # a real serial endpoint during the preview run.
                    for proc in Path('/proc').iterdir():
                        if not proc.name.isdigit(): continue
                        try:
                            if os.getpgid(int(proc.name))!=process.pid: continue
                            for fd in (proc/'fd').iterdir():
                                target=os.readlink(str(fd))
                                self.assertFalse(target.startswith(('/dev/ttyACM','/dev/ttyUSB')),target)
                        except (ProcessLookupError,FileNotFoundError,PermissionError):
                            pass
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid,signal.SIGINT)
                    try: process.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL); process.wait(timeout=3)
                    node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': unittest.main()
