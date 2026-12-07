#!/usr/bin/env python3
"""Reveal new terrain along actual C++ A* paths, with no hardware or ROS traffic."""
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np
from ament_index_python.packages import get_package_prefix
from test_survey_core import configuration
from survey_core import Terrain, Survey


class CoverageReplay(unittest.TestCase):
    def test_finish_observed_area_with_rock_and_drop_detours(self):
        c=configuration(); c['arena']['bounds']=[0.,0.,8.,6.]
        c['survey'].update(lane_spacing=1.5,waypoint_spacing=1.,frontier_step=2.,target_coverage=.99)
        c['terrain'].update(max_range=2.5)
        terrain=Terrain(c); mission=Survey(c)
        truth=np.column_stack((terrain.x.ravel(),terrain.y.ravel(),np.zeros(terrain.state.size)))
        rocks=(truth[:,0]>3.)&(truth[:,0]<3.6)&(truth[:,1]>.6)&(truth[:,1]<2.)
        drops=(truth[:,0]>5.)&(truth[:,0]<5.7)&(truth[:,1]>2.8)&(truth[:,1]<3.8)
        truth[rocks,2]=.3; truth[drops,2]=-.3
        pose=(1.,1.,0.); now=10.; goals=[]; failures=0; travelled=0.
        executable=Path(get_package_prefix('wheeled_hybrid_nav'))/'lib/wheeled_hybrid_nav/hybrid_plan_csv'
        def observe():
            # Ideal dense returns inside lidar range; observed negative terrain
            # is included. This is a coverage/planner test, not a sensor model.
            for _ in range(3):
                self.assertTrue(terrain.integrate(truth,pose,.85,.85))
        with tempfile.TemporaryDirectory(prefix='survey_replay_') as temporary:
            root=Path(temporary); (root/'obstacles.csv').write_text('')
            for iteration in range(100):
                observe()
                goal=mission.select(terrain,pose,now)
                if goal is None:
                    if mission.state=='COVERAGE_REACHED': break
                    now+=31.; continue
                goals.append(goal)
                np.savetxt(root/'terrain.csv',terrain.cloud(),fmt='%.6f',delimiter=',')
                args=[str(executable),str(root/'terrain.csv'),str(root/'obstacles.csv'),
                      *map(str,pose),str(goal[0]),str(goal[1]),'0',str(root/'plan.json'),
                      '--algorithm','astar2d','--resolution','.1','--support-fill','0',
                      '--radius','.26','--allow-spin','1','--allow-reverse','0']
                result=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=8)
                report=json.loads((root/'plan.json').read_text())
                if result.returncode:
                    failures+=1; now+=c['survey']['goal_timeout']+1
                    mission.select(terrain,pose,now,report['status']); continue
                path=report['path']
                for a,b in zip(path[:-1],path[1:]):
                    aa=np.array([a['x'],a['y']]); bb=np.array([b['x'],b['y']]); length=np.linalg.norm(bb-aa)
                    travelled+=float(length)
                    for u in np.linspace(0,1,max(2,int(math.ceil(length/.15))+1)):
                        xy=aa+(bb-aa)*u
                        # Verify ground at dense samples against the producer's
                        # support mask, not merely the solver's own pass/fail.
                        ix,iy=terrain.indices(xy)
                        self.assertTrue(terrain.support()[iy,ix],(xy,report['status']))
                        pose=(float(xy[0]),float(xy[1]),b['yaw']); now+=.2
                        observe()
                now+=1.
            summary={'state':mission.state,'coverage':terrain.coverage_fraction(),'goals':len(goals),
                     'failed_plans':failures,'travelled_m':travelled,'iterations':iteration+1,
                     'rock_cells':int((terrain.state==1).sum()),'drop_cells':int((terrain.state==2).sum())}
            print('SURVEY_REPLAY '+json.dumps(summary),flush=True)
            self.assertEqual(mission.state,'COVERAGE_REACHED',summary)
            self.assertGreater(summary['rock_cells'],0); self.assertGreater(summary['drop_cells'],0)
            self.assertLess(failures,3)


if __name__=='__main__': unittest.main()
