#!/usr/bin/env python3
import copy
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from survey_core import Terrain, Survey, rectangle_spiral, validate_config


def configuration():
    with (Path(__file__).resolve().parents[1]/'config/task1_survey.yaml').open() as f:
        c=yaml.safe_load(f)
    c['arena'].update(bounds=[0.,0.,12.,8.],start_body_xyyaw=[1.,1.,0.],start_support_radius=.7)
    c['survey'].update(boundary_inset=1.,lane_spacing=2.,waypoint_spacing=1.)
    return c


def scene(terrain, rock=True, drop=True, hole=True, slope=0.):
    p=np.column_stack((terrain.x.ravel(),terrain.y.ravel(),slope*terrain.x.ravel()))
    stone=(p[:,0]>2.5)&(p[:,0]<3.)&(p[:,1]>.8)&(p[:,1]<1.5)
    pit=(p[:,0]>3.5)&(p[:,0]<4.2)&(p[:,1]>.8)&(p[:,1]<1.5)
    missing=(p[:,0]>2.)&(p[:,0]<2.8)&(p[:,1]>2.3)&(p[:,1]<3.1)
    if rock: p[stone,2]+=.3
    if drop: p[pit,2]-=.3
    return p[~missing] if hole else p


class SurveyCoreTest(unittest.TestCase):
    def setUp(self):
        self.c=configuration(); self.t=Terrain(self.c)

    def scan(self,points=None,body=(1.,1.,0.),z=.85):
        for _ in range(3):
            self.assertTrue(self.t.integrate(scene(self.t) if points is None else points,body,z,.85))

    def cell(self,x,y):
        ix,iy=self.t.indices([x,y]); return iy,ix

    def test_missing_start_cannot_run_but_template_can_be_checked(self):
        c=copy.deepcopy(self.c); c['arena']['start_body_xyyaw']=None
        with self.assertRaises(ValueError): validate_config(c)
        validate_config(c,require_start=False)
        for path,key,val in [('terrain','resolution',float('nan')),('terrain','ground_confirmations',2.2),
                            ('survey','target_coverage',1.1),('terrain','drop_height',.01)]:
            c=copy.deepcopy(self.c); c[path][key]=val
            with self.assertRaises(ValueError): validate_config(c)

    def test_spiral_covers_centre_stays_inside_and_has_short_connectors(self):
        p=rectangle_spiral([0,0,60,30],1,3,1.5)
        self.assertTrue(((p>0)&(p<[60,30])).all())
        self.assertLessEqual(np.linalg.norm(np.diff(p,axis=0),axis=1).max(),1.5+1e-8)
        self.assertLess(np.abs(p[:,1]-15).min(),.1)
        self.assertGreater(len(p),250)

    def test_rocks_drops_and_absent_returns_are_distinct_and_avoided(self):
        self.scan()
        self.assertEqual(self.t.state[self.cell(2.75,1.15)],Terrain.ROCK)
        self.assertEqual(self.t.state[self.cell(3.75,1.15)],Terrain.DROP)
        self.assertEqual(self.t.state[self.cell(2.45,2.65)],Terrain.UNKNOWN)
        support=self.t.support()
        for xy in [(2.75,1.15),(3.75,1.15),(2.45,2.65),(2.,2.3),(.15,1.)]:
            self.assertFalse(support[self.cell(*xy)])
        self.assertTrue(support[self.cell(1.,1.)])
        self.assertTrue(support[self.cell(1.,4.)])

    def test_no_returns_do_not_clear_obstacles_and_one_floor_scan_is_not_enough(self):
        self.scan()
        self.assertFalse(self.t.integrate([], (1,1,0),.85,.85))
        self.assertEqual(self.t.state[self.cell(2.75,1.15)],Terrain.ROCK)
        floor=scene(self.t,rock=False,drop=False)
        self.t.integrate(floor,(1,1,0),.85,.85)
        self.assertEqual(self.t.state[self.cell(2.75,1.15)],Terrain.ROCK)
        self.scan(floor)
        self.assertEqual(self.t.state[self.cell(2.75,1.15)],Terrain.GROUND)

    def test_slope_is_not_a_wall_and_impossible_slope_has_no_support(self):
        points=scene(self.t,False,False,False,slope=.07)
        self.scan(points,z=.92)
        self.assertEqual(self.t.state[self.cell(4.,1.)],Terrain.GROUND)
        self.assertLess(np.count_nonzero(self.t.state>0),3)
        t=Terrain(self.c)
        self.assertFalse(t.integrate(scene(t,False,False,False,slope=.7),(1,1,0),1.55,.85))
        self.assertFalse(t.seen.any())

    def test_unsupported_ground_and_start_patch_do_not_count_as_coverage(self):
        self.assertEqual(self.t.coverage_fraction(),0)
        self.assertTrue(self.t.support()[self.cell(1,1)])
        self.scan()
        self.assertGreater(self.t.coverage_fraction(),.1)
        self.assertLess(self.t.coverage_fraction(),.9)
        self.assertFalse(self.t.seen[self.cell(2.45,2.65)])

    def test_returned_hazard_overrides_initial_support_patch(self):
        p=scene(self.t,False,False,False)
        p[np.linalg.norm(p[:,:2]-[1.1,1.1],axis=1)<.12,2]=-.3
        self.scan(p)
        self.assertFalse(self.t.support()[self.cell(1.,1.)])

    def test_ground_requires_repeated_observation(self):
        p=scene(self.t,False,False,False)
        self.t.integrate(p,(1,1,0),.85,.85)
        self.assertEqual(self.t.state[self.cell(1.,3.)],Terrain.UNKNOWN)
        self.scan(p)
        self.assertEqual(self.t.state[self.cell(1.,3.)],Terrain.GROUND)

    def test_goal_commitment_no_per_scan_switching(self):
        self.scan(); s=Survey(self.c)
        a=s.select(self.t,(1,1,0),10)
        self.assertIsNotNone(a)
        for now in range(11,20):
            self.assertEqual(a,s.select(self.t,(1,1,0),now,'PATH_RETAINED'))
        self.assertTrue(self.t.support()[self.cell(*a)])

    def test_blocked_goal_cooldown_and_unknown_never_marked_complete(self):
        self.scan(); s=Survey(self.c)
        a=s.select(self.t,(1,1,0),10)
        self.assertEqual(a,s.select(self.t,(1,1,0),11,'NO_PATH'))
        b=s.select(self.t,(1,1,0),20,'NO_PATH')
        self.assertNotEqual(a,b)
        self.assertNotEqual(s.state,'COVERAGE_REACHED')

    def test_all_observed_saves_completion_without_driving_every_guide(self):
        self.t.seen[:]=True
        s=Survey(self.c); self.assertIsNone(s.select(self.t,(1,1,0),10))
        self.assertEqual(s.state,'COVERAGE_REACHED')

    def test_assignment_only_counts_assigned_region(self):
        self.c['assignment']['bounds']=[0.,0.,6.,8.]
        validate_config(self.c)
        self.t=Terrain(self.c); self.t.seen[:,:60]=True
        self.assertEqual(self.t.coverage_fraction(),1.)
        s=Survey(self.c); self.assertLess(s.route[:,0].max(),6.)
        self.c['assignment']['bounds']=[0.,0.,20.,8.]
        with self.assertRaises(ValueError): validate_config(self.c)

    def test_no_ground_plane_from_single_wall(self):
        p=np.column_stack((np.ones(100),np.linspace(0,4,100),np.linspace(-1,1,100)))
        self.assertFalse(self.t.integrate(p,(1,1,0),.85,.85))
        self.assertEqual(self.t.accepted_scans,0)

    def test_a_visible_pit_bottom_alone_cannot_become_the_ground_plane(self):
        p=scene(self.t,False,False,False); p[:,2]=-.14
        self.assertFalse(self.t.integrate(p,(1,1,0),.85,.85))
        self.assertFalse(self.t.seen.any())

    def test_confirmed_drop_survives_new_ground_fit_and_uses_negative_label(self):
        self.scan()
        cell=self.cell(3.75,1.15)
        self.assertTrue(self.t.negative[cell])
        self.scan(scene(self.t,False,False,False))
        self.assertEqual(self.t.state[cell],Terrain.DROP)
        self.assertFalse(self.t.support()[cell])
        self.assertTrue((self.t.cloud()[:,3]==-2).any())


if __name__=='__main__':
    unittest.main()
