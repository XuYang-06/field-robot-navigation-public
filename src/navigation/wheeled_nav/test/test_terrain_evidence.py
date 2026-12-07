import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from wheeled_nav.terrain_evidence import negative_terrain


class NegativeTerrainTest(unittest.TestCase):
    def setUp(self):
        self.y,self.x=np.mgrid[:61,:81]*.1
        self.valid=np.ones(self.x.shape,dtype=bool)

    def test_flat_and_open_ramp_are_not_craters(self):
        for z in (np.zeros_like(self.x), .20*self.x, -.20*self.x):
            self.assertFalse(negative_terrain(z,self.valid,.1).any())

    def test_step_marks_both_edges(self):
        z=np.where(self.x<4,0.,-.3)
        h=negative_terrain(z,self.valid,.1)
        self.assertTrue(h[30,39]); self.assertTrue(h[30,40])
        self.assertFalse(h[30,10]); self.assertFalse(h[30,70])

    def test_steep_ramp_is_untraversable_without_a_vertical_step(self):
        z=-.6*self.x
        self.assertTrue(negative_terrain(z,self.valid,.1)[10:-10,10:-10].all())

    def test_gentle_closed_bowl_detected_by_spill_depth(self):
        z=-.3*np.maximum(0,1-((self.x-4)**2+(self.y-3)**2)/4)
        h=negative_terrain(z,self.valid,.1)
        self.assertTrue(h[30,40]); self.assertFalse(h[10,10])
        self.assertLess(np.abs(np.diff(z,axis=1)).max(),.04)

    def test_unknown_is_not_a_rim_or_ground(self):
        z=np.zeros_like(self.x); valid=self.valid.copy(); valid[20:40,30:50]=False
        z[~valid]=np.nan
        self.assertFalse(negative_terrain(z,valid,.1).any())
        self.assertFalse(negative_terrain(z,np.zeros_like(valid),.1).any())

    def test_sparse_flat_and_nan_do_not_create_obstacles(self):
        valid=self.valid.copy(); valid[::2,::3]=False
        z=np.zeros_like(self.x); z[~valid]=np.inf
        self.assertFalse(negative_terrain(z,valid,.1).any())
        for shape in ((1,1),(2,2)):
            self.assertFalse(negative_terrain(np.zeros(shape),np.ones(shape,bool),.1).any())


if __name__=='__main__':
    unittest.main()
