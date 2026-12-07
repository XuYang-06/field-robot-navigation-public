import importlib.util
from pathlib import Path
import unittest
import numpy as np

spec = importlib.util.spec_from_file_location('geometry',
    Path(__file__).resolve().parents[1]/'wheeled_nav/truss_geometry.py')
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)


class TrussGeometryTest(unittest.TestCase):
    def setUp(self):
        self.camera = np.eye(4)
        self.camera[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
        self.camera[:3, 3] = [.17, .08, .6]
        self.truss = np.diag([-1., -1., 1., 1.])
        self.truss[:3, 3] = [1.3, .2, 0.]
        self.anchors = {2: np.eye(4), 6: np.eye(4)}
        self.anchors[2][:3, 3] = [0., .3, .5]
        self.anchors[6][:3, 3] = [.04, -.3, .35]
        self.anchors[6][:3, :3] = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
        self.observed = {i: np.linalg.inv(self.camera) @ self.truss @ t
                         for i, t in self.anchors.items()}

    def test_ten_cm_is_front_edge_clearance(self):
        pose = g.parking_pose(.29, .10)
        self.assertAlmostEqual(pose[0, 3], .39)
        np.testing.assert_allclose(pose[:3, 0], [-1, 0, 0])

    def test_non_coplanar_markers_and_offset_camera(self):
        target, ids = g.target_from_markers(self.observed, self.anchors, self.camera, .29)
        self.assertEqual(ids, [2, 6])
        np.testing.assert_allclose(target, self.truss @ g.parking_pose(.29, .1), atol=1e-9)
        np.testing.assert_allclose(target[:2, 3], [.91, .2], atol=1e-9)

    def test_unrelated_marker_is_ignored(self):
        self.observed[49] = np.eye(4)
        _, ids = g.target_from_markers(self.observed, self.anchors, self.camera, .29)
        self.assertEqual(ids, [2, 6])

    def test_wrong_id_or_changed_mount_is_rejected(self):
        self.observed[6][0, 3] += .2
        with self.assertRaisesRegex(ValueError, 'disagree'):
            g.target_from_markers(self.observed, self.anchors, self.camera, .29)

    def test_missing_geometry_cannot_create_parking_pose(self):
        with self.assertRaises(ValueError):
            g.parking_pose(None, .1)
        with self.assertRaises(ValueError):
            g.target_from_markers({}, self.anchors, self.camera, .29)

    def test_reflection_and_bad_homogeneous_transform_are_rejected(self):
        for bad in (np.diag([-1., 1., 1., 1.]), np.zeros((4, 4))):
            with self.assertRaises(ValueError):
                g.rigid(bad)


if __name__ == '__main__':
    unittest.main()
