#!/usr/bin/env python3
"""Pure transport-contract tests: no ROS import, DDS or robot interfaces."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as Object
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('shared_contract', ROOT / 'scripts/shared_obstacle_contract.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def cloud(stamp_ns, points=(), healthy=True):
    values = np.asarray(points, dtype='<f4').reshape(-1, 4)
    return Object(header=Object(frame_id='map', stamp=Object(
        sec=stamp_ns // 1000000000, nanosec=stamp_ns % 1000000000)),
        height=int(healthy), width=len(values), point_step=16, row_step=len(values) * 16,
        is_bigendian=False, fields=[Object(name=name, offset=index * 4, datatype=7, count=1)
                                   for index, name in enumerate(('x', 'y', 'z', 'intensity'))],
        data=values.tobytes())


class SharedObstacleContractTest(unittest.TestCase):
    def setUp(self):
        self.now = 200000000000
        self.state = module.SharedObstacleSnapshot()

    def test_geometry_and_labels_preserved_without_voxelization(self):
        points = [(.68123, -.01987, .51234, 1.), (.69991, .00001, .52345, 1.)]
        self.assertTrue(self.state.observe(cloud(self.now, points), self.now, 10.))
        np.testing.assert_array_equal(self.state.points, np.asarray(points, np.float32))
        self.assertTrue(self.state.healthy(self.now + 100000000, 10.1))

    def test_valid_empty_snapshot_clears_only_when_explicitly_healthy(self):
        self.state.observe(cloud(self.now, [(1., 0., .5, 1.)]), self.now, 10.)
        self.assertTrue(self.state.observe(cloud(self.now + 1), self.now + 1, 10.1))
        self.assertEqual(self.state.points.shape, (0, 4))
        self.assertTrue(self.state.healthy(self.now + 1, 10.1))

    def test_unhealthy_envelope_retains_cache_but_cannot_be_consumed(self):
        self.state.observe(cloud(self.now, [(1., 0., .5, 1.)]), self.now, 10.)
        self.assertFalse(self.state.observe(cloud(self.now + 1, healthy=False), self.now + 1, 10.1))
        self.assertEqual(len(self.state.points), 1)
        self.assertFalse(self.state.healthy(self.now + 1, 10.1))
        self.assertFalse(self.state.observe(cloud(self.now), self.now + 2, 10.2))
        self.assertTrue(self.state.observe(cloud(self.now + 3), self.now + 3, 10.3))

    def test_loss_does_not_turn_into_an_empty_free_observation(self):
        self.state.observe(cloud(self.now, [(1., 0., .5, 1.)]), self.now, 10.)
        self.assertFalse(self.state.healthy(self.now + 500000001, 10.5001))
        self.assertEqual(len(self.state.points), 1)
        self.assertFalse(self.state.healthy(self.now + 1, 10.1))

    def test_replayed_and_future_samples_fail_closed(self):
        self.state.observe(cloud(self.now), self.now, 10.)
        self.assertFalse(self.state.observe(cloud(self.now), self.now + 1, 10.1))
        self.assertFalse(self.state.observe(cloud(self.now + 50000001), self.now, 10.2))
        self.assertTrue(self.state.observe(cloud(self.now + 2), self.now + 2, 10.3))

    def test_reset_fences_inflight_pre_reset_map_points(self):
        self.state.observe(cloud(self.now), self.now, 10.)
        self.state.reset(self.now + 100)
        self.assertFalse(self.state.observe(cloud(self.now + 50), self.now + 101, 10.1))
        self.assertTrue(self.state.observe(cloud(self.now + 101), self.now + 101, 10.2))

    def test_free_or_reflectance_intensity_is_not_accepted_as_obstacle(self):
        for value in (0., .2, .9, 100.):
            sample = cloud(self.now, [(1., 0., .5, value)])
            self.assertFalse(module.SharedObstacleSnapshot().observe(sample, self.now, 10.))

    def test_nonfinite_point_does_not_silently_disappear(self):
        sample = cloud(self.now, [(float('nan'), 0., .5, 1.)])
        self.assertFalse(self.state.observe(sample, self.now, 10.))

    def test_malformed_schema_and_unhealthy_payload_rejected_before_read(self):
        changes = ({'point_step': 20}, {'row_step': 15}, {'data': b''},
                   {'height': 2}, {'is_bigendian': True})
        for change in changes:
            sample = cloud(self.now, [(1., 0., .5, 1.)])
            for name, value in change.items():
                setattr(sample, name, value)
            self.assertFalse(module.SharedObstacleSnapshot().observe(sample, self.now, 10.))
        sample = cloud(self.now, [(1., 0., .5, 1.)], healthy=False)
        self.assertFalse(self.state.observe(sample, self.now, 10.))


if __name__ == '__main__':
    unittest.main()
