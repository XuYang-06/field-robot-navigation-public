#!/usr/bin/env python3
"""Check compressed RViz geometry preserves exact occupied/free cell extents."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker

source = Path(__file__).resolve().parents[4] / "scripts/pcd_navigation_interactive_sim.py"
spec = importlib.util.spec_from_file_location("pcd_sim_visuals", source)
simulation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(simulation)


class GridVisualTest(unittest.TestCase):
    def setUp(self):
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = "map"
        self.grid.info.resolution = .1
        self.grid.info.width, self.grid.info.height = 31, 23
        self.grid.info.origin.position.x = -4.1
        self.grid.info.origin.position.y = 2.8
        self.grid.info.origin.orientation.z = .6
        self.grid.info.origin.orientation.w = .8
        self.messages = []
        self.node = SimpleNamespace(grid_message=self.grid, grid_visual_key=None, floor=-.625,
                                    grid_marker_pub=SimpleNamespace(publish=self.messages.append))

    def publish(self):
        simulation.InteractivePcdSimulation.publish_grid_markers(self.node, self.grid.header.stamp)

    def assert_exact_coverage(self, cells):
        for marker, state in zip(self.messages[-1].markers, (100, 0)):
            self.assertEqual(marker.type, Marker.TRIANGLE_LIST)
            self.assertEqual(marker.pose.orientation, self.grid.info.origin.orientation)
            self.assertEqual(marker.pose.position.x, self.grid.info.origin.position.x)
            self.assertEqual(marker.pose.position.y, self.grid.info.origin.position.y)
            coverage = np.zeros(cells.shape, dtype=np.int32)
            r = self.grid.info.resolution
            for i in range(0, len(marker.points), 6):
                corners = marker.points[i:i+6]
                left, right = (round(v/r) for v in (min(p.x for p in corners), max(p.x for p in corners)))
                bottom, top = (round(v/r) for v in (min(p.y for p in corners), max(p.y for p in corners)))
                self.assertEqual(top-bottom, 1)
                coverage[bottom:top, left:right] += 1
            np.testing.assert_array_equal(coverage, (cells == state).astype(np.int32))

    def test_random_cells_and_cache(self):
        rng = np.random.RandomState(42)
        for _ in range(12):
            cells = rng.choice([-1, 0, 100], size=(23, 31)).astype(np.int8)
            self.grid.data = cells.ravel().tolist()
            self.publish()
            self.assert_exact_coverage(cells)
            count = len(self.messages)
            self.grid.header.stamp.sec += 1
            self.publish()
            self.assertEqual(len(self.messages), count, "timestamps must not invalidate geometry cache")

    def test_full_rows_empty_and_origin_change(self):
        for state in (0, 100, -1):
            cells = np.full((23, 31), state, dtype=np.int8)
            self.grid.data = cells.ravel().tolist()
            self.publish()
            self.assert_exact_coverage(cells)
            self.assertLessEqual(sum(len(m.points) for m in self.messages[-1].markers), 23*6)
        count = len(self.messages)
        self.grid.info.origin.position.x += .02
        self.publish()
        self.assertEqual(len(self.messages), count+1)
        self.node.floor += .1
        self.publish()
        self.assertEqual(len(self.messages), count+2)

    def test_malformed_grid_ignored(self):
        self.grid.data = [0]
        self.publish()
        self.assertEqual(self.messages, [])
        self.assertIsNone(self.node.grid_visual_key)


if __name__ == "__main__":
    unittest.main()
