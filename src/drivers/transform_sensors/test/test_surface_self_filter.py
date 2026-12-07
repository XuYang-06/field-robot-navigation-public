"""Pure frozen-surface geometry checks; no ROS graph or device access."""
from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np


SPEC = importlib.util.spec_from_file_location(
    "surface_mask_under_test",
    Path(__file__).resolve().parents[1] / "transform_sensors/surface_self_filter.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
SurfaceVoxelMask = MODULE.SurfaceVoxelMask


class SurfaceMaskTests(unittest.TestCase):
    @staticmethod
    def fixture():
        return {"schema_version": 1, "frame_id": "body", "resolution": .02,
                "origin": [-1., -1., -.85], "shape": [100, 100, 100],
                "mount": {"rpy": [-3.1, -1.15, 0.], "translation": [0., 0., 0.]},
                "voxels": [[50, 40, 20], [54, 40, 20]],
                "metadata": {"online_learning": False}}

    def load(self, document):
        return SurfaceVoxelMask(document, "body", [-3.1, -1.15, 0.], [0., 0., 0.])

    def test_sparse_cells_leave_gap_neighbours_ground_and_extreme_inputs(self):
        mask = self.load(self.fixture())
        origin = np.asarray(self.fixture()["origin"])
        indices = np.asarray([[50, 40, 20], [54, 40, 20], [52, 40, 20],
                              [49, 40, 20], [50, 39, 20], [50, 40, 19],
                              [55, 40, 20], [54, 41, 20], [54, 40, 21]])
        points = origin + (indices + .5) * .02
        points = np.vstack((points, [0., 0., -.85], [1e308, 0., 0.],
                            [-1e308, 0., 0.], [np.nan, 0., 0.], [0., np.inf, 0.]))
        with np.errstate(over="raise", invalid="raise"):
            actual = mask.contains(points)
        np.testing.assert_array_equal(actual, [True, True] + [False] * (len(points)-2))
        self.assertEqual(mask.contains(np.empty((0, 3))).shape, (0,))

    def test_membership_matches_exact_voxel_set_for_random_points(self):
        rng = np.random.RandomState(20261020)
        document = self.fixture()
        document.update(origin=[-.23, .11, -.85], shape=[9, 7, 11])
        document["voxels"] = (rng.uniform(size=(100, 3)) * document["shape"]).astype(int).tolist()
        mask = self.load(document)
        origin = np.asarray(document["origin"])
        points = origin + (rng.uniform(size=(10000, 3)) * (np.asarray(document["shape"])+2)-1) * .02
        expected_keys = set(map(tuple, document["voxels"]))
        expected = [tuple(np.floor((p-origin)/.02).astype(int)) in expected_keys for p in points]
        np.testing.assert_array_equal(mask.contains(points), expected)

    def test_integer_codes_do_not_alias_outside_rows_or_negative_cells(self):
        document = self.fixture()
        document.update(origin=[0., 0., 0.], shape=[3, 4, 5],
                        voxels=[[1, 0, 0], [0, 1, 0]])
        mask = self.load(document)
        # Unchecked linear encoding would alias these invalid indices.
        indices = np.asarray([[1, 0, 0], [0, 1, 0], [0, 4, 0],
                              [0, 0, 5], [1, -4, 5], [-1, 4, 5]])
        np.testing.assert_array_equal(mask.contains((indices+.5)*.02),
                                      [True, True, False, False, False, False])
        # Upper grid faces are exclusive; the adjacent .02 voxel is separate.
        np.testing.assert_array_equal(mask.contains([[.02, 0., 0.], [.04, 0., 0.],
                                                     [.06, 0., 0.], [0., .08, 0.]]),
                                      [True, False, False, False])

    def test_bad_schema_bounds_indices_and_fingerprints_fail_closed(self):
        invalid = []
        for key, value in (("schema_version", True), ("schema_version", 2),
                           ("frame_id", "map"), ("resolution", .03), ("resolution", True),
                           ("origin", [0., np.nan, 0.]), ("origin", [1e308]*3),
                           ("shape", [100, 100, 0]), ("shape", [100, 100, True]),
                           ("shape", [2**31, 1, 1]), ("shape", [1., 2, 3]),
                           ("voxels", []), ("voxels", [[1, 2, 100]]),
                           ("voxels", [[-1, 2, 3]]), ("voxels", [[True, 2, 3]]),
                           ("voxels", [[1., 2, 3]]), ("voxels", [[1, 2]]),
                           ("mount", None)):
            changed = self.fixture()
            changed[key] = value
            invalid.append((key, changed))
        for key in ("rpy", "translation"):
            changed = self.fixture()
            changed["mount"][key][0] += .001
            invalid.append(("mount."+key, changed))
        for name, document in invalid:
            with self.subTest(field=name, document=document), self.assertRaises(ValueError):
                self.load(document)
        with self.assertRaises(ValueError):
            self.load(self.fixture()).contains(np.zeros((5, 2)))

    def test_mask_is_loaded_once_and_never_grows_from_clouds_or_file_edits(self):
        with tempfile.TemporaryDirectory() as directory:
            filename = Path(directory) / "frozen.json"
            document = self.fixture()
            filename.write_text(json.dumps(document))
            mask = SurfaceVoxelMask.from_file(str(filename), "body", [-3.1, -1.15, 0.], [0., 0., 0.])
            center = np.asarray(document["origin"]) + (np.asarray([52, 40, 20])+.5)*.02
            for _ in range(20):
                self.assertFalse(mask.contains([center])[0])
            changed = deepcopy(document)
            changed["voxels"].append([52, 40, 20])
            filename.write_text(json.dumps(changed))
            self.assertFalse(mask.contains([center])[0])
            self.assertTrue(SurfaceVoxelMask.from_file(str(filename), "body", [-3.1, -1.15, 0.],
                                                      [0., 0., 0.]).contains([center])[0])
            filename.write_text("invalid json")
            with self.assertRaises(ValueError):
                SurfaceVoxelMask.from_file(str(filename), "body", [-3.1, -1.15, 0.], [0., 0., 0.])
        with self.assertRaises(ValueError):
            SurfaceVoxelMask.from_file("relative.json", "body", [-3.1, -1.15, 0.], [0., 0., 0.])


if __name__ == "__main__":
    unittest.main(verbosity=2)
