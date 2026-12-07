import importlib.util
from pathlib import Path
import types
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("si_profile", str(ROOT / "launch/navigation_mid360_si.launch.py"))
PROFILE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PROFILE)


class ProfileTest(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((ROOT / "config/mid360_si.yaml").read_text())

    def base(self, adapter_count=1, lio_count=1, fail=False):
        base = types.SimpleNamespace(Node=object())
        def generate():
            if fail:
                raise ValueError("base generation failure")
            result = [base.Node(package="local_planner", executable="pathFollower", name="pathFollower",
                                parameters=[{"maxSpeed": 0.5, "maxYawRate": 60.0}])]
            for _ in range(adapter_count):
                result.append(base.Node(package="transform_sensors", executable="livox_mid360_adapter",
                                        name="livox_mid360_adapter", parameters=[{"pitch": 0.568011494}]))
            for _ in range(lio_count):
                result.append(base.Node(package="point_lio_unilidar", executable="pointlio_mapping",
                                        name="laserMapping", parameters=["old_mid360.yaml", {"use_imu_as_input": False}]))
            return result
        base.generate_launch_description = generate
        return base

    def test_only_adapter_and_imu_profile_change(self):
        base = self.base()
        original = base.Node
        with patch.object(PROFILE, "Node", side_effect=lambda **kw: kw):
            nodes = PROFILE.make_profile_description(base, self.config)
        self.assertIs(base.Node, original)
        self.assertEqual(nodes[0]["parameters"], [{"maxSpeed": 0.5, "maxYawRate": 60.0}])
        self.assertEqual(nodes[1]["package"], "mid360_native_adapter")
        self.assertEqual(nodes[1]["parameters"][0]["pitch"], 0.568011494)
        self.assertEqual(nodes[1]["parameters"][-1]["imu_acceleration_scale"], 9.81)
        self.assertEqual(nodes[2]["parameters"][0], "old_mid360.yaml")
        self.assertEqual(nodes[2]["parameters"][-1]["mapping.acc_norm"], 9.81)

    def test_missing_adapter_fails(self):
        with patch.object(PROFILE, "Node", side_effect=lambda **kw: kw):
            with self.assertRaises(RuntimeError):
                PROFILE.make_profile_description(self.base(adapter_count=0), self.config)

    def test_duplicate_adapter_fails(self):
        with patch.object(PROFILE, "Node", side_effect=lambda **kw: kw):
            with self.assertRaises(RuntimeError):
                PROFILE.make_profile_description(self.base(adapter_count=2), self.config)

    def test_missing_lio_fails(self):
        with patch.object(PROFILE, "Node", side_effect=lambda **kw: kw):
            with self.assertRaises(RuntimeError):
                PROFILE.make_profile_description(self.base(lio_count=0), self.config)

    def test_original_factory_restored_on_error(self):
        base = self.base(fail=True)
        original = base.Node
        with self.assertRaises(ValueError):
            PROFILE.make_profile_description(base, self.config)
        self.assertIs(base.Node, original)


if __name__ == "__main__":
    unittest.main()
