#!/usr/bin/env python3
"""Compare real ROS-message callbacks with the frozen pre-optimization adapter.

No ROS initialization, executor, subscriptions or graph is created. The actual
adapter initializer runs against fake parameter/publisher methods and a patched
Node initializer. PointCloud2 padding bytes are intentionally ignored; every
declared output field, metadata field, IMU field and input message is checked.
"""

from array import array
from copy import deepcopy
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import warnings

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


directory = Path(__file__).resolve().parent
# Test the source helper even when an older transform_sensors is installed.
sys.path.insert(0, str(directory.parent))
original = load_module("mid360_original", directory / "fixtures/livox_mid360_adapter_before_blas_fix.py")
optimized = load_module("mid360_optimized", directory.parent / "transform_sensors/livox_mid360_adapter.py")


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def harness(module, parameters=None):
    class Harness(module.LivoxMid360Adapter):
        def declare_parameter(self, name, default):
            return SimpleNamespace(value=(parameters or {}).get(name, default))

        def create_publisher(self, *args, **kwargs):
            return Publisher()

        def create_subscription(self, *args, **kwargs):
            return None

        def get_logger(self):
            return SimpleNamespace(warn=lambda value: self.warnings.append(value))

    with patch.object(Node, "__init__", return_value=None):
        adapter = Harness()
    adapter.warnings = []
    return adapter


FIELD_TYPES = {PointField.FLOAT32: "f4", PointField.FLOAT64: "f8", PointField.UINT8: "u1",
               PointField.UINT16: "u2", PointField.INT16: "i2", PointField.INT32: "i4",
               PointField.INT8: "i1", PointField.UINT32: "u4"}


def make_cloud(definitions, positions, big_endian=False, padding=0):
    endian, fields, formats, offsets = ">" if big_endian else "<", [], [], []
    offset = 0
    for name, datatype, count in definitions:
        dtype = np.dtype(endian + FIELD_TYPES[datatype])
        fields.append(PointField(name=name, offset=offset, datatype=datatype, count=count))
        formats.append(dtype if count == 1 else (dtype, (count,)))
        offsets.append(offset)
        offset += dtype.itemsize * count
    dtype = np.dtype({"names": [field.name for field in fields], "formats": formats,
                      "offsets": offsets, "itemsize": offset + padding})
    values = np.zeros(len(positions), dtype=dtype)
    for column, name in enumerate(("x", "y", "z")):
        values[name] = positions[:, column]
    for name in values.dtype.names:
        if name == "timestamp":
            values[name] = 1700000000000000000. + np.arange(len(values)) * 1000000.
        elif name == "time":
            values[name] = np.arange(len(values)) * .25 - .5
        elif name == "intensity":
            values[name] = np.arange(len(values)) + 7
        elif name == "line":
            values[name] = np.arange(len(values)) % 4
        elif name == "ring":
            values[name] = np.arange(len(values)) + 20
        elif name == "tag":
            values[name] = np.resize(np.asarray([0, 16, 32, 48, 1, 17], dtype=np.uint8), len(values))
    message = PointCloud2()
    message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec = "livox_frame", 123, 456789
    message.height, message.width = 1, len(values)
    message.fields, message.is_bigendian = fields, big_endian
    message.point_step, message.row_step = dtype.itemsize, dtype.itemsize * len(values)
    message.data, message.is_dense = values.tobytes(), False
    return message


class AdapterEquivalence(unittest.TestCase):
    def setUp(self):
        self.no_ros = patch.object(rclpy, "init", side_effect=AssertionError("Test must not create a ROS graph"))
        self.no_ros.start()
        self.addCleanup(self.no_ros.stop)

    def assert_message_fields_equal(self, actual, expected, path="message"):
        """Compare declared values without relying on CDR's unspecified padding."""
        if hasattr(actual, "get_fields_and_field_types"):
            self.assertIs(type(actual), type(expected), path)
            for name in actual.get_fields_and_field_types():
                self.assert_message_fields_equal(getattr(actual, name), getattr(expected, name), path + "." + name)
        elif isinstance(actual, (list, tuple, array, np.ndarray)):
            self.assertEqual(len(actual), len(expected), path)
            if isinstance(actual, array) and actual.typecode == "B":
                self.assertEqual(bytes(actual), bytes(expected), path)
            else:
                for index, (first, second) in enumerate(zip(actual, expected)):
                    self.assert_message_fields_equal(first, second, path + "[%d]" % index)
        elif isinstance(actual, (float, np.floating)) and math.isnan(actual):
            self.assertTrue(math.isnan(expected), path)
        else:
            self.assertEqual(actual, expected, path)

    def compare_cloud(self, message, parameters):
        before = deepcopy(message)
        old, new = harness(original, parameters), harness(optimized, parameters)
        old_message, new_message = deepcopy(message), deepcopy(message)
        with warnings.catch_warnings():
            # NaN/Inf cases intentionally exercise finite-point rejection. Only
            # the expected floating-point warning is suppressed; output fields
            # and all callback warnings are still checked below.
            warnings.filterwarnings("ignore", message="invalid value encountered in matmul", category=RuntimeWarning)
            warnings.filterwarnings("ignore", message="invalid value encountered in multiply", category=RuntimeWarning)
            old.cloud_callback(old_message)
            new.cloud_callback(new_message)
        self.assert_message_fields_equal(new_message, before, "input_cloud")
        self.assertEqual(old.warnings, new.warnings)
        self.assertEqual(len(old.cloud_pub.messages), len(new.cloud_pub.messages))
        if not new.cloud_pub.messages:
            return
        expected, actual = old.cloud_pub.messages[-1], new.cloud_pub.messages[-1]
        for attribute in ("header", "height", "width", "fields", "is_bigendian", "point_step", "row_step", "is_dense"):
            self.assertEqual(getattr(expected, attribute), getattr(actual, attribute), attribute)
        expected_values = np.frombuffer(expected.data, dtype=new.output_cloud_dtype)
        actual_values = np.frombuffer(actual.data, dtype=new.output_cloud_dtype)
        for name in actual_values.dtype.names:
            if name in ("x", "y", "z"):
                np.testing.assert_allclose(actual_values[name], expected_values[name], atol=1e-6, rtol=0.)
            else:
                np.testing.assert_array_equal(actual_values[name], expected_values[name])
        self.assertIsNot(actual.header, new_message.header)
        self.assertIsNot(actual.header.stamp, new_message.header.stamp)
        self.assertEqual(actual.header.frame_id, parameters.get("output_frame_id", "body"))

    def test_supported_cloud_variants(self):
        xyz = [(name, PointField.FLOAT32, 1) for name in ("x", "y", "z")]
        variants = [
            ("xyz_only", xyz, False, 0),
            ("timestamp_line_tag", xyz + [("intensity", PointField.FLOAT32, 1), ("line", PointField.UINT8, 1),
                                         ("tag", PointField.UINT8, 1), ("timestamp", PointField.FLOAT64, 1)], False, 0),
            ("time_ring", xyz + [("ring", PointField.UINT16, 1), ("time", PointField.FLOAT32, 1)], False, 2),
            ("time_line", xyz + [("intensity", PointField.UINT8, 1), ("line", PointField.UINT8, 1),
                                ("time", PointField.FLOAT64, 1)], False, 1),
            ("timestamp_line_priority", xyz + [("timestamp", PointField.FLOAT64, 1), ("time", PointField.FLOAT32, 1),
                                              ("line", PointField.UINT8, 1), ("ring", PointField.UINT16, 1)], False, 0),
            ("big_endian_float64", [(name, PointField.FLOAT64, 1) for name in ("x", "y", "z")] +
             [("intensity", PointField.UINT16, 1), ("tag", PointField.UINT8, 1),
              ("timestamp", PointField.FLOAT64, 1), ("ring", PointField.UINT16, 1)], True, 3),
            ("array_field", xyz + [("normal", PointField.FLOAT32, 3), ("time", PointField.FLOAT32, 1)], False, 4),
        ]
        positions = np.asarray([[.1, 0., 0.], [1., 0., .5], [2., 1., 1.], [3., -1., .8],
                                [-1., 1., -.9], [4., 0., 1.], [np.nan, 0., 0.],
                                [0., np.inf, 0.], [0., 0., -np.inf], [5., 2., 1.]], dtype=np.float64)
        for label, definitions, endian, padding in variants:
            for absolute in (True, False):
                for filters in (True, False):
                    with self.subTest(variant=label, absolute=absolute, filters=filters):
                        self.compare_cloud(make_cloud(definitions, positions, endian, padding), {
                            "roll": -.013030358, "pitch": .568011494, "yaw": .07,
                            "x": .03, "y": -.02, "z": .01,
                            "timestamp_is_absolute": absolute, "timestamp_scale_to_ms": 1e-6,
                            "filter_livox_tags": filters, "filter_box_enabled": filters,
                        })

    def test_empty_nonfinite_and_filter_boundaries(self):
        xyz = [(name, PointField.FLOAT32, 1) for name in ("x", "y", "z")]
        for positions in (np.empty((0, 3)), np.full((4, 3), np.nan),
                          np.asarray([[-.7, 0., 0.], [.2, 0., 0.], [0., -.35, 0.], [0., .35, 0.],
                                      [0., 0., -.75], [0., 0., .25], [0., 0., 0.], [1., 1., 1.]])):
            self.compare_cloud(make_cloud(xyz, positions), {})

    def test_supported_scalar_pointfield_datatypes(self):
        xyz = [(name, PointField.FLOAT32, 1) for name in ("x", "y", "z")]
        positions = np.asarray([[1., 2., 3.], [2., 3., 4.], [3., 4., 5.], [4., 5., 6.]])
        for datatype in optimized.POINT_FIELD_DTYPES:
            with self.subTest(datatype=datatype):
                message = make_cloud(xyz + [("line", datatype, 1), ("time", datatype, 1),
                                            ("intensity", datatype, 1)], positions)
                self.compare_cloud(message, {"filter_box_enabled": False})

    def test_unsigned_byte_array_wire_payload_equivalence(self):
        adapter = harness(optimized)
        points = np.zeros(4, dtype=adapter.output_cloud_dtype)
        points["x"], points["y"], points["z"] = [1., 2., 3., 4.], .5, -.25
        points["intensity"], points["ring"], points["time"] = 12., 3, [0., 2., 5., 10.]
        payload = points.tobytes()
        message = PointCloud2()
        message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec = "body", 12, 34
        message.height, message.width, message.fields = 1, len(points), adapter.cloud_fields
        message.point_step, message.row_step, message.is_dense = points.dtype.itemsize, len(payload), True
        message.data = payload
        fast_message = deepcopy(message)
        fast_message.data = array("B", payload)
        slow_roundtrip = deserialize_message(serialize_message(message), PointCloud2)
        fast_roundtrip = deserialize_message(serialize_message(fast_message), PointCloud2)
        self.assert_message_fields_equal(fast_roundtrip, slow_roundtrip, "wire_roundtrip")
        self.assert_message_fields_equal(fast_roundtrip, message, "wire_values")
        self.assertEqual(bytes(fast_message.data), payload)

    def test_rejected_layouts_and_dtype_cache_changes(self):
        xyz = [(name, PointField.FLOAT32, 1) for name in ("x", "y", "z")]
        valid = make_cloud(xyz, np.asarray([[1., 2., 3.]]))
        for mutation in ("missing_xyz", "organized", "row_padding", "truncated", "unsupported"):
            message = deepcopy(valid)
            if mutation == "missing_xyz":
                message.fields.pop()
            elif mutation == "organized":
                message.height = 2
            elif mutation == "row_padding":
                message.row_step += 4
            elif mutation == "truncated":
                message.data = b""
            else:
                message.fields[0].datatype = 9
            with self.subTest(mutation=mutation):
                self.compare_cloud(message, {})
        adapter = harness(optimized)
        first = adapter.point_cloud_dtype(valid)
        self.assertIs(adapter.point_cloud_dtype(deepcopy(valid)), first)
        variants = [make_cloud(xyz, np.asarray([[1., 2., 3.]]), True),
                    make_cloud(xyz, np.asarray([[1., 2., 3.]]), padding=4),
                    make_cloud(xyz + [("normal", PointField.FLOAT32, 3)], np.asarray([[1., 2., 3.]]))]
        for message in variants:
            expected = harness(original).point_cloud_dtype(message)
            actual = adapter.point_cloud_dtype(message)
            self.assertEqual(actual, expected)
            self.assertIs(adapter.point_cloud_dtype(deepcopy(message)), actual)

    def test_float64_rotation_before_float32_conversion(self):
        adapter = harness(optimized, {"roll": .4, "pitch": -.6, "yaw": 1.1, "x": .1, "y": -.2, "z": .3})
        positions = np.random.RandomState(42).uniform(-200., 200., (20064, 3)).astype(np.float64)
        expected = positions @ adapter.rotation.T + adapter.translation
        actual = np.einsum("ij,kj->ik", positions, adapter.rotation, optimize=False) + adapter.translation
        self.assertEqual(actual.dtype, np.dtype("float64"))
        np.testing.assert_allclose(actual, expected, rtol=0., atol=1e-6)

    def wheeled_self_filter_parameters(self):
        workspace = directory.parents[3]
        profile_module = load_module(
            "wheel_self_filter_profile",
            workspace / "src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py")
        profile = profile_module.load_wheeled_profile(
            workspace / "src/navigation/wheeled_nav/config/wheeled_motion_test.yaml")
        parameters = profile_module.wheeled_self_filter_parameters(profile)
        self.assertIs(parameters["filter_box_enabled"], True)
        parameters.update({axis: profile["mid360_" + axis]
                           for axis in ("roll", "pitch", "yaw", "x", "y", "z")})
        parameters.update({"timestamp_is_absolute": True, "timestamp_scale_to_ms": 1.,
                           "output_frame_id": "body", "self_filter_surface_path": ""})
        return parameters

    def test_wheel_self_filter_keeps_ground_and_obstacles_outside_each_face(self):
        parameters = self.wheeled_self_filter_parameters()
        masked = harness(optimized, parameters)
        unmasked = harness(optimized, dict(parameters, filter_box_enabled=False))
        # Independent physical bounds: the .58 x .50 m chassis is offset from
        # the sensor by (.30, .20, .85); only body heights .02..65 m are
        # filtered. A point 1 mm outside ANY face must remain an obstacle.
        lower = np.asarray([-.66362, -.571, -.83])
        upper = np.asarray([-.08362, -.071, -.20])
        center = (lower + upper) / 2.
        inside, outside = [center.copy()], []
        for axis in range(3):
            for face, direction in ((lower[axis], -1.), (upper[axis], 1.)):
                inner, outer = center.copy(), center.copy()
                inner[axis], outer[axis] = face - direction * .001, face + direction * .001
                inside.append(inner)
                outside.append(outer)
        outside.append(np.asarray([-.30, -.20, -.85]))  # Ground under chassis.
        positions = np.asarray(inside + outside)
        # The callback receives native LiDAR coordinates, not the already
        # adapted frame in which the physical self-filter box is specified.
        raw_positions = (positions - masked.translation) @ masked.rotation
        definitions = [(name, PointField.FLOAT64, 1) for name in ("x", "y", "z")]
        definitions += [("intensity", PointField.FLOAT32, 1),
                        ("ring", PointField.UINT16, 1), ("time", PointField.FLOAT64, 1)]
        message = make_cloud(definitions, raw_positions)
        before = deepcopy(message)
        masked.cloud_callback(message)
        unmasked.cloud_callback(deepcopy(message))
        self.assert_message_fields_equal(message, before, "wheel_filter_input")
        self.assertEqual(masked.warnings, [])
        self.assertEqual(len(masked.cloud_pub.messages), 1)
        actual, baseline = masked.cloud_pub.messages[0], unmasked.cloud_pub.messages[0]
        self.assertEqual(actual.width, len(outside))
        self.assertEqual(baseline.width, len(positions))
        retained = np.arange(len(inside), len(positions))
        values = np.frombuffer(actual.data, dtype=masked.output_cloud_dtype)
        full_values = np.frombuffer(baseline.data, dtype=unmasked.output_cloud_dtype)
        for name in values.dtype.names:
            np.testing.assert_array_equal(values[name], full_values[name][retained], err_msg=name)
        np.testing.assert_allclose(
            np.column_stack([values[name] for name in ("x", "y", "z")]),
            positions[retained], atol=1e-6, rtol=0.)
        # Dropping the first source point must not rebase retained scan times.
        np.testing.assert_array_equal(values["time"], retained.astype(np.float32) * .25)
        np.testing.assert_array_equal(values["intensity"], retained + 7)
        np.testing.assert_array_equal(values["ring"], retained + 20)
        for attribute in ("header", "height", "fields", "is_bigendian", "point_step", "is_dense"):
            self.assertEqual(getattr(actual, attribute), getattr(baseline, attribute), attribute)
        self.assertEqual(actual.row_step, actual.point_step * actual.width)
        self.assertEqual(actual.header.stamp, before.header.stamp)
        self.assertEqual(actual.header.frame_id, "body")
        self.assertIsNot(actual.header, message.header)
        self.assertIsNot(actual.header.stamp, message.header.stamp)

    def assert_filter_does_not_change_imu(self, parameters, disabled_parameters):
        message = Imu()
        message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec = "livox_imu", 321, 987654
        message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = .1, -.2, .3, .9
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = .7, -.8, .9
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = .2, -.3, 9.8
        message.orientation_covariance = [-1.] + [float(value) / 10. for value in range(1, 9)]
        message.angular_velocity_covariance = [float(value) + .1 for value in range(9)]
        message.linear_acceleration_covariance = [float(value) + .2 for value in range(9)]
        before = deepcopy(message)
        for identity in (True, False):
            for zero_acceleration in (True, False):
                with self.subTest(identity=identity, zero_acceleration=zero_acceleration):
                    settings = dict(parameters, identity_orientation_for_slam=identity,
                                    zero_linear_acceleration_for_slam=zero_acceleration)
                    masked = harness(optimized, settings)
                    unmasked = harness(optimized, dict(settings, **disabled_parameters))
                    masked.imu_callback(message)
                    unmasked.imu_callback(deepcopy(message))
                    self.assert_message_fields_equal(message, before, "wheel_filter_imu_input")
                    for publisher in ("raw_imu_pub", "imu_pub"):
                        actual = getattr(masked, publisher).messages
                        expected = getattr(unmasked, publisher).messages
                        self.assertEqual(len(actual), 1)
                        self.assertEqual(len(expected), 1)
                        self.assert_message_fields_equal(actual[0], expected[0], publisher)

    def test_wheel_self_filter_does_not_change_either_imu_output(self):
        self.assert_filter_does_not_change_imu(
            self.wheeled_self_filter_parameters(), {"filter_box_enabled": False})

    def surface_filter_fixture(self):
        parameters = self.wheeled_self_filter_parameters()
        parameters["filter_box_enabled"] = False
        document = {
            "schema_version": 1, "frame_id": "body", "resolution": .02,
            "origin": [-1., -1., -1.], "shape": [100, 100, 100],
            "mount": {"rpy": [parameters[key] for key in ("roll", "pitch", "yaw")],
                      "translation": [parameters[key] for key in ("x", "y", "z")]},
            "voxels": [[25, 30, 24], [35, 30, 24]],
            "metadata": {"purpose": "fixed_sparse_surface_callback_regression"},
        }
        temporary = tempfile.TemporaryDirectory(prefix="mid360_surface_test_")
        self.addCleanup(temporary.cleanup)
        filename = Path(temporary.name) / "surface.json"
        filename.write_text(json.dumps(document), encoding="utf-8")
        parameters["self_filter_surface_path"] = str(filename)
        return parameters, document, filename

    def test_surface_filter_is_sparse_and_frozen_and_preserves_cloud_fields(self):
        parameters, document, filename = self.surface_filter_fixture()
        masked = harness(optimized, parameters)
        unmasked = harness(optimized, dict(parameters, self_filter_surface_path=""))
        first, second = np.asarray([-.49, -.39, -.51]), np.asarray([-.29, -.39, -.51])
        inside = [first, first + [.008, -.008, .008], second, second + [-.008, .008, -.008]]
        # The gap is inside the two-cell bounding box, but is not part of the
        # frozen surface. It must not be removed by a box or automatic dilation.
        outside = [np.asarray([-.39, -.39, -.51])]
        for axis in range(3):
            for direction in (-1., 1.):
                adjacent = first.copy()
                adjacent[axis] += direction * .011  # 1 mm beyond the cell face.
                outside.append(adjacent)
        outside.extend([np.asarray([-.49, -.39, -.85]),  # Ground below the surface.
                        np.asarray([-1.001, -.39, -.51])])  # Outside the mask grid.
        positions = np.asarray(inside + outside)
        raw_positions = (positions - masked.translation) @ masked.rotation
        definitions = [(name, PointField.FLOAT64, 1) for name in ("x", "y", "z")]
        definitions += [("intensity", PointField.FLOAT32, 1),
                        ("ring", PointField.UINT16, 1), ("time", PointField.FLOAT64, 1)]
        message = make_cloud(definitions, raw_positions)
        before = deepcopy(message)
        masked.cloud_callback(message)
        unmasked.cloud_callback(deepcopy(message))
        self.assertEqual(masked.warnings, [])
        self.assertEqual(len(masked.cloud_pub.messages), 1)
        self.assert_message_fields_equal(message, before, "surface_filter_input")
        actual, baseline = masked.cloud_pub.messages[0], unmasked.cloud_pub.messages[0]
        self.assertEqual(actual.width, len(outside))
        self.assertEqual(baseline.width, len(positions))
        retained = np.arange(len(inside), len(positions))
        values = np.frombuffer(actual.data, dtype=masked.output_cloud_dtype)
        full_values = np.frombuffer(baseline.data, dtype=unmasked.output_cloud_dtype)
        for name in values.dtype.names:
            np.testing.assert_array_equal(values[name], full_values[name][retained], err_msg=name)
        np.testing.assert_allclose(
            np.column_stack([values[name] for name in ("x", "y", "z")]),
            positions[retained], atol=1e-6, rtol=0.)
        np.testing.assert_array_equal(values["time"], retained.astype(np.float32) * .25)
        np.testing.assert_array_equal(values["intensity"], retained + 7)
        np.testing.assert_array_equal(values["ring"], retained + 20)
        for attribute in ("header", "height", "fields", "is_bigendian", "point_step", "is_dense"):
            self.assertEqual(getattr(actual, attribute), getattr(baseline, attribute), attribute)
        self.assertEqual(actual.row_step, actual.width * actual.point_step)
        self.assertEqual(actual.header.stamp, before.header.stamp)
        self.assertEqual(actual.header.frame_id, "body")
        self.assertIsNot(actual.header, message.header)
        self.assertIsNot(actual.header.stamp, message.header.stamp)
        # Neither seeing the gap nor a file change may grow the running mask.
        document["voxels"].append([30, 30, 24])
        filename.write_text(json.dumps(document), encoding="utf-8")
        masked.cloud_callback(deepcopy(message))
        self.assertEqual(len(masked.cloud_pub.messages), 2)
        second_message = masked.cloud_pub.messages[1]
        self.assertEqual(second_message.width, actual.width)
        second_values = np.frombuffer(second_message.data, dtype=masked.output_cloud_dtype)
        for name in values.dtype.names:
            np.testing.assert_array_equal(second_values[name], values[name], err_msg=name)

    def test_surface_filter_does_not_change_either_imu_output(self):
        parameters, _, _ = self.surface_filter_fixture()
        self.assert_filter_does_not_change_imu(parameters, {"self_filter_surface_path": ""})

    def test_surface_filter_rejects_frame_and_mount_mismatch_at_initialization(self):
        parameters, document, filename = self.surface_filter_fixture()
        for mutation in ("frame", "rotation", "translation"):
            bad = deepcopy(document)
            if mutation == "frame":
                bad["frame_id"] = "different_body_frame"
            elif mutation == "rotation":
                bad["mount"]["rpy"][0] += 1e-5
            else:
                bad["mount"]["translation"][1] += 1e-5
            filename.write_text(json.dumps(bad), encoding="utf-8")
            with self.subTest(mutation=mutation):
                with self.assertRaises(ValueError):
                    harness(optimized, parameters)

    def test_imu_all_fields_and_input_independence(self):
        message = Imu()
        message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec = "livox_imu", 345, 67890
        message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = .1, -.2, .3, .9
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = 1.2, -.7, .4
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = .3, 1.5, 9.8
        message.orientation_covariance = [-1.] + [float(value) / 10. for value in range(1, 9)]
        message.angular_velocity_covariance = [float(value) + .1 for value in range(9)]
        message.linear_acceleration_covariance = [float(value) + .2 for value in range(9)]
        for identity in (True, False):
            for zero_acceleration in (True, False):
                parameters = {"roll": -.013030358, "pitch": .568011494, "yaw": .3,
                              "identity_orientation_for_slam": identity,
                              "zero_linear_acceleration_for_slam": zero_acceleration}
                old, new = harness(original, parameters), harness(optimized, parameters)
                before, input_message = deepcopy(message), deepcopy(message)
                old.imu_callback(deepcopy(message))
                new.imu_callback(input_message)
                self.assert_message_fields_equal(input_message, before, "input_imu")
                for publisher in ("raw_imu_pub", "imu_pub"):
                    expected, actual = getattr(old, publisher).messages[-1], getattr(new, publisher).messages[-1]
                    self.assert_message_fields_equal(actual, expected, publisher)
                raw = new.raw_imu_pub.messages[-1]
                source_norm = np.linalg.norm([message.linear_acceleration.x, message.linear_acceleration.y,
                                              message.linear_acceleration.z])
                rotated_norm = np.linalg.norm([raw.linear_acceleration.x, raw.linear_acceleration.y,
                                               raw.linear_acceleration.z])
                self.assertAlmostEqual(rotated_norm, source_norm, places=12, msg="Adapter changed acceleration units")
                self.assertIsNot(new.raw_imu_pub.messages[-1], new.imu_pub.messages[-1])
                self.assertIsNot(new.raw_imu_pub.messages[-1].header, new.imu_pub.messages[-1].header)
                self.assertIsNot(new.raw_imu_pub.messages[-1].orientation, new.imu_pub.messages[-1].orientation)
                self.assertIsNot(new.raw_imu_pub.messages[-1].linear_acceleration,
                                 new.imu_pub.messages[-1].linear_acceleration)


if __name__ == "__main__":
    unittest.main(verbosity=2)
