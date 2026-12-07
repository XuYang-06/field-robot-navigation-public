"""Pure coordinate and launch-contract tests; no ROS graph or hardware."""
import ast
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Struct
import unittest
from unittest.mock import Mock, patch

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(PACKAGE))
from wheeled_nav.initial_pose_geometry import base_to_sensor_pose
from wheeled_nav.initial_pose_converter import convert_initial_pose, main


def quaternion(yaw):
    return (0., 0., math.sin(yaw / 2.), math.cos(yaw / 2.))


def message(yaw=0., frame='map'):
    q = quaternion(yaw)
    covariance = [0.] * 36
    covariance[0], covariance[7], covariance[35] = .25, .36, .04
    return Struct(header=Struct(frame_id=frame, stamp=Struct(sec=123, nanosec=456)),
        pose=Struct(pose=Struct(position=Struct(x=10., y=4., z=.267),
            orientation=Struct(x=q[0], y=q[1], z=q[2], w=q[3])), covariance=covariance))


class InitialPoseGeometryTests(unittest.TestCase):
    def test_cardinal_headings_and_yaw_seam(self):
        for yaw, expected in ((0., (.30, .20)), (math.pi/2, (-.20, .30)),
                              (-math.pi/2, (.20, -.30)),
                              (math.pi, (-.30, -.20)), (-math.pi, (-.30, -.20))):
            with self.subTest(yaw=yaw):
                xyz, _, _ = base_to_sensor_pose((10., 4., .267), quaternion(yaw), [0.] * 36,
                                               .30, .20)
                self.assertAlmostEqual(xyz[0], 10. + expected[0])
                self.assertAlmostEqual(xyz[1], 4. + expected[1])
                self.assertEqual(xyz[2], .267)

    def test_inverse_of_existing_visualizer_base_center(self):
        for yaw in (-2.2, -.1185078567, .8, 2.9):
            xyz, _, _ = base_to_sensor_pose((9., 5., -.1), quaternion(yaw), [0.] * 36,
                                           .30, .20)
            bx = xyz[0] - math.cos(yaw) * .30 + math.sin(yaw) * .20
            by = xyz[1] - math.sin(yaw) * .30 - math.cos(yaw) * .20
            self.assertAlmostEqual(bx, 9.)
            self.assertAlmostEqual(by, 5.)

    def test_quaternion_scale_and_sign_do_not_change_position_or_covariance(self):
        q = quaternion(1.2)
        reference = base_to_sensor_pose((1., 2., 3.), q, message().pose.covariance, .2, -.1)
        for scale in (3., -1., -7.):
            result = base_to_sensor_pose((1., 2., 3.), tuple(v * scale for v in q),
                                        message().pose.covariance, .2, -.1)
            for actual, expected in zip(result[0] + tuple(result[2]),
                                        reference[0] + tuple(reference[2])):
                self.assertAlmostEqual(actual, expected)
            self.assertAlmostEqual(sum(v*v for v in result[1]), 1.)

    def test_zero_offsets_leave_position_and_covariance_exact(self):
        covariance = message().pose.covariance
        xyz, _, converted = base_to_sensor_pose((1., 2., 3.), quaternion(.7), covariance, 0., 0.)
        self.assertEqual(xyz, (1., 2., 3.))
        self.assertEqual(converted, covariance)

    def test_yaw_covariance_creates_expected_xy_cross_terms(self):
        covariance = message().pose.covariance
        _, _, converted = base_to_sensor_pose((0., 0., 0.), quaternion(0.), covariance, .3, .2)
        self.assertAlmostEqual(converted[0], .25 + .2**2 * .04)
        self.assertAlmostEqual(converted[7], .36 + .3**2 * .04)
        self.assertAlmostEqual(converted[1], -.2 * .3 * .04)
        self.assertAlmostEqual(converted[5], -.2 * .04)
        self.assertAlmostEqual(converted[11], .3 * .04)

    def test_full_covariance_matches_finite_difference_jacobian(self):
        # Build a positive definite covariance with yaw correlations in all axes.
        v = (.3, -.2, .1, .04, -.02, .08)
        covariance = [v[i] * v[j] + (.01 if i == j else 0.)
                      for i in range(6) for j in range(6)]
        yaw, epsilon = .8, 1e-6
        _, _, actual = base_to_sensor_pose((0., 0., 0.), quaternion(yaw), covariance, .30, .20)
        plus, _, _ = base_to_sensor_pose((0., 0., 0.), quaternion(yaw + epsilon), [0.] * 36,
                                        .30, .20)
        minus, _, _ = base_to_sensor_pose((0., 0., 0.), quaternion(yaw - epsilon), [0.] * 36,
                                         .30, .20)
        jacobian = [[float(i == j) for j in range(6)] for i in range(6)]
        for i in (0, 1):
            jacobian[i][5] = (plus[i] - minus[i]) / (2. * epsilon)
        for i in range(6):
            for j in range(6):
                expected = sum(jacobian[i][k] * covariance[6*k+l] * jacobian[j][l]
                               for k in range(6) for l in range(6))
                self.assertAlmostEqual(actual[6*i+j], expected, places=10)

    def test_invalid_quaternion_and_tilt_are_rejected(self):
        for q in ((0., 0., 0., 0.), (0., 0., 1e-14, 0.), (math.nan, 0., 0., 1.),
                  (0., 0., math.inf, 1.), (.01, 0., 0., 1.), (0., .01, 0., 1.)):
            with self.subTest(q=q), self.assertRaises(ValueError):
                base_to_sensor_pose((0., 0., 0.), q, [0.] * 36, .3, .2)

    def test_nonfinite_data_and_conversion_overflow_are_rejected(self):
        for invalid in (math.nan, math.inf, -math.inf):
            with self.subTest(value=invalid):
                with self.assertRaises(ValueError):
                    base_to_sensor_pose((invalid, 0., 0.), quaternion(0.), [0.] * 36, .3, .2)
                with self.assertRaises(ValueError):
                    base_to_sensor_pose((0., 0., 0.), quaternion(0.), [invalid] * 36, .3, .2)
                with self.assertRaises(ValueError):
                    base_to_sensor_pose((0., 0., 0.), quaternion(0.), [0.] * 36, invalid, .2)
        with self.assertRaisesRegex(ValueError, 'overflowed'):
            base_to_sensor_pose((1.7e308, 0., 0.), quaternion(0.), [0.] * 36, 1.7e308, 0.)

    def test_invalid_covariance_shape_variance_and_symmetry_rejected(self):
        cases = [[0.] * 35, [-1.] + [0.] * 35, [0., 1.] + [0.] * 34]
        for covariance in cases:
            with self.subTest(covariance=covariance), self.assertRaises(ValueError):
                base_to_sensor_pose((0., 0., 0.), quaternion(0.), covariance, .3, .2)


class InitialPoseInterfaceTests(unittest.TestCase):
    def test_message_stamp_z_and_input_preserved_with_map_alias(self):
        original = message(frame='/map')
        before = copy.deepcopy(original)
        result = convert_initial_pose(original, .30, .20)
        self.assertEqual(original, before)
        self.assertIsNot(result, original)
        self.assertEqual(result.header.frame_id, 'map')
        self.assertEqual(result.header.stamp, original.header.stamp)
        self.assertEqual(result.pose.pose.position.z, original.pose.pose.position.z)

    def test_unknown_or_empty_frame_rejected(self):
        for frame in ('', 'odom', 'base_link', 'camera_init', '//map'):
            with self.subTest(frame=frame), self.assertRaisesRegex(ValueError, 'frame_id'):
                convert_initial_pose(message(frame=frame), .3, .2)

    def test_ros_adapter_topics_qos_and_invalid_event_no_output_without_ros(self):
        nodes, published, subscriptions = [], [], []

        class FakeNode:
            def __init__(self, name):
                nodes.append(self)

            def declare_parameter(self, name, default):
                return Struct(value={'sensor_offset_x': .30, 'sensor_offset_y': .20}[name])

            def create_publisher(self, msg_type, topic, qos):
                self.output_topic, self.output_qos = topic, qos
                return Struct(publish=published.append)

            def create_subscription(self, msg_type, topic, callback, qos):
                subscriptions.append((topic, callback, qos))
                return Struct()

            def get_logger(self):
                return Mock()

            def destroy_node(self):
                pass

        def spin(node):
            callback = subscriptions[0][1]
            callback(message(frame='odom'))
            self.assertEqual(published, [])
            callback(message())

        modules = {'rclpy': Struct(init=Mock(), spin=spin, ok=lambda: True, shutdown=Mock()),
            'rclpy.node': Struct(Node=FakeNode),
            'rclpy.qos': Struct(QoSProfile=Struct, ReliabilityPolicy=Struct(RELIABLE='reliable'),
                               DurabilityPolicy=Struct(VOLATILE='volatile')),
            'geometry_msgs.msg': Struct(PoseWithCovarianceStamped=Struct)}
        with patch.dict(sys.modules, modules):
            main()
        self.assertEqual(len(published), 1)
        self.assertEqual(nodes[0].output_topic, '/initialpose')
        self.assertEqual([s[0] for s in subscriptions], ['/wheeled_nav/initialpose_base'])
        self.assertEqual(nodes[0].output_qos.durability, 'volatile')
        self.assertEqual(nodes[0].output_qos.reliability, 'reliable')
        self.assertAlmostEqual(published[0].pose.pose.position.x, 10.30)

    def test_launch_remap_is_wheel_only_and_converter_uses_same_offsets(self):
        path = ROOT / 'src/bringup/vehicle_simulator/launch/system_real_robot_pcd_ground_grid_navigation.launch.py'
        tree = ast.parse(path.read_text())
        parents = {child: parent for parent in ast.walk(tree) for child in ast.iter_child_nodes(parent)}
        nodes = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Name) and node.func.id == 'Node']
        def by_name(name):
            return next(node for node in nodes if any(k.arg == 'name' and
                        isinstance(k.value, ast.Constant) and k.value.value == name for k in node.keywords))
        def value(node, keyword, **context):
            expression = next(k.value for k in node.keywords if k.arg == keyword)
            return eval(compile(ast.Expression(expression), '<launch contract>', 'eval'), context)
        rviz = by_name('pcd_ground_grid_rviz')
        self.assertEqual(value(rviz, 'remappings', wheel_module=None), [])
        self.assertEqual(value(rviz, 'remappings', wheel_module=object()),
                         [('/initialpose', '/wheeled_nav/initialpose_base')])
        converter = by_name('wheeled_initial_pose_converter')
        self.assertEqual(value(converter, 'parameters', sensor_offset_x=.30, sensor_offset_y=.20,
            ParameterValue=lambda value, value_type: value),
            [{'sensor_offset_x': .30, 'sensor_offset_y': .20}])
        ancestors, current = [], converter
        while current in parents:
            current = parents[current]
            if isinstance(current, ast.If):
                ancestors.append(ast.dump(current.test))
        expected = ast.dump(ast.parse('wheel_module is not None', mode='eval').body)
        self.assertIn(expected, ancestors)
        ndt = by_name('ndt_initial_localizer')
        self.assertFalse(any(k.arg == 'remappings' for k in ndt.keywords))

    def test_strict_ambiguity_validation_enabled_only_for_wheel(self):
        path = ROOT / 'src/bringup/vehicle_simulator/launch/system_real_robot_pcd_ground_grid_navigation.launch.py'
        tree = ast.parse(path.read_text())
        parents = {child: parent for parent in ast.walk(tree) for child in ast.iter_child_nodes(parent)}
        target = ast.dump(ast.parse(
            'ndt_params["validation"]["require_unambiguous_result"] = True').body[0].targets[0])
        matches = [node for node in ast.walk(tree) if isinstance(node, ast.Assign)
                   and any(ast.dump(value) == target for value in node.targets)]
        self.assertEqual(len(matches), 1)
        assignment = matches[0]
        self.assertIs(ast.literal_eval(assignment.value), True)
        current = assignment
        wheel_guard = ast.dump(ast.parse('wheel_module is not None', mode='eval').body)
        while current in parents:
            current = parents[current]
            if isinstance(current, ast.If) and ast.dump(current.test) == wheel_guard:
                break
        else:
            self.fail('Strict ambiguity validation must stay in the wheel-only branch')


if __name__ == '__main__':
    unittest.main(verbosity=2)
