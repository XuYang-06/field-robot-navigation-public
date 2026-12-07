#!/usr/bin/env python3
from array import array
from copy import deepcopy

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField
from transform_sensors.surface_self_filter import SurfaceVoxelMask

try:
    import tf_transformations
except ModuleNotFoundError:
    # Some minimal Foxy/NX images do not ship python3-tf-transformations even
    # though the ROS package is otherwise present.  Keep this adapter usable
    # with a small NumPy-only implementation of the three operations needed
    # here (the public tf_transformations package remains preferred when it is
    # installed).
    class _NumpyTransformations:
        @staticmethod
        def quaternion_from_euler(roll, pitch, yaw):
            cr, sr = np.cos(roll / 2.0), np.sin(roll / 2.0)
            cp, sp = np.cos(pitch / 2.0), np.sin(pitch / 2.0)
            cy, sy = np.cos(yaw / 2.0), np.sin(yaw / 2.0)
            return np.array([
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ], dtype=np.float64)

        @staticmethod
        def quaternion_matrix(quaternion):
            x, y, z, w = np.asarray(quaternion, dtype=np.float64)
            norm = x * x + y * y + z * z + w * w
            if norm < np.finfo(float).eps:
                return np.eye(4, dtype=np.float64)
            scale = 2.0 / norm
            xx, yy, zz = x * x * scale, y * y * scale, z * z * scale
            xy, xz, yz = x * y * scale, x * z * scale, y * z * scale
            wx, wy, wz = w * x * scale, w * y * scale, w * z * scale
            return np.array([
                [1.0 - yy - zz, xy - wz, xz + wy, 0.0],
                [xy + wz, 1.0 - xx - zz, yz - wx, 0.0],
                [xz - wy, yz + wx, 1.0 - xx - yy, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ], dtype=np.float64)

        @staticmethod
        def quaternion_multiply(first, second):
            x1, y1, z1, w1 = np.asarray(first, dtype=np.float64)
            x2, y2, z2, w2 = np.asarray(second, dtype=np.float64)
            return np.array([
                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            ], dtype=np.float64)

    tf_transformations = _NumpyTransformations()


POINT_FIELD_DTYPES = {
    PointField.INT8: "i1",
    PointField.UINT8: "u1",
    PointField.INT16: "i2",
    PointField.UINT16: "u2",
    PointField.INT32: "i4",
    PointField.UINT32: "u4",
    PointField.FLOAT32: "f4",
    PointField.FLOAT64: "f8",
}


class LivoxMid360Adapter(Node):
    def __init__(self):
        super().__init__("livox_mid360_adapter")

        self.input_cloud_topic = self.declare_parameter(
            "input_cloud_topic", "/livox/lidar"
        ).value
        self.input_imu_topic = self.declare_parameter(
            "input_imu_topic", "/livox/imu"
        ).value
        self.output_cloud_topic = self.declare_parameter(
            "output_cloud_topic", "/utlidar/transformed_cloud"
        ).value
        self.output_raw_imu_topic = self.declare_parameter(
            "output_raw_imu_topic", "/utlidar/transformed_raw_imu"
        ).value
        self.output_imu_topic = self.declare_parameter(
            "output_imu_topic", "/utlidar/transformed_imu"
        ).value
        self.output_frame_id = self.declare_parameter("output_frame_id", "body").value

        roll = float(self.declare_parameter("roll", 0.0).value)
        pitch = float(self.declare_parameter("pitch", 0.0).value)
        yaw = float(self.declare_parameter("yaw", 0.0).value)
        self.translation = np.array(
            [
                float(self.declare_parameter("x", 0.0).value),
                float(self.declare_parameter("y", 0.0).value),
                float(self.declare_parameter("z", 0.0).value),
            ],
            dtype=np.float64,
        )
        self.rotation_quat = tf_transformations.quaternion_from_euler(
            roll, pitch, yaw
        )
        self.rotation = tf_transformations.quaternion_matrix(self.rotation_quat)[
            0:3, 0:3
        ]

        self.timestamp_scale_to_ms = float(
            self.declare_parameter("timestamp_scale_to_ms", 1.0e-6).value
        )
        self.timestamp_is_absolute = bool(
            self.declare_parameter("timestamp_is_absolute", True).value
        )
        self.filter_livox_tags = bool(
            self.declare_parameter("filter_livox_tags", True).value
        )
        self.identity_orientation = bool(
            self.declare_parameter("identity_orientation_for_slam", True).value
        )
        self.zero_linear_acceleration = bool(
            self.declare_parameter("zero_linear_acceleration_for_slam", True).value
        )

        self.filter_box_enabled = bool(
            self.declare_parameter("filter_box_enabled", True).value
        )
        self.x_filter_min = float(self.declare_parameter("x_filter_min", -0.7).value)
        self.x_filter_max = float(self.declare_parameter("x_filter_max", 0.2).value)
        self.y_filter_min = float(self.declare_parameter("y_filter_min", -0.35).value)
        self.y_filter_max = float(self.declare_parameter("y_filter_max", 0.35).value)
        self.z_filter_min = float(self.declare_parameter("z_filter_min", -0.75).value)
        self.z_filter_max = float(self.declare_parameter("z_filter_max", 0.25).value)
        surface_path = self.declare_parameter("self_filter_surface_path", "").value
        if not isinstance(surface_path, str):
            raise ValueError("self_filter_surface_path must be a string")
        self.surface_mask = (SurfaceVoxelMask.from_file(
            surface_path, self.output_frame_id, [roll, pitch, yaw], self.translation.tolist())
            if surface_path else None)

        self.cloud_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name="intensity", offset=12, datatype=PointField.FLOAT32, count=1
            ),
            PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
            PointField(name="time", offset=20, datatype=PointField.FLOAT32, count=1),
        ]
        self.output_cloud_dtype = np.dtype(
            {
                "names": ["x", "y", "z", "intensity", "ring", "time"],
                "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                "offsets": [0, 4, 8, 12, 16, 20],
                "itemsize": 24,
            }
        )
        self._cloud_dtype_layout = None
        self._cloud_input_dtype = None

        self.cloud_pub = self.create_publisher(
            PointCloud2, self.output_cloud_topic, 20
        )
        self.raw_imu_pub = self.create_publisher(Imu, self.output_raw_imu_topic, 50)
        self.imu_pub = self.create_publisher(Imu, self.output_imu_topic, 50)

        self.cloud_sub = self.create_subscription(
            PointCloud2, self.input_cloud_topic, self.cloud_callback, 20
        )
        self.imu_sub = self.create_subscription(
            Imu, self.input_imu_topic, self.imu_callback, 100
        )

    def is_in_filter_box(self, point):
        if not self.filter_box_enabled:
            return False
        return (
            self.x_filter_min < point[0] < self.x_filter_max
            and self.y_filter_min < point[1] < self.y_filter_max
            and self.z_filter_min < point[2] < self.z_filter_max
        )

    def transform_xyz(self, x, y, z):
        return self.rotation.dot(np.array([x, y, z], dtype=np.float64)) + self.translation

    def transform_vector(self, vector):
        data = self.rotation.dot(
            np.array([vector.x, vector.y, vector.z], dtype=np.float64)
        )
        out = Vector3()
        out.x = float(data[0])
        out.y = float(data[1])
        out.z = float(data[2])
        return out

    def point_cloud_dtype(self, msg):
        # Livox repeats its field layout every scan. Cache only the most recent
        # layout, and include every decoding property so variants/endian changes
        # cannot reuse an incompatible dtype.
        layout = (
            msg.is_bigendian,
            msg.point_step,
            tuple((field.name, field.offset, field.datatype, field.count)
                  for field in msg.fields),
        )
        if layout == self._cloud_dtype_layout:
            return self._cloud_input_dtype
        names = []
        formats = []
        offsets = []
        byte_order = ">" if msg.is_bigendian else "<"
        for field in msg.fields:
            if field.datatype not in POINT_FIELD_DTYPES:
                raise ValueError(
                    "unsupported PointField datatype {} for {}".format(
                        field.datatype, field.name
                    )
                )
            base = np.dtype(byte_order + POINT_FIELD_DTYPES[field.datatype])
            field_dtype = base if field.count == 1 else (base, (field.count,))
            names.append(field.name)
            formats.append(field_dtype)
            offsets.append(field.offset)
        dtype = np.dtype(
            {
                "names": names,
                "formats": formats,
                "offsets": offsets,
                "itemsize": msg.point_step,
            }
        )
        self._cloud_dtype_layout = layout
        self._cloud_input_dtype = dtype
        return dtype

    def cloud_callback(self, msg):
        names = {field.name for field in msg.fields}
        if not all(name in names for name in ("x", "y", "z")):
            self.get_logger().warn("Livox cloud has no x/y/z fields")
            return

        if msg.height != 1 or msg.row_step != msg.width * msg.point_step:
            self.get_logger().warn(
                "Livox cloud layout is not contiguous; dropping frame"
            )
            return

        try:
            raw = np.frombuffer(
                msg.data,
                dtype=self.point_cloud_dtype(msg),
                count=msg.width * msg.height,
            )
        except (TypeError, ValueError) as error:
            self.get_logger().warn("Cannot decode Livox cloud: {}".format(error))
            return

        intensity_field = "intensity" if "intensity" in names else None
        line_field = "line" if "line" in names else ("ring" if "ring" in names else None)
        time_field = (
            "timestamp"
            if "timestamp" in names
            else ("time" if "time" in names else None)
        )

        xyz = np.column_stack((raw["x"], raw["y"], raw["z"])).astype(
            np.float64, copy=False
        )
        # Nx3 GEMM dispatches to threaded BLAS on the NX; thread startup and
        # scheduling can block the same executor's high-rate IMU callbacks.
        # This fixed three-component contraction stays in NumPy's scalar loop.
        transformed_xyz = np.einsum(
            "ij,kj->ik", xyz, self.rotation, optimize=False
        ) + self.translation
        keep = np.isfinite(transformed_xyz).all(axis=1)
        if self.filter_box_enabled:
            inside_box = (
                (transformed_xyz[:, 0] > self.x_filter_min)
                & (transformed_xyz[:, 0] < self.x_filter_max)
                & (transformed_xyz[:, 1] > self.y_filter_min)
                & (transformed_xyz[:, 1] < self.y_filter_max)
                & (transformed_xyz[:, 2] > self.z_filter_min)
                & (transformed_xyz[:, 2] < self.z_filter_max)
            )
            keep &= ~inside_box
        if self.surface_mask is not None:
            keep &= ~self.surface_mask.contains(transformed_xyz)
        if self.filter_livox_tags and "tag" in names:
            return_type = np.bitwise_and(raw["tag"], np.uint8(0x30))
            keep &= (return_type == 0x00) | (return_type == 0x10)

        selected_xyz = transformed_xyz[keep]
        output = np.empty(selected_xyz.shape[0], dtype=self.output_cloud_dtype)
        output["x"] = selected_xyz[:, 0]
        output["y"] = selected_xyz[:, 1]
        output["z"] = selected_xyz[:, 2]
        output["intensity"] = raw[intensity_field][keep] if intensity_field else 0.0
        output["ring"] = raw[line_field][keep] if line_field else 0

        if time_field and output.size:
            raw_time = raw[time_field].astype(np.float64, copy=False)
            if self.timestamp_is_absolute:
                raw_time = raw_time - raw_time[0]
            point_time_ms = raw_time * self.timestamp_scale_to_ms
            output["time"] = np.maximum(point_time_ms[keep], 0.0)
        else:
            output["time"] = 0.0

        cloud_msg = PointCloud2()
        cloud_msg.header = deepcopy(msg.header)
        cloud_msg.header.frame_id = self.output_frame_id
        cloud_msg.height = 1
        cloud_msg.width = int(output.size)
        cloud_msg.fields = self.cloud_fields
        cloud_msg.is_bigendian = False
        cloud_msg.point_step = self.output_cloud_dtype.itemsize
        cloud_msg.row_step = cloud_msg.point_step * cloud_msg.width
        # Foxy's generated setter validates bytes one element at a time. An
        # unsigned-byte array takes its existing bulk buffer fast path while
        # preserving exactly the same PointCloud2 wire payload.
        cloud_msg.data = array("B", output.tobytes())
        cloud_msg.is_dense = True
        self.cloud_pub.publish(cloud_msg)

    def imu_callback(self, msg):
        transformed = deepcopy(msg)
        transformed.header.frame_id = self.output_frame_id
        transformed.angular_velocity = self.transform_vector(msg.angular_velocity)
        transformed.linear_acceleration = self.transform_vector(msg.linear_acceleration)

        q_in = [
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        ]
        q_out = tf_transformations.quaternion_multiply(self.rotation_quat, q_in)
        transformed.orientation.x = float(q_out[0])
        transformed.orientation.y = float(q_out[1])
        transformed.orientation.z = float(q_out[2])
        transformed.orientation.w = float(q_out[3])

        self.raw_imu_pub.publish(transformed)

        slam_imu = deepcopy(transformed)
        if self.identity_orientation:
            slam_imu.orientation.x = 0.0
            slam_imu.orientation.y = 0.0
            slam_imu.orientation.z = 0.0
            slam_imu.orientation.w = 1.0
        if self.zero_linear_acceleration:
            slam_imu.linear_acceleration.x = 0.0
            slam_imu.linear_acceleration.y = 0.0
            slam_imu.linear_acceleration.z = 0.0
        self.imu_pub.publish(slam_imu)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxMid360Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
