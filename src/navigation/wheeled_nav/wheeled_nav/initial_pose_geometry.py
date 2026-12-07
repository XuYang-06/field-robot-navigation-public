"""Planar reference-point conversion for RViz, without ROS dependencies.

Only XY changes from base center to the aligned LIO/sensor origin. Z retains
the existing localization seed convention; this is not a full SE(3) extrinsic.
"""
import math


def base_to_sensor_pose(position, quaternion, covariance, offset_x, offset_y):
    """Return (position, normalized quaternion, covariance) for a 2D base seed.

    Covariance ordering is ROS (x, y, z, roll, pitch, yaw). The yaw uncertainty
    and its cross terms propagate through the planar lever arm, J C J^T.
    """
    if len(position) != 3 or len(quaternion) != 4 or len(covariance) != 36:
        raise ValueError('Expected XYZ, XYZW quaternion and 6x6 covariance')
    if not all(math.isfinite(value) for value in
               (*position, *quaternion, *covariance, offset_x, offset_y)):
        raise ValueError('Initial pose, covariance and sensor offsets must be finite')
    norm = math.hypot(*quaternion)
    if norm <= 1e-12 or not math.isfinite(norm):
        raise ValueError('Initial pose quaternion must have a nonzero finite norm')
    qx, qy, qz, qw = (value / norm for value in quaternion)
    # This topic is exclusively the RViz 2D tool. Tilted sensor seeds still use
    # /initialpose directly; silently flattening them would change their intent.
    if abs(qx) > 1e-6 or abs(qy) > 1e-6:
        raise ValueError('Base initial pose must be planar; use /initialpose for a 3D sensor seed')
    for row in range(6):
        if covariance[6 * row + row] < 0.:
            raise ValueError('Initial pose covariance has a negative variance')
        for col in range(row):
            if not math.isclose(covariance[6 * row + col], covariance[6 * col + row],
                                rel_tol=1e-9, abs_tol=1e-12):
                raise ValueError('Initial pose covariance must be symmetric')
    yaw = math.atan2(2. * (qw * qz + qx * qy), 1. - 2. * (qy * qy + qz * qz))
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    dx = cos_yaw * offset_x - sin_yaw * offset_y
    dy = sin_yaw * offset_x + cos_yaw * offset_y
    output_position = (position[0] + dx, position[1] + dy, position[2])
    lever = (-dy, dx, 0., 0., 0., 0.)
    output_covariance = [
        covariance[6 * row + col]
        + lever[row] * covariance[6 * 5 + col]
        + covariance[6 * row + 5] * lever[col]
        + lever[row] * covariance[35] * lever[col]
        for row in range(6) for col in range(6)
    ]
    if not all(math.isfinite(value) for value in (*output_position, *output_covariance)):
        raise ValueError('Initial pose conversion overflowed')
    return output_position, (qx, qy, qz, qw), output_covariance
