"""Frozen, sparse self-surface cells in the adapter output frame.

This module never learns or expands a mask. The file producer owns sampling,
held-out validation and any explicitly chosen neighbour cells. Runtime work is
bounded integer encoding plus searchsorted, with no NxM distances or BLAS.
"""
import json
import math
from pathlib import Path

import numpy as np


class SurfaceVoxelMask:
    RESOLUTION = .02
    MAX_FILE_BYTES = 32 * 1024 * 1024
    MAX_VOXELS = 1000000
    MAX_GRID_CELLS = 2**31 - 1

    @classmethod
    def from_file(cls, filename, frame_id, rpy, translation):
        path = Path(filename).expanduser()
        if not path.is_absolute():
            raise ValueError("self surface mask path must be absolute")
        try:
            with path.open("rb") as source:
                payload = source.read(cls.MAX_FILE_BYTES + 1)
            if len(payload) > cls.MAX_FILE_BYTES:
                raise ValueError("self surface mask exceeds file size limit")
            document = json.loads(payload)
        except (OSError, UnicodeError, json.JSONDecodeError) as error:
            raise ValueError("Cannot read self surface mask: " + str(path)) from error
        return cls(document, frame_id, rpy, translation)

    @staticmethod
    def _vector(value, name):
        if (not isinstance(value, (list, tuple)) or len(value) != 3 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                    not math.isfinite(v) for v in value)):
            raise ValueError("self surface mask needs finite XYZ: " + name)
        return np.asarray(value, dtype=np.float64)

    def __init__(self, document, frame_id, rpy, translation):
        if (not isinstance(document, dict) or
                type(document.get("schema_version")) is not int or
                document["schema_version"] != 1):
            raise ValueError("unsupported self surface mask schema_version")
        if not isinstance(frame_id, str) or not frame_id or document.get("frame_id") != frame_id:
            raise ValueError("self surface mask frame does not match adapter output frame")
        resolution = document.get("resolution")
        if (isinstance(resolution, bool) or not isinstance(resolution, (int, float)) or
                not math.isfinite(resolution) or
                not math.isclose(resolution, self.RESOLUTION, rel_tol=0., abs_tol=1e-12)):
            raise ValueError("self surface mask resolution must be 0.02 m")
        mount = document.get("mount")
        if not isinstance(mount, dict):
            raise ValueError("self surface mask requires mount fingerprint")
        for name, current in (("rpy", rpy), ("translation", translation)):
            recorded = self._vector(mount.get(name), "mount." + name)
            expected = self._vector(list(current), "adapter." + name)
            if not np.allclose(recorded, expected, rtol=0., atol=1e-9):
                raise ValueError("self surface mask mount mismatch; recapture after changing " + name)
        self._origin = self._vector(document.get("origin"), "origin")
        shape = document.get("shape")
        if (not isinstance(shape, list) or len(shape) != 3 or
                any(type(v) is not int or v <= 0 for v in shape)):
            raise ValueError("self surface mask shape must contain three positive integers")
        cells = shape[0] * shape[1] * shape[2]
        if cells > self.MAX_GRID_CELLS:
            raise ValueError("self surface mask grid exceeds integer encoding bound")
        self._shape = np.asarray(shape, dtype=np.int64)
        self._upper = self._origin + self.RESOLUTION * self._shape
        if not np.isfinite(self._upper).all() or not np.all(self._upper > self._origin):
            raise ValueError("self surface mask bounds cannot represent this origin and shape")
        voxels = document.get("voxels")
        if not isinstance(voxels, list) or not 1 <= len(voxels) <= self.MAX_VOXELS:
            raise ValueError("self surface mask needs a nonempty bounded voxel list")
        for voxel in voxels:
            if (not isinstance(voxel, list) or len(voxel) != 3 or
                    any(type(v) is not int or not 0 <= v < shape[axis]
                        for axis, v in enumerate(voxel))):
                raise ValueError("self surface mask voxel is not a valid integer grid index")
        indices = np.asarray(voxels, dtype=np.int64)
        self._codes = np.unique(self._encode(indices))
        for array in (self._origin, self._shape, self._upper, self._codes):
            array.flags.writeable = False

    def _encode(self, indices):
        return (indices[:, 0] * self._shape[1] + indices[:, 1]) * self._shape[2] + indices[:, 2]

    def contains(self, xyz):
        """Return exact frozen-cell membership; nonfinite/outside points miss."""
        points = np.asarray(xyz, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("self surface lookup requires an Nx3 point array")
        result = np.zeros(len(points), dtype=bool)
        candidates = np.flatnonzero(np.isfinite(points).all(axis=1))
        if not len(candidates):
            return result
        # Older NumPy versions can raise on NaN comparisons under strict
        # floating-point handling. Apply finite selection before comparing.
        finite_points = points[candidates]
        in_bounds = ((finite_points >= self._origin).all(axis=1) &
                     (finite_points < self._upper).all(axis=1))
        candidates = candidates[in_bounds]
        if not len(candidates):
            return result
        # Bounds checks happen BEFORE conversion, so NaN/Inf/huge outside
        # points cannot overflow the integer cast or alias a valid mask cell.
        indices = np.floor((points[candidates] - self._origin) / self.RESOLUTION).astype(np.int64)
        valid = ((indices >= 0) & (indices < self._shape)).all(axis=1)
        candidates, indices = candidates[valid], indices[valid]
        codes = self._encode(indices)
        positions = np.searchsorted(self._codes, codes)
        in_range = positions < len(self._codes)
        matched = np.zeros(len(codes), dtype=bool)
        matched[in_range] = self._codes[positions[in_range]] == codes[in_range]
        result[candidates] = matched
        return result
