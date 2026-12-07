"""Rigid marker geometry for a parking pose in front of a truss."""
import math
import numpy as np


def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0, 0, 0, 1]) or
            not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-5)):
        raise ValueError('expected a finite rigid 4x4 transform')
    return t


def parking_pose(front_extent, clearance):
    # Truss X points outward from its nearest front surface; Z points up.
    if any(v is None or not math.isfinite(v) or v <= 0 for v in (front_extent, clearance)):
        raise ValueError('measure body centre to foremost vehicle edge and clearance')
    t = np.diag([-1., -1., 1., 1.])
    t[0, 3] = front_extent + clearance
    return t


def target_from_markers(observed, anchors, body_from_camera, front_extent,
                        clearance=.10, translation_agreement=.05,
                        rotation_agreement=math.radians(8)):
    camera = rigid(body_from_camera)
    ids = sorted(set(observed) & set(anchors))
    if not ids:
        raise ValueError('no configured target marker visible')
    candidates = [camera @ rigid(observed[i]) @ np.linalg.inv(rigid(anchors[i]))
                  for i in ids]
    for a in candidates:
        for b in candidates:
            angle = math.acos(float(np.clip((np.trace(a[:3, :3].T @ b[:3, :3])-1)/2, -1, 1)))
            if (np.linalg.norm(a[:3, 3]-b[:3, 3]) > translation_agreement or
                    angle > rotation_agreement):
                raise ValueError('marker poses disagree; check mounting, ID mapping or pose ambiguity')
    u, _, vh = np.linalg.svd(sum(t[:3, :3] for t in candidates))
    body_from_truss = np.eye(4)
    correction = np.diag([1., 1., np.linalg.det(u @ vh)])
    body_from_truss[:3, :3] = u @ correction @ vh
    body_from_truss[:3, 3] = np.mean([t[:3, 3] for t in candidates], axis=0)
    target = body_from_truss @ parking_pose(front_extent, clearance)
    return target, ids
