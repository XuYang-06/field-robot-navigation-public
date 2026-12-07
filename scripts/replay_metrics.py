import collections
import json
import math
from pathlib import Path


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def stats(values):
    values = sorted(float(v) for v in values if v is not None and math.isfinite(v))
    if not values:
        return {"count": 0}
    return {"count": len(values), "min": values[0],
            "median": values[int((len(values) - 1) * .5)],
            "p95": values[int((len(values) - 1) * .95)], "max": values[-1]}


def path_metrics(points, start=None, has_yaw=False):
    """Polyline turn curvature is a proxy, not a continuous-curve proof."""
    clean = []
    for p in points:
        p = [p["x"], p["y"], p.get("yaw", 0)] if isinstance(p, dict) else list(p)
        if len(p) < 2 or not all(math.isfinite(v) for v in p):
            raise ValueError("Path contains an invalid point")
        if not clean or math.dist(p[:2], clean[-1][:2]) > 1e-8:
            clean.append(p)
    edges = [(math.dist(a[:2], b[:2]), math.atan2(b[1] - a[1], b[0] - a[0]))
             for a, b in zip(clean, clean[1:])]
    turns = [abs(wrap(b[1] - a[1])) for a, b in zip(edges, edges[1:])]
    curvature = [t / ((a[0] + b[0]) * .5)
                 for t, a, b in zip(turns, edges, edges[1:])]
    result = {"points": len(points), "distinct_xy_points": len(clean),
              "length_m": sum(e[0] for e in edges),
              "first_tangent_rad": edges[0][1] if edges else None,
              "max_vertex_turn_deg": math.degrees(max(turns, default=0)),
              "polyline_curvature_proxy_abs_per_m": stats(curvature)}
    if start is not None and edges:
        result["initial_tangent_error_deg"] = math.degrees(abs(wrap(edges[0][1] - start[2])))
        result["start_gap_m"] = math.dist(start[:2], clean[0][:2])
    if has_yaw and edges:
        heading_curvature = [abs(wrap(b[2] - a[2])) / edge[0]
                             for a, b, edge in zip(clean, clean[1:], edges)]
        reverse = [math.cos(wrap(edge[1] - a[2])) < 0
                   for a, edge in zip(clean, edges)]
        result["pose_yaw_curvature_abs_per_m"] = stats(heading_curvature)
        result["reverse_edges"] = sum(reverse)
        result["direction_changes"] = sum(a != b for a, b in zip(reverse, reverse[1:]))
        if start is not None:
            result["initial_pose_yaw_error_deg"] = math.degrees(abs(wrap(clean[0][2] - start[2])))
    return result


def command_class(speed, omega, threshold=.01):
    if abs(speed) > threshold:
        return "translation_and_rotation" if abs(omega) > threshold else "translation_only"
    return "rotation_only" if abs(omega) > threshold else "zero_or_below_0.01"


def command_metrics(commands, end=None, max_hold=.25):
    """Limit holds over missing telemetry; unobserved periods stay unclassified."""
    rows = sorted(commands, key=lambda r: r["t"])
    counts, duration = collections.Counter(), collections.defaultdict(float)
    reversals = {"angular": [], "linear": []}
    prior = {"angular": None, "linear": None}
    unknown = 0.
    runs = []
    for index, row in enumerate(rows):
        v = row.get("speed", row.get("linear", [0])[0])
        w = row.get("yaw_rate", row.get("angular", [0, 0, 0])[2])
        kind = command_class(v, w)
        counts[kind] += 1
        next_t = rows[index + 1]["t"] if index + 1 < len(rows) else end
        dt = max(0., next_t - row["t"]) if next_t is not None else 0.
        hold = min(dt, max_hold)
        duration[kind] += hold
        unknown += dt - hold
        if not runs or runs[-1]["class"] != kind or row["t"] > runs[-1]["end"] + 1e-6:
            runs.append({"class": kind, "start": row["t"], "end": row["t"] + hold})
        else:
            runs[-1]["end"] = row["t"] + hold
        for axis, value in (("angular", w), ("linear", v)):
            sign = 1 if value > .02 else -1 if value < -.02 else 0
            old = prior[axis]
            if sign and old and sign != old[1]:
                reversals[axis].append({"t": row["t"], "from_t": old[0],
                                        "gap_s": row["t"] - old[0]})
            if sign:
                prior[axis] = (row["t"], sign)
    return {"samples": len(rows), "sample_classes": dict(counts),
            "estimated_seconds": dict(duration), "unobserved_gap_seconds": unknown,
            "max_hold_seconds": max_hold,
            "angular_sign_reversals": reversals["angular"],
            "linear_sign_reversals": reversals["linear"],
            "longest_runs": sorted((dict(r, duration_s=r["end"] - r["start"]) for r in runs),
                                   key=lambda r: r["duration_s"], reverse=True)[:8]}
