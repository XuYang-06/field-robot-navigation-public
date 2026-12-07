"""Opt-in single-route authority; imported by the real launch and its tests."""


def apply_unified_route_profile(planner, bridge, far):
    # Ground support, footprint, source ages, extrinsics, speed and lookahead
    # remain the effective real PCD/FAR profile assembled by the caller.
    planner.update({
        "unified_route.enabled": True,
        "unified_route.minimum_speed": 0.15,
        "unified_route.minimum_yaw_rate": 0.15,
        "local_priority.enabled": True,
        "competition.recovery_enabled": False,
        "control.allow_reverse": False,
    })
    bridge.update({
        "require_shared_obstacles": True,
        "shared_obstacles_topic": "/go2_ground_nav/shared_obstacles",
    })
    far.update({
        "terrain_snapshot_health_contract": True,
        "terrain_snapshot_max_age": 0.5,
    })
