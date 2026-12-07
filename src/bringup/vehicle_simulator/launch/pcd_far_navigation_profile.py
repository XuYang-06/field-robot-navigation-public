"""FAR route/controller settings shared by real PCD and private simulation.

Keep this module free of ROS imports so both launch paths can use the same
geometry and a parameter-only regression can check the profile independently.
The caller owns sensor inputs, localization, time and Sport command isolation.
"""


def apply_far_adapter_profile(parameters):
    """Give FAR the supported PCD layer; leave local sensor limits unchanged."""
    parameters.update({
        # Covers the ~35 x 35 m mapped scene even from a corner. This is the
        # map support radius, not the radius of real/simulated observations.
        "layer_tracking.local_radius": 55.0,
        "global_route.enabled": False,
        "dynamic_obstacles.enabled": False,
    })


def apply_far_planner_profile(parameters, profile_name, max_speed, reverse_distance_limit):
    """Use FAR's route with the same local checks in both execution paths."""
    if profile_name not in ("standard", "competition"):
        raise ValueError("Unsupported FAR PCD profile: " + str(profile_name))
    parameters.update({
        "global_route.path_topic": "/far_planner/global_path",
        # A 5 x 5 support patch avoids fictitious slopes from 10 cm cells;
        # raw step, obstacle, source freshness and ownership checks remain.
        "grid.slope_filter_radius": 2,
        "control.allow_reverse": True,
        "control.reverse_distance_limit": reverse_distance_limit,
        "raw.turning_use_planning_radius": True,
        # Match swept-path clearance, 1.2 s at the selected speed and a 3 cm
        # cell margin. This also allows reaching valid nearby FAR goals.
        "raw.forward_max_x": (
            max(0.40, float(parameters["grid.inflation_radius"]) +
                1.2 * float(max_speed) + 0.03)
            if profile_name == "competition" else 0.70
        ),
    })


def apply_far_native_profile(parameters, sensor_offset_x, robot_ground_offset, planning_radius):
    """Keep FAR's sensor/body coordinates and clearance aligned to control."""
    parameters.update({
        "odom_sensor_offset_x": sensor_offset_x,
        "vehicle_height": robot_ground_offset,
        "native_path_clearance": float(planning_radius),
    })
