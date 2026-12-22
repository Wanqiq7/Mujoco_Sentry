"""Validate the installed custom executor profile before starting a session."""

RETIRED_SERVER_KEYS = frozenset({
    "bt_navigator", "planner_server", "controller_server", "behavior_server",
    "recoveries_server", "waypoint_follower", "velocity_smoother", "map_server",
    "lifecycle_manager", "lifecycle_manager_navigation", "lifecycle_manager_map",
    "global_costmap", "local_costmap",
})


def executor_parameters(profile, source="navigation profile"):
    try:
        retired = RETIRED_SERVER_KEYS.intersection(profile)
        if retired:
            raise ValueError(f"retired server sections: {', '.join(sorted(retired))}")
        parameters = profile["nav_executor"]["ros__parameters"]
        for name in ("controller", "planner", "prior_map"):
            if not isinstance(parameters[name], dict) or not parameters[name]:
                raise ValueError(f"missing executor section: {name}")
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f"Invalid custom nav_executor profile {source}: {error}") from error
    return parameters


def apply_rmuc_route(nav, route):
    """Validate the whole experiment before changing any executor inputs."""
    import math

    def number(value):
        return type(value) in (float, int) and math.isfinite(value)

    fields = {"profile", "resolution", "cruise_mps", "passages", "cost_scaling_factor"}
    if not isinstance(route, dict) or set(route) - {"registration"} != fields or route["profile"] != "tunnel-time-v1":
        raise RuntimeError(f"Expected tunnel-time-v1 with fields {sorted(fields)}")
    if "registration" in route:
        registration = route["registration"]
        voxels = ("target_voxel_resolution", "source_voxel_resolution")
        if not isinstance(registration, dict) or set(registration) != {*voxels, "plane_knn"}:
            raise RuntimeError("Expected both voxel resolutions and plane_knn in rmuc-navigation.registration")
        if any(not number(registration[k]) or registration[k] <= 0 for k in voxels):
            raise RuntimeError("Expected positive finite voxel resolutions")
        if type(registration["plane_knn"]) is not int or registration["plane_knn"] < 4:
            raise RuntimeError("Expected integer plane_knn >= 4")
    if route["resolution"] != 0.05:
        raise RuntimeError("tunnel-time-v1 requires 0.05 m ROGMap cells")
    for field in ("cost_scaling_factor", "cruise_mps"):
        if not number(route[field]) or route[field] <= 0:
            raise RuntimeError(f"Expected positive finite rmuc-navigation.{field}")
    values = route["passages"]
    if not isinstance(values, list) or len(values) != 24 or not all(map(number, values)):
        raise RuntimeError("Expected four numeric six-element RMUC passage rows")
    for i in range(0, len(values), 6):
        axis, _, low, high, forward, reverse = values[i:i + 6]
        if axis not in (0, 1) or low >= high or min(forward, reverse) < 0:
            raise RuntimeError(f"Invalid RMUC passage row {1 + i // 6}")
    planner = nav["planner"]
    if not all(isinstance(planner.get(key), dict) for key in ("smac_2d", "rog_map")):
        raise RuntimeError("tunnel-time-v1 requires SMAC 2D and ROGMap")
    if planner["smac_2d"].get("use_esdf_cost") is not True:
        raise RuntimeError("tunnel-time-v1 requires use_esdf_cost")
    nav["prior_map"]["cost_scaling_factor"] = float(route["cost_scaling_factor"])
    planner["rog_map"].update(resolution=route["resolution"], inflation_resolution=route["resolution"])
    planner["smac_2d"].update(
        route_model="time", cruise_mps=float(route["cruise_mps"]), passages=list(map(float, values))
    )
