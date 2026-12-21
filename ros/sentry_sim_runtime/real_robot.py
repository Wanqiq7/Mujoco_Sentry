"""Apply the CAD-derived simulation profile to existing navigation parameters."""

import json
import math


def navigation_radius(profile):
    """Return the chassis radius shared by the executor's map and MINCO."""
    return float(profile.get("navigation_radius", profile["chassis_radius"]))


def navigation_footprint(profile, points=16):
    radius = navigation_radius(profile)
    return [
        [radius * math.cos(angle), radius * math.sin(angle)]
        for angle in [2.0 * math.pi * i / points for i in range(points)]
    ]


def configure_navigation(parameters, profile):
    nav = parameters["nav_executor"]["ros__parameters"]
    planner = nav["planner"]
    prior_map = nav["prior_map"]
    planning_radius = navigation_radius(profile)
    footprint = json.dumps(navigation_footprint(profile))
    prior_map["footprint"] = footprint
    prior_map["footprint_padding"] = 0.02
    prior_map.pop("robot_radius", None)
    prior_map["inflation_radius"] = max(
        prior_map.get("inflation_radius", 0.0), planning_radius + 0.02
    )
    planner["corridor"]["robot_radius"] = planning_radius
    planner["minco_optimizer"]["collision_dist"] = planning_radius
    planner["minco_optimizer"]["safe_dist"] = max(
        planning_radius + 0.15, planner["minco_optimizer"]["safe_dist"]
    )
    planner["rog_map"]["map_sliding"]["center_offset"] = profile["body_to_base"]
    projection = planner["rog_map"]["projection"]
    projection["tunnel_height_delta_min"] = max(
        projection["tunnel_height_delta_min"], profile["robot_height"]
    )
