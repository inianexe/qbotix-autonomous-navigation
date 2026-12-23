"""Build simulation-only Nav2 parameters without modifying the hardware profile."""

import copy
import json


def navigation_parameters(base, footprint):
    cfg = copy.deepcopy(base)
    for key in ("route_server", "docking_server"):
        cfg.pop(key, None)
    bt = cfg["bt_navigator"]["ros__parameters"]
    bt.update(
        global_frame="sim/map", robot_base_frame="sim/base_link", odom_topic="/sim/odom"
    )
    cfg["controller_server"]["ros__parameters"]["odom_topic"] = "/sim/odom"
    cfg["velocity_smoother"]["ros__parameters"].update(
        odom_topic="/sim/odom", feedback="CLOSED_LOOP"
    )
    for key in ("local_costmap", "global_costmap"):
        a = cfg[key][key]["ros__parameters"]
        a.update(
            global_frame="sim/odom" if key == "local_costmap" else "sim/map",
            robot_base_frame="sim/base_link",
            footprint=json.dumps([[float(x) for x in p] for p in footprint]),
            track_unknown_space=True,
            plugins=["static_layer", "obstacle_layer", "inflation_layer"],
        )
        a.pop("terrain_layer", None)
        a["static_layer"] = {
            "plugin": "nav2_costmap_2d::StaticLayer",
            "map_topic": "/sim/map",
            "map_subscribe_transient_local": True,
            "subscribe_to_updates": False,
        }
        a["obstacle_layer"] = {
            "plugin": "nav2_costmap_2d::ObstacleLayer",
            "enabled": True,
            "observation_sources": "scan",
            "scan": {
                "topic": "/sim/scan",
                "data_type": "LaserScan",
                "clearing": False,
                "marking": True,
                "obstacle_max_range": 12.0,
                "obstacle_min_range": 0.0,
                "max_obstacle_height": 3.0,
            },
        }
    behavior = cfg["behavior_server"]["ros__parameters"]
    behavior.update(
        local_frame="sim/odom", global_frame="sim/map", robot_base_frame="sim/base_link"
    )
    for key in (
        "local_costmap_topic",
        "global_costmap_topic",
        "local_footprint_topic",
        "global_footprint_topic",
    ):
        behavior[key] = "/sim/" + behavior[key].lstrip("/")
    monitor = cfg["collision_monitor"]["ros__parameters"]
    monitor.update(
        base_frame_id="sim/base_link",
        odom_frame_id="sim/odom",
        cmd_vel_in_topic="/sim/cmd_vel_smoothed",
        cmd_vel_out_topic="/sim/cmd_vel",
        state_topic="/sim/collision_monitor_state",
        observation_sources=["scan"],
    )
    monitor.pop("cloud", None)
    monitor["scan"] = {"type": "scan", "topic": "/sim/scan", "enabled": True}
    for zone in monitor["polygons"]:
        monitor[zone].pop("footprint_topic", None)
        monitor[zone]["points"] = json.dumps([[float(x) for x in p] for p in footprint])

    def settings(item):
        if not isinstance(item, dict):
            return
        if "ros__parameters" in item:
            item["ros__parameters"]["use_sim_time"] = False
            item["ros__parameters"]["enable_stamped_cmd_vel"] = False
        for child in item.values():
            settings(child)

    settings(cfg)
    return cfg
