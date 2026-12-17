"""Offline editor and Nav2; use demo:=true for a hardware-free simulation."""

import json
import math
import os
import tempfile
import yaml

from songling_navigation.offline_nav.sensors import nav2_sensor_config
from songling_navigation.offline_nav.behavior import navigation_tree_files
from songling_navigation.offline_nav.maps import DEFAULT_CLEARANCE_M, finite

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def apply_vehicle_preview(config, preview):
    footprint = [(finite(x), finite(y)) for x, y in preview["footprint"]]
    clearance = finite(preview["clearance_m"])
    if len(footprint) < 3 or not DEFAULT_CLEARANCE_M <= clearance <= 5.0:
        raise ValueError("Vehicle preview requires a polygon and a clearance between 0.65 and 5 m")
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
    padding = finite(local.get("footprint_padding", 0.01))
    if clearance < max(math.hypot(abs(x) + padding, abs(y) + padding) for x, y in footprint):
        raise ValueError("Vehicle preview clearance must cover the padded footprint")
    local["footprint"] = json.dumps(footprint)
    global_map.pop("footprint", None)
    global_map["robot_radius"] = clearance
    return clearance


def nodes(context):
    share = get_package_share_directory("songling_navigation")
    get = lambda key: LaunchConfiguration(key).perform(context)
    params = get("params_file")
    use_lidar = get("use_lidar").lower() == "true"
    motion = get("enable_motion").lower() == "true"
    preview_file = get("vehicle_preview_file")
    demo = get("demo").lower() == "true"
    mxes_interface = get("mxes_interface")
    if mxes_interface:
        if demo or motion:
            raise ValueError("MXES 联调要求关闭仿真和运动输出")
        preview_file = os.path.join(share, "config", "large_vehicle_preview.yaml")
    if preview_file and motion:
        raise ValueError("Vehicle preview requires enable_motion:=false")
    minimum_clearance = DEFAULT_CLEARANCE_M
    if not use_lidar or preview_file:
        with open(params) as stream:
            config = nav2_sensor_config(yaml.safe_load(stream), use_lidar)
        if preview_file:
            with open(preview_file) as stream:
                minimum_clearance = apply_vehicle_preview(config, yaml.safe_load(stream))
        with tempfile.NamedTemporaryFile(mode="w", prefix="songling-offline-nav2-", suffix=".yaml", delete=False) as stream:
            yaml.safe_dump(config, stream)
            params = stream.name
    map_path = get("map")
    args = [
        "--ros",
        "--host",
        get("host"),
        "--port",
        get("port"),
        "--store",
        get("store"),
    ]
    if map_path:
        args += ["--map", map_path]
    if demo:
        args += ["--demo"]
    if get("sample_map").lower() == "true":
        args += ["--sample-map"]
    if motion:
        args += ["--enable-motion"]
    trees = navigation_tree_files(os.path.join(share, "behavior_trees"), use_lidar)
    overrides = {
        "use_sim_time": False,
        "odom_topic": get("odom_topic"),
        "default_nav_to_pose_bt_xml": str(trees["goal"]),
        "default_nav_through_poses_bt_xml": str(trees["route"]),
    }
    specs = [
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_behaviors", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator"),
    ]
    if preview_file:
        # Planning does not need any servers capable of commanding motion.
        specs = [("nav2_planner", "planner_server")]
    result = [
        Node(
            package="songling_navigation",
            executable="offline_map_editor",
            arguments=args,
            parameters=[{
                "odom_topic": get("odom_topic"),
                "use_lidar": use_lidar,
                "minimum_clearance_m": minimum_clearance,
                "mxes_interface": mxes_interface,
                "start_planner_on_pose": bool(preview_file),
            }],
            output="screen",
        )
    ]
    for package, executable in specs:
        result.append(
            Node(
                package=package,
                executable=executable,
                name=executable,
                parameters=[params, overrides],
                output="screen",
                remappings=[("cmd_vel", "/offline_nav/cmd_vel")],
            )
        )
    result.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="offline_lifecycle_manager",
            output="screen",
            parameters=[
                {
                        "autostart": not preview_file,
                    "use_sim_time": False,
                    "node_names": [name for _, name in specs],
                }
            ],
        )
    )
    if demo:
        result.append(
            Node(
                package="songling_navigation",
                executable="offline_demo_robot",
                output="screen",
                parameters=[
                    {
                        "map_yaml": map_path,
                        "store": get("store"),
                        "sample_map": get("sample_map").lower() == "true",
                        "use_lidar": use_lidar,
                    }
                ],
            )
        )
    return result


def generate_launch_description():
    share = get_package_share_directory("songling_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "demo",
                default_value="false",
                description="Publish simulated TF, odom and /scan",
            ),
            DeclareLaunchArgument(
                "enable_motion",
                default_value="false",
                description="Allow final velocity gate output",
            ),
            DeclareLaunchArgument(
                "sample_map",
                default_value="false",
                description="Use the synthetic map for regression tests",
            ),
            DeclareLaunchArgument(
                "map", default_value="", description="Optional original ROS map YAML"
            ),
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="8080"),
            DeclareLaunchArgument("odom_topic", default_value="/odom"),
            DeclareLaunchArgument("mxes_interface", default_value="",
                                  description="SocketCAN interface for read-only MXES feedback"),
            DeclareLaunchArgument(
                "use_lidar", default_value="true",
                description="Use laser obstacle layers and require fresh scans; false uses the annotated map only",
            ),
            DeclareLaunchArgument(
                "store",
                default_value=os.path.expanduser(
                    "~/.local/share/songling/offline_maps/xidian_hangzhou_lvxuelu177"
                ),
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(share, "config", "offline_nav2.yaml"),
            ),
            DeclareLaunchArgument(
                "vehicle_preview_file", default_value="",
                description="Optional vehicle footprint and clearance for planning with motion disabled",
            ),
            OpaqueFunction(function=nodes),
        ]
    )
