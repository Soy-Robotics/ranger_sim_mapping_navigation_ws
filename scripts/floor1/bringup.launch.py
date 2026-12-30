"""Floor 1 Rev8 bringup. run.py owns the run directory and the action client."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, RosTimer, SetUseSimTime
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from ranger_gazebo.maps import checked_map, require_sim

HERE = Path(__file__).resolve().parent
CONFIG = HERE.parents[1] / "scenes/floor1/config"


def setup(context):
    require_sim()
    mode = LaunchConfiguration("phase").perform(context)
    nav = mode == "nav"
    output = Path.cwd()
    if os.environ.get("RANGER_LIDAR") != "ouster_rev8" or "RANGER_NOISE_SEED" not in os.environ:
        raise RuntimeError("Start with scripts/floor1/run.py from the sourced workspace")

    def include(package, filename, **args):
        path = Path(get_package_share_directory(package)) / "launch" / filename
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items()
        )

    def node(package, executable, params=None, **kwargs):
        return Node(
            package=package,
            executable=executable,
            output="screen",
            parameters=[{"use_sim_time": True, **(params or {})}],
            **kwargs,
        )

    def companion(name):
        return ExecuteProcess(
            cmd=["python3", "-u", str(HERE / (name + ".py"))], cwd=str(output), output="screen"
        )

    gazebo = include(
        "ranger_gazebo",
        "gazebo_sim.launch.py",
        scene="floor1",
        headless=LaunchConfiguration("headless"),
        drive_topic="/sim/precision_cmd" if nav else "/cmd_vel",
    )
    pipeline = [
        gazebo,
        node(
            "ranger_upper_self_filter",
            "self_filter",
            name="ranger_upper_self_filter",
            params={
                "input_topic": "/ouster/points",
                "output_topic": "/ouster/points_filtered",
                "tolerance_m": 0.075,
                "frame_id": "os_lidar",
                "navigation_slice": False,
                "os1_rev8": True,
            },
        ),
        node("ouster_os1_sim", "os1_fastlio", {"os1_rev8": True}),
        SetUseSimTime(True),
    ]
    params = [str(CONFIG / ("lio_nav.yaml" if nav else "lio.yaml")), {"use_sim_time": True}]
    if not nav:
        params.append(
            {"map_file_path": ParameterValue(str(output / "maps/f1.pcd"), value_type=str)}
        )
    # Keep the original IMU timestamps. Only the point cloud needs conversion.
    estimator = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        output="screen",
        parameters=params,
        remappings=[("/ouster/points_filtered", "/sim/ouster/fastlio")],
    )
    pipeline.append(RosTimer(period=2.0, actions=[estimator]))
    if not nav:
        if LaunchConfiguration("preview").perform(context) == "true":
            pipeline.append(companion("wide"))
        return pipeline

    def scan(name, topic, low):
        return node(
            "pointcloud_to_laserscan",
            "pointcloud_to_laserscan_node",
            name=name,
            remappings=[("cloud_in", "/ouster/points_filtered"), ("scan", topic)],
            params={
                "target_frame": "os_lidar",
                "min_height": low,
                "max_height": 0.147,
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "angle_increment": 0.006136,
                "scan_time": 0.1,
                "range_min": 0.4,
                "range_max": 30.0,
                "use_inf": True,
            },
        )

    path = checked_map(output / "maps/f1nav_2d/f1nav.yaml")
    nav2 = RewrittenYaml(
        source_file=str(CONFIG / "nav2.yaml"),
        param_rewrites={"robot_radius": "0.48", "scan_topic": "/scan_localization"},
        convert_types=True,
    )
    # The audit node is the sole consumer of Gazebo truth during navigation.
    return pipeline + [
        *(companion(name) for name in ("lio_odom", "locate", "precision", "audit", "trail")),
        scan("pointcloud_to_laserscan", "/scan", -0.593),
        scan("localization_scan", "/scan_localization", -0.153),
        node(
            "nav2_map_server", "map_server", name="map_server", params={"yaml_filename": str(path)}
        ),
        node(
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            name="lifecycle_manager_localization",
            params={"autostart": True, "node_names": ["map_server"]},
        ),
        include(
            "nav2_bringup",
            "navigation_launch.py",
            params_file=nav2,
            use_sim_time="true",
            autostart="true",
            use_composition="False",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("phase", choices=["mapping", "nav"]),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("preview", default_value="false"),
            OpaqueFunction(function=setup),
        ]
    )
