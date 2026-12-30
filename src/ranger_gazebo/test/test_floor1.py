"""Validate the source-workspace floor 1 launch without starting any ROS node."""

import json
import runpy
import shutil
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / "scripts/floor1"
CONFIG = ROOT / "scenes/floor1/config"


def test_floor1_profiles(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", "100")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("RANGER_LIDAR", "ouster_rev8")
    monkeypatch.setenv("RANGER_NOISE_SEED", "231230")
    monkeypatch.chdir(tmp_path)
    grid = Path("maps/f1nav_2d")
    shutil.copytree(ROOT / grid, grid)
    shutil.copyfile(CONFIG / "goals.json", "goals.json")
    validate = runpy.run_path(str(SCRIPTS / "run.py"))["validate_map"]
    validate()
    bringup = runpy.run_path(str(SCRIPTS / "bringup.launch.py"))
    assert bringup["CONFIG"] == CONFIG
    for phase in ("mapping", "nav"):
        ctx = LaunchContext()
        ctx.launch_configurations.update(phase=phase, headless="true", preview="false")
        actions = bringup["setup"](ctx)
        args = dict(actions[0].launch_arguments)
        assert args["scene"] == "floor1"
        assert args["drive_topic"] == ("/sim/precision_cmd" if phase == "nav" else "/cmd_vel")
        profile = CONFIG / ("lio_nav.yaml" if phase == "nav" else "lio.yaml")
        params = yaml.safe_load(profile.read_text())["/**"]["ros__parameters"]
        assert params["common"]["imu_sensor_qos_depth"] == 1024
        assert params["pcd_save"]["pcd_save_en"] == (phase == "mapping")

    invalid = json.loads(Path("goals.json").read_text())
    invalid[0][0] = -100
    Path("goals.json").write_text(json.dumps(invalid))
    with pytest.raises(ValueError, match="outside map"):
        validate()
