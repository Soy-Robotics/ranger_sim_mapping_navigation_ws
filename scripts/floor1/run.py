"""Run the floor 1 Gazebo survey or 11-stop Nav2 acceptance test."""

import argparse
import json
import os
import shutil
import signal
import subprocess as sp
import sys
import time
from contextlib import ExitStack, contextmanager
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CONFIG = ROOT / "scenes/floor1/config"
MAP = Path("maps/f1nav_2d")


def validate_map():
    """Require matching scan features and a connected corridor for every goal."""
    import cv2
    import numpy as np
    import yaml

    with np.load(MAP / "lines.npz") as data:
        for name in ("axis0", "axis1"):
            a = data[name]
            if a.ndim != 2 or a.shape[1] != 2 or not len(a) or not np.isfinite(a).all():
                raise ValueError("Invalid laser landmark data")
    cfg = yaml.safe_load((MAP / "f1nav.yaml").read_text())
    if (
        cfg["image"] != "f1nav.pgm"
        or cfg["origin"] != [-5.0, -17.0, 0.0]
        or cfg["resolution"] != 0.04
    ):
        raise ValueError("Expected floor 1 map coordinates")
    img = cv2.imread(str(MAP / "f1nav.pgm"), cv2.IMREAD_GRAYSCALE)
    if img is None or img.shape != (2500, 1825):
        raise ValueError("Missing or invalid floor 1 occupancy grid")
    goals = np.asarray(json.loads(Path("goals.json").read_text()), float)
    if goals.shape != (11, 3) or not np.isfinite(goals).all() or np.any(goals[-1, :2]):
        raise ValueError("Expected 11 targets ending at the elevator lobby origin")
    x, y = np.floor((goals[:, :2] - cfg["origin"][:2]) / cfg["resolution"]).astype(int).T
    if np.any((x < 0) | (y < 0) | (x >= img.shape[1]) | (y >= img.shape[0])):
        raise ValueError("Goal outside map")
    dist = (
        cv2.distanceTransform((img[::-1] > 240).astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        * cfg["resolution"]
    )
    _, cc = cv2.connectedComponents((dist > 0.53).astype("uint8"), connectivity=4)
    if len(set(cc[y, x])) != 1 or dist[y, x].min() <= 0.63:
        raise ValueError("Insufficient goal clearance or disconnected goals")
    print(f"11 connected goals, minimum clearance {dist[y, x].min():.3f} m", flush=True)


@contextmanager
def process(cmd, log, **kwargs):
    # Limit shutdown to this specific child. Let ROS launch shut down Gazebo and its bridges.
    with open(log, "w") as f:
        child = sp.Popen(cmd, stdout=f, stderr=sp.STDOUT, start_new_session=True, **kwargs)
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=40)
                except sp.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=15)


def task(name, log):
    with open(log, "w") as stream:
        result = sp.run(
            [sys.executable, "-u", HERE / (name + ".py")],
            stdout=stream,
            stderr=sp.STDOUT,
            check=False,
        )
    text = Path(log).read_text(errors="replace")
    if result.returncode:
        raise RuntimeError(f"{log}\n{text[-1400:]}")
    print(name, text.splitlines()[-1] if text else "OK", flush=True)


def wait_for_sensor(sim, log, seed):
    expected = [
        f"RANGER_NOISE seed={seed} ",
        "184 external objects",
        "RANGER_RAYS matched=131072 first_scan=131072",
    ]
    for _ in range(120):
        if sim.poll() is not None:
            break
        content = log.read_text(errors="replace")
        if all(s in content for s in expected):
            return
        time.sleep(1)
    raise RuntimeError(f"Could not confirm the Rev8 noise model and ray check. Inspect {log}")


def start_view(stack, mode):
    stack.enter_context(
        process(
            ["rviz2", "-d", CONFIG / (mode + ".rviz"), "--ros-args", "-p", "use_sim_time:=true"],
            f"logs/{mode}_rviz.log",
        )
    )
    for suffix, kind, data in [
        ("", "StringMsg", 'data: "ranger_mini_v3_upper"'),
        ("/offset", "Vector3d", "x: -2.25, y: 0, z: 1.38"),
    ]:
        cmd = [
            "ign",
            "service",
            "-s",
            "/gui/follow" + suffix,
            "--reqtype",
            "ignition.msgs." + kind,
            "--reptype",
            "ignition.msgs.Boolean",
            "--timeout",
            "4000",
            "--req",
            data,
        ]
        for _ in range(3):
            if "data: true" in sp.run(cmd, capture_output=True, text=True, check=False).stdout:
                break
            time.sleep(1)


def survey(stack):
    frames = stack.enter_context(
        process([sys.executable, "-u", HERE / "keyframes.py"], "logs/keyframes.log")
    )
    task("survey", "logs/survey.log")
    if "SURVEY_COMPLETE" not in Path("logs/survey.log").read_text() or frames.poll() is not None:
        raise RuntimeError("Incomplete survey or keyframe capture")
    time.sleep(4)
    result = sp.check_output(
        ["ros2", "service", "call", "/map_save", "std_srvs/srv/Trigger", "{}"],
        text=True,
        timeout=125,
    )
    Path("logs/save.log").write_text(result)
    if "success=True" not in result or Path("maps/f1.pcd").stat().st_size < 256:
        raise RuntimeError("FAST-LIO map save failed")
    if frames.wait(timeout=10) != 0:
        raise RuntimeError("Keyframe capture failed")


def phase(mode, headless, seed):
    active = sp.check_output(["ros2", "node", "list", "--no-daemon", "--spin-time", "2"], text=True)
    if active.strip():
        raise RuntimeError(
            f"Simulation domain 100 is in use. Close the previous simulation first.\n{active}"
        )
    log = Path(f"logs/{mode}.log")
    print(f"Starting {mode}, Rev8 seed {seed}. Log: {log}", flush=True)
    cmd = [
        "ros2",
        "launch",
        HERE / "bringup.launch.py",
        "phase:=" + mode,
        "headless:=" + str(headless).lower(),
        "preview:=" + str(not headless).lower(),
    ]
    with ExitStack() as stack:
        sim = stack.enter_context(
            process(cmd, log, env={**os.environ, "RANGER_NOISE_SEED": str(seed)})
        )
        wait_for_sensor(sim, log, seed)
        if not headless:
            start_view(stack, mode)
        if mode == "mapping":
            survey(stack)
        else:
            for name in ("check_nav", "stationary", "plancheck"):
                task(name, f"logs/{name}.log")
            task("tour", "live/tour.log")
            # Capture the truth sample immediately following the final TF observation.
            time.sleep(3)
            task("crosscheck", "logs/crosscheck.log")
            print("PASS: 11 goals within 5 cm. See crosscheck.json.", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["mapping", "nav", "all"])
    p.add_argument("--headless", action="store_true", help="Without Gazebo GUI or RViz")
    p.add_argument("--map-dir", type=Path, help="nav only: f1nav_2d from a previous survey")
    args = p.parse_args()
    if args.map_dir and args.mode != "nav":
        p.error("--map-dir requires nav")
    if not __debug__:
        p.error("Do not disable validation with python -O")
    from ament_index_python.packages import get_package_prefix
    from ranger_gazebo.maps import require_sim

    require_sim()
    if os.environ.get("IGN_PARTITION") != "soy_sim_100":
        p.error("Source scripts/env.sh in this workspace")
    for pkg in ("fast_lio", "ranger_gazebo", "ranger_mapping_test_scene", "ouster_os1_sim"):
        if Path(get_package_prefix(pkg)).resolve() != (ROOT / "install" / pkg).resolve():
            p.error(f"Rebuild and source this workspace first ({pkg})")
    os.environ.update(
        RANGER_LIDAR="ouster_rev8",
        RANGER_SIM_ROS_DOMAIN_ID="100",
        FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / "src/ranger_gazebo/config/fastdds_cloud.xml"),
        OPENBLAS_NUM_THREADS="1",
        PYTHONUNBUFFERED="1",
    )
    source = args.map_dir.resolve() if args.map_dir else ROOT / MAP
    run = ROOT / "runs" / "floor1" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    run.mkdir(parents=True)
    print(f"Output: {run}", flush=True)
    os.chdir(run)
    for d in ("logs", "live", "maps"):
        Path(d).mkdir()
    for f in ("survey.json", "goals.json"):
        shutil.copyfile(CONFIG / f, f)
    if args.mode in ("mapping", "all"):
        phase("mapping", args.headless, 1230)
        task("align_map", "logs/align_map.log")
    else:
        for name in ("f1nav.yaml", "f1nav.pgm", "lines.npz"):
            MAP.mkdir(exist_ok=True)
            shutil.copyfile(source / name, MAP / name)
    validate_map()
    if args.mode in ("nav", "all"):
        phase("nav", args.headless, 231230)


if __name__ == "__main__":
    main()
