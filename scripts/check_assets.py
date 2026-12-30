"""Check the simulation source checkout without launching ROS or Gazebo."""
from pathlib import Path
import gzip
import json
import math
import xml.etree.ElementTree as ET
from zipfile import ZipFile
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "soyai_description"
SCENES = ROOT / "scenes"


def check(condition, description):
    if not condition:
        raise ValueError(description)


def check_floor1():
    config = SCENES / "floor1/config"
    for filename, mapping in (("lio.yaml", True), ("lio_nav.yaml", False)):
        params = yaml.safe_load((config / filename).read_text())["/**"]["ros__parameters"]
        common = params["common"]
        check(common["lid_topic"] == "/ouster/points_filtered" and
              common["imu_topic"] == "/ouster/imu" and common["imu_sensor_qos_depth"] == 1024,
              filename + " sensor inputs and IMU queue")
        check(params["preprocess"]["scan_line"] == 128 and params["preprocess"]["scan_rate"] == 10,
              filename + " OS1-128 Rev8 scan")
        check(params["publish"]["health_en"] is True and
              params["publish"]["map_en"] is mapping and params["pcd_save"]["pcd_save_en"] is mapping,
              filename + " health reporting and map saving")

    nav = yaml.safe_load((config / "nav2.yaml").read_text())
    controller = nav["controller_server"]["ros__parameters"]
    checker = controller["general_goal_checker"]
    check(checker["stateful"] is False and checker["xy_goal_tolerance"] == 0.024 and
          controller["FollowPath"]["xy_goal_tolerance"] == 0.024, "1F Nav2 goal checker")
    for name in ("global_costmap", "local_costmap"):
        check(nav[name][name]["ros__parameters"]["robot_radius"] == 0.48, "1F " + name + " radius")

    directory = ROOT / "maps/f1nav_2d"
    meta = yaml.safe_load((directory / "f1nav.yaml").read_text())
    resolution = meta["resolution"]
    check(meta["image"] == "f1nav.pgm" and meta["origin"] == [-5, -17, 0] and
          meta["negate"] == 0 and meta["mode"] == "trinary", "1F map metadata")
    check(resolution == nav["global_costmap"]["global_costmap"]["ros__parameters"]["resolution"] == 0.04,
          "1F map and global costmap resolution")
    with Image.open(directory / meta["image"]) as image:
        check(image.size == (1825, 2500) and image.getextrema() == (0, 254), "1F occupancy grid")
        for filename, count, width in (("survey.json", 18, 2), ("goals.json", 11, 3)):
            points = json.loads((config / filename).read_text())
            check(len(points) == count and points[-1][:2] == [0, 0], filename + " length and return")
            for index, point in enumerate(points, 1):
                label = f"{filename} waypoint {index}"
                check(len(point) == width and all(math.isfinite(v) for v in point), label)
                x = math.floor((point[0] - meta["origin"][0]) / resolution)
                # Map coordinates start at bottom left, PGM rows at top left.
                y = image.height - 1 - math.floor((point[1] - meta["origin"][1]) / resolution)
                check(0 <= x < image.width and 0 <= y < image.height and image.getpixel((x, y)) == 254,
                      label + " must be in free space")
    with ZipFile(directory / "lines.npz") as lines:
        check(sorted(lines.namelist()) == ["axis0.npy", "axis1.npy"] and lines.testzip() is None,
              "1F localization feature keys or checksum")
        for name in lines.namelist():
            with lines.open(name) as data:
                check(data.read(6) == b"\x93NUMPY", "1F invalid feature array " + name)


def main():
    for path in (ROOT / "src").glob("*/package.xml"):
        ET.parse(path)
    worlds = {}
    for name in ("loop_corridor", "floor16", "floor1"):
        check((SCENES / name / (name + "_gui.config")).is_file(), name + " camera")
        worlds[name] = ET.parse(SCENES / name / (name + ".sdf")).find("world")
        check(worlds[name] is not None, name)
    floor = worlds["floor16"]
    check(floor.get("name") == "floor16" and len(floor.findall(".//collision")) == 69,
          "16F world or collision count")
    check(len([m for m in floor.findall("model") if m.get("name", "").startswith("fixture_")]) == 4,
          "16F fire cabinets")
    lobby = worlds["floor1"]
    check(len(lobby.findall(".//collision/geometry/cylinder")) == 20 and
          len(lobby.findall(".//collision/geometry/box")) == 164,
          "1F columns and box collisions")
    for name, mesh, texture in (("floor16", "corridor", "interior.png"),
                                ("floor1", "lobby", "lobby.png")):
        world = worlds[name]
        check(world.get("name") == name and world.find(".//collision") is not None,
              name + " world or collisions")
        uri = world.findtext("model[@name='observed_surfaces']//mesh/uri")
        check(uri == f"model://{name}/{mesh}.obj", name + " mesh URI")
        assets = SCENES / name
        check(f"mtllib {mesh}.mtl" in (assets / f"{mesh}.obj").read_text().splitlines(), name + " OBJ")
        check(f"map_Kd {texture}" in (assets / f"{mesh}.mtl").read_text().splitlines(), name + " material")
        with Image.open(assets / texture) as atlas:
            atlas.verify()
    check(ET.parse(MODEL / "package.xml").findtext("name") == MODEL.name, "Model package")
    check(not list((ROOT / "src").glob("*_description/package.xml")), "Duplicate description package")
    for file in (MODEL / "urdf").glob("*.xacro"):
        ET.parse(file)
    meshes = set()
    variants = {
        "soyai": (True, True, "os"),
        "soyai_rev8": (True, True, "os"),
        "os1_rev8": (False, False, "os"),
        "fairy": (False, False, "fairy96"),
        "soyai_fairy": (True, True, "fairy96"),
        "soyai_mid360": (True, True, "mid360"),
        "soyai_no_lidar": (True, True, None),
        "ranger_mini_v3": (True, False, None),
        "os1": (False, False, "os"),
        "mid360": (False, False, "mid360"),
    }
    for name, (base, upper, lidar) in variants.items():
        model = ET.parse(MODEL / "urdf" / (name + ".urdf"))
        links = {link.attrib["name"] for link in model.findall("link")}
        for frame in ("base_link", "base_footprint"):
            check((frame in links) == base, name + " " + frame)
        check(("upper_assembly_link" in links) == upper, name + " upper assembly")
        for prefix in ("os", "mid360"):
            for suffix in ("_lidar", "_imu"):
                check((prefix + suffix in links) == (prefix == lidar), name + " " + prefix + suffix)
        for frame in ("fairy96_link", "fairy96_imu_link"):
            check((frame in links) == (lidar == "fairy96"), name + " " + frame)
        for joint in model.findall("joint"):
            for role in ("parent", "child"):
                check(joint.find(role).attrib["link"] in links, joint.attrib["name"])
        for mesh in model.iter("mesh"):
            uri = mesh.attrib["filename"]
            check(uri.startswith("package://soyai_description/meshes/"), uri)
            path = ROOT / uri.removeprefix("package://")
            check(path.resolve().parent == MODEL / "meshes" and path.stat().st_size > 1024, uri)
            meshes.add(uri)
    check(len(meshes) == 12, "Missing robot meshes")
    for cad in ("ranger_mini_v3", "upper_no_lidar", "ouster_os1", "ouster_os1_rev8", "livox_mid360", "robosense_fairy"):
        source = MODEL / "stp" / (cad + ".stp")
        if source.exists():
            with source.open("rb") as stream:
                check(stream.read(12) == b"ISO-10303-21", cad)
        else:
            with gzip.open(str(source) + ".gz", "rb") as stream:
                check(stream.read(12) == b"ISO-10303-21", cad)
    for name, lidar in {"os128": "ouster", "os128r8": "ouster_rev8",
                        "livox01": "mid360", "fairy96": "fairy"}.items():
        check((ROOT / "maps" / (name + ".lidar")).read_text().strip() == lidar, name)
        yaml_file = ROOT / "maps" / (name + "_2d") / (name + ".yaml")
        data = yaml.safe_load(yaml_file.read_text())
        check(math.isclose(data["resolution"], 0.05), name)
        with Image.open(yaml_file.parent / data["image"]) as image:
            check(image.getextrema() == (0, 254), name)
    config = ROOT / "src/ranger_upper_self_filter/config/os1_128_filtered.yaml"
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    check(params["publish"]["map_en"] and params["pcd_save"]["pcd_save_en"],
          "FAST-LIO requires both map accumulation and PCD saving for /map_save")
    check(params["preprocess"]["scan_line"] == 128, "Expected OS1-128 scan rows")
    check(params["common"]["lid_topic"] == "/ouster/points_filtered" and
          params["common"]["imu_topic"] == "/ouster/imu", "Unexpected FAST-LIO inputs")
    path = ROOT / "maps/ring_demo_1346_2d/ring_demo_1346.yaml"
    meta = yaml.safe_load(path.read_text())
    check(math.isclose(meta["resolution"], 0.05), "Map resolution")
    with Image.open(path.parent / meta["image"]) as image:
        check(image.size == (722, 584), "Map size")
        check(image.getextrema() == (0, 254),
              "Expected occupied (0) and free (254) cells")
    check_floor1()
    print(f"OK: {len(worlds)} worlds, {len(variants)} models, 6 CAD files, {len(meshes)} meshes, 4 lidar maps + legacy ring_demo_1346 + floor1 FAST-LIO/Nav2")


if __name__ == "__main__":
    main()
