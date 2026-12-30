"""Check the simulation source checkout without launching ROS or Gazebo."""
from pathlib import Path
import gzip
import math
import xml.etree.ElementTree as ET
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "soyai_description"
SCENES = ROOT / "scenes"


def check(condition, description):
    if not condition:
        raise ValueError(description)


def main():
    for path in (ROOT / "src").glob("*/package.xml"):
        ET.parse(path)
    cameras = {
        "loop_corridor": "loop_corridor_gui.config",
        "mapping_test": "gui.config",
        "high_speed_corridor": "high_speed_gui.config",
        "floor16": "floor16_gui.config",
    }
    for name, camera in cameras.items():
        check((SCENES / name / camera).is_file(), name + " camera")
    worlds = {}
    for name in (*cameras, "stand"):
        worlds[name] = ET.parse(SCENES / name / (name + ".sdf")).find("world")
        check(worlds[name] is not None, name)
    floor = worlds["floor16"]
    check(floor.get("name") == "floor16" and len(floor.findall(".//collision")) == 69,
          "16F world or collision count")
    check(len([m for m in floor.findall("model") if m.get("name", "").startswith("fixture_")]) == 4,
          "16F fire cabinets")
    check(floor.findtext(".//mesh/uri") == "model://floor16/corridor.obj", "16F mesh URI")
    assets = SCENES / "floor16"
    check("mtllib corridor.mtl" in (assets / "corridor.obj").read_text().splitlines(), "16F OBJ")
    check("map_Kd interior.png" in (assets / "corridor.mtl").read_text().splitlines(), "16F material")
    with Image.open(assets / "interior.png") as atlas:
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
    print(f"OK: {len(worlds)} worlds, {len(variants)} models, 6 CAD files, {len(meshes)} meshes, 4 lidar maps + legacy ring_demo_1346")


if __name__ == "__main__":
    main()
