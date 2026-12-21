"""Check the simulation source checkout without launching ROS or Gazebo."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "src/ranger_mini_v3_upper_description"
SCENES = ROOT / "src/ranger_mapping_test_scene/worlds"


def check(condition, description):
    if not condition:
        raise ValueError(description)


def main():
    for path in (ROOT / "src").glob("*/package.xml"):
        ET.parse(path)
    for name in ("loop_corridor", "mapping_test", "high_speed_corridor"):
        world = ET.parse(SCENES / (name + ".sdf")).find("world")
        check(world is not None, name)
    model = ET.parse(MODEL / "urdf/ranger_mini_v3_upper.urdf")
    links = {link.attrib["name"] for link in model.findall("link")}
    check({"base_footprint", "base_link", "os_lidar", "os_imu"} <= links,
          "Missing robot frames")
    for joint in model.findall("joint"):
        for role in ("parent", "child"):
            check(joint.find(role).attrib["link"] in links, joint.attrib["name"])
    meshes = {m.attrib["filename"] for m in model.iter("mesh")}
    check(len(meshes) >= 4, "Missing robot meshes")
    for uri in meshes:
        path = ROOT / "src" / uri.removeprefix("package://")
        check(path.resolve().is_relative_to(MODEL) and path.stat().st_size > 1024, uri)
    path = ROOT / "maps/ring_demo_1346_2d/ring_demo_1346.yaml"
    meta = yaml.safe_load(path.read_text())
    check(math.isclose(meta["resolution"], 0.05), "Map resolution")
    with Image.open(path.parent / meta["image"]) as image:
        check(image.size == (722, 584), "Map size")
        check(image.getextrema() == (0, 254),
              "Expected occupied (0) and free (254) cells")
    print(f"OK: 3 worlds, {len(links)} links, {len(meshes)} meshes, ring_demo_1346")


if __name__ == "__main__":
    main()
