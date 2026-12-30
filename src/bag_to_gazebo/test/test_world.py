"""Generated SDF structure, camera, and planar geometry regression checks."""

import copy
import json
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest

from bag_to_gazebo.world import export


@pytest.fixture
def room():
    return {
        "floor": [-4, -2, 4, 2],
        "boxes": [
            ["door", 3, -1, 3.2, 1, 0, 2.2, "door"],
            ["roof", -4, -2, 4, 2, 3, 3.2, "roof"],
        ],
        "columns": [["col", 0, 1, .3, 3]],
    }


@pytest.fixture
def assets(tmp_path):
    out = tmp_path / "my scene" / "test_world"
    out.mkdir(parents=True)
    for asset in ("scene.obj", "scene.mtl", "texture.png"):
        (out / asset).touch()
    return out


def test_sdf(room, assets):
    old = copy.deepcopy(room)
    track = [[-2, 0, .65], [2, 0, .65]]
    result = export(room, track, assets, assets.name)
    json.dumps(result, allow_nan=False)
    assert room == old
    assert result["collision_count"] == 4
    assert result["cylinders"] == 1
    assert result["nearest"] == "col"
    assert result["start_safe"] and result["connected"] and result["track_safe"]
    assert result["min_clearance_m"] == pytest.approx(.7)
    assert result["plane_length_m"] == 4.
    assert not result["warnings"]
    world = ET.parse(assets / "test_world.sdf").find("world")
    assert world.get("name") == assets.name
    assert len(world.findall(".//collision")) == 4
    assert len(world.findall(".//visual")) == 1
    assert world.findtext(".//mesh/uri") == "model://test_world/scene.obj"
    assert world.findtext("model[@name='door']/pose") == "3.1 0 1.1 0 0 0"
    assert world.findtext("model[@name='col']//cylinder/radius") == "0.3"
    assert world.findtext("model[@name='floor']//box/size") == "8 4 0.1"
    gui = (assets / "test_world_gui.config").read_text().split("\n", 1)[1]
    xml = ET.fromstring(f"<config>{gui}</config>")
    assert xml.findtext(".//engine") == "ogre"
    pose = np.fromstring(xml.findtext(".//camera_pose"), sep=" ")
    assert pose == pytest.approx(result["camera_pose"])
    assert pose[0] == -2 and pose[5] == 0
    plan = cv2.imdecode(np.frombuffer((assets / "plan.png").read_bytes(), np.uint8), 1)
    assert plan.std() > 1


def test_cannot_jump_over_wall(room, assets):
    room["boxes"].append(["thin", .9, -2, .91, 2, 0, .2, "panel"])
    stats = export(room, [[-2, 0, .65], [2, 0, .65]], assets, assets.name)
    assert not stats["connected"]
    assert stats["start_safe"]
    assert not stats["track_safe"]
    assert stats["min_clearance_m"] == 0
    assert stats["nearest"] == "thin"
    assert stats["warnings"]


def test_corner_before_segment_endpoint(room, assets):
    room["columns"].clear()
    room["floor"] = [-4, -4, 4, 4]
    room["boxes"].append(["edge", 0, 0, 1, 1, 0, .4, "wall"])
    result = export(room, [[-2, .5, .65], [.5, -1.5, .65]], assets, assets.name)
    assert result["min_clearance_m"] == pytest.approx(2.75 / np.hypot(2.5, 2))


def test_single_start_in_obstacle(room, assets):
    result = export(room, [[0, 1, .5]], assets, assets.name)
    assert not result["connected"]
    assert not result["start_safe"]
    assert result["start_clearance_m"] == 0
    assert result["warnings"]


@pytest.mark.parametrize("name", ["../escape", "/path", "space bad", ""])
def test_reject_invalid_name(name, room, assets):
    with pytest.raises(ValueError):
        export(room, [[1, 2, .5]], assets, name)


def test_invalid_shape(room, assets):
    room["columns"][0][3] = float("nan")
    with pytest.raises(ValueError):
        export(room, [[0, 0, .5]], assets, assets.name)
