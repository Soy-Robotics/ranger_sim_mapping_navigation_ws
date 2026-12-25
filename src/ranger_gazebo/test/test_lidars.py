"""Check the installed, assembled sensor models without starting Gazebo."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory as share


@pytest.mark.parametrize("kind,expected", [
    ("fairy", {"fairy96_link", "fairy96_imu_link"}),
    ("none", set()), ("mid360", {"mid360_lidar", "mid360_imu"}),
    ("ouster_rev8", {"os_lidar", "os_imu"}),
    ("ouster", {"os_lidar", "os_imu"})])
def test_sensor_mount(kind, expected, monkeypatch):
    monkeypatch.setenv("RANGER_LIDAR",kind)
    model = ET.fromstring(subprocess.check_output(
        ["ros2","run","ranger_mapping_test_scene","prepare_scene","--urdf"]))
    sensors = list(model.iter("sensor"))
    livox = model.find("./gazebo/plugin[@name='soyai::Mid360']")
    assert (livox is not None) == (kind=="mid360")
    os1 = model.find("./gazebo/plugin[@name='soyai::OS1']")
    assert (os1 is not None) == (kind=="ouster")
    rev8 = model.find("./gazebo/plugin[@name='soyai::OS1Rev8']")
    assert (rev8 is not None) == (kind == "ouster_rev8")
    frames={s.findtext("gz_frame_id") for s in sensors}
    fairy = model.find("./gazebo/plugin[@name='soyai::Fairy']")
    assert (fairy is not None) == (kind == "fairy")
    plugin = {"fairy": fairy, "mid360": livox, "ouster": os1, "ouster_rev8": rev8, "none": None}[kind]
    if plugin is not None:
        frames.add(plugin.findtext("frame_id"))
        package = {"fairy": "robosense_fairy", "mid360": "livox_mid360", "ouster": "ouster_os1", "ouster_rev8": "ouster_os1_rev8"}[kind]
        assert plugin.get("filename") == "lib" + package + "_system.so"
        assert all(s.get("type")!="gpu_lidar" for s in sensors)
        assert model.find(f"link[@name='{plugin.findtext('body_name')}']") is not None
    assert frames==expected
    assert len(sensors)+int(plugin is not None)==len(expected)
    for m in model.iter("mesh"):
        pkg,name = m.get("filename").removeprefix("package://").split("/",1)
        assert (Path(share(pkg))/name).is_file()
    mesh_uris = [m.get("filename") for m in model.iter("mesh")]
    assert all(uri.startswith("package://soyai_description/meshes/") for uri in mesh_uris)
    assert sum(uri.endswith("/upper_no_lidar.stl") for uri in mesh_uris) == 1
    assert sum(uri.endswith("/ouster_os1.stl") for uri in mesh_uris) == (kind == "ouster")
    assert sum("/mid360_" in uri for uri in mesh_uris) == (5 if kind == "mid360" else 0)
    assert sum(uri.endswith("/robosense_fairy.stl") for uri in mesh_uris) == (kind == "fairy")
    assert sum(uri.endswith("/ouster_os1_rev8.stl") for uri in mesh_uris) == (kind == "ouster_rev8")
    if not expected:
        return
    mid = kind=="mid360"
    config = {"mid360": "mid360.yaml", "fairy": "fairy96.yaml", "ouster": "os1_128_filtered.yaml", "ouster_rev8": "os1_rev8.yaml"}[kind]
    p = yaml.safe_load((Path(share("ranger_upper_self_filter"))/"config"/config).read_text())["/**"]["ros__parameters"]
    if fairy is not None:
        assert p["common"]["lid_topic"] == fairy.findtext("topic") + "/points" == "/fairy96/points"
        assert p["common"]["imu_topic"] == "/fairy96/imu"
        assert p["preprocess"]["lidar_type"] == 2 and p["preprocess"]["timestamp_unit"] == 0
        assert p["preprocess"]["scan_line"] == int(fairy.findtext("channels")) == 96
        assert sensors[0].findtext("topic") == "/fairy96/imu_raw"
        assert sensors[0].findtext("update_rate") == "200"
        assert fairy.findtext("imu_frame") == "fairy96_imu_link"
        origin = model.find("joint[@name='fairy96_mount_joint']/origin")
        assert origin.get("xyz") == "0.20688 0 0.3117079"
        imu = model.find("joint[@name='fairy96_imu_mount']/origin")
        pose = np.fromstring(sensors[0].findtext("pose"), sep=" ")
        assert np.allclose(pose, np.fromstring(imu.get("xyz")+" "+imu.get("rpy"), sep=" "))
        # URDF specifies the IMU in lidar coordinates, FAST-LIO needs the inverse.
        c, d, e = np.cos(pose[3:])
        u, v, z = np.sin(pose[3:])
        r = np.array([[e,-z,0],[z,e,0],[0,0,1]]) @ np.array(
            [[d,0,v],[0,1,0],[-v,0,d]]) @ np.array([[1,0,0],[0,c,-u],[0,u,c]])
        assert np.allclose(r.T, np.reshape(p["mapping"]["extrinsic_R"], (3,3)), atol=1e-9)
        assert np.allclose(-r.T @ pose[:3], p["mapping"]["extrinsic_T"], atol=1e-9)
        assert p["publish"]["map_en"] and p["pcd_save"]["pcd_save_en"]
        return
    if mid:
        assert p["common"]["lid_topic"]==livox.findtext("topic")=="/livox/lidar"
        assert p["preprocess"]["scan_line"]==4
        pose=livox.findtext("scan_pose")
    else:
        if rev8 is not None:
            assert sensors[0].findtext("update_rate") == "1000"
            assert p["mapping"]["det_range"] == 250.0
            assert model.find("joint[@name='os_mount_joint']/origin").get("xyz") == "0.20688 0 0.3117079"
            assert model.find("joint[@name='os_lidar_mount']/origin").get("xyz") == "0 0 0.038195"
            assert model.find("joint[@name='os_imu_mount']/origin").get("xyz") == "0.017 0 -0.03055"
        assert plugin.findtext("topic")=="/ouster"
        assert plugin.findtext("imu_frame")=="os_imu"
        assert plugin.findtext("soy_mask").lower()=="true"
        assert p["preprocess"]["scan_line"]==128
        pose=plugin.findtext("scan_pose")
    imu = next(s for s in sensors if s.get("type")=="imu")
    assert p["common"]["imu_topic"] == imu.findtext("topic")
    assert p["preprocess"]["lidar_type"] == (1 if mid else 3)
    a = [float(x) for x in pose.split()]
    b = [float(x) for x in imu.findtext("pose").split()]
    assert [a[i]-b[i] for i in range(3)] == pytest.approx(p["mapping"]["extrinsic_T"])
    assert p["publish"]["map_en"] and p["pcd_save"]["pcd_save_en"]


def test_default_os1(monkeypatch):
    monkeypatch.delenv("RANGER_LIDAR", raising=False)
    robot = ET.fromstring(subprocess.check_output(
        ["ros2", "run", "ranger_mapping_test_scene", "prepare_scene", "--urdf"]))
    assert robot.find("./gazebo/plugin[@name='soyai::OS1']") is not None
    assert robot.find("./gazebo/plugin[@name='soyai::OS1Rev8']") is None
    assert robot.find("./gazebo/plugin[@name='soyai::Fairy']") is None
    assert robot.find("./gazebo/plugin[@name='soyai::Mid360']") is None
    from ranger_gazebo.maps import default_map
    for kind, name in (("fairy", "fairy96"), ("ouster", "os128"), ("ouster_rev8", "os128r8"), ("mid360", "livox01")):
        assert default_map(kind).name == name + ".yaml"
