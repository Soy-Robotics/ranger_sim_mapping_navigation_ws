"""Run after a sourced simulation build. No simulator or hardware is started."""
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory as share
from ranger_gazebo import DEFAULT_SCENE, SCENES
from ranger_gazebo.maps import named_map, checked_map, require_sim, convert
from ranger_gazebo.motion_control_node import MotionControlNode as Drive


@pytest.mark.parametrize("scene,world_name,spawn", [
    ("loop_corridor", "ranger_loop_corridor", [-13.5, -10.5, .02, 0, 0, 0]),
    ("floor16", "floor16", [0, 0, .02, 0, 0, 0]),
    ("floor1", "floor1", [0, 0, .02, 0, 0, .0287]),
])
def test_scene(monkeypatch, tmp_path, scene, world_name, spawn):
    assert DEFAULT_SCENE == 'loop_corridor'
    assert set(SCENES) == {'loop_corridor', 'floor16', 'floor1'}
    package = Path(share('ranger_mapping_test_scene'))
    assert (package / 'config' / f'{scene}_gui.config').is_file()
    monkeypatch.setenv('TMPDIR', str(tmp_path))
    if scene == DEFAULT_SCENE:
        monkeypatch.delenv('RANGER_SCENE', raising=False)
    else:
        monkeypatch.setenv('RANGER_SCENE', scene)
    monkeypatch.setenv('RANGER_LIDAR', 'ouster_rev8')
    output = subprocess.check_output(
        ['ros2', 'run', 'ranger_mapping_test_scene', 'prepare_scene'], text=True)
    world = ET.parse(output.strip().splitlines()[-1]).find('world')
    assert world.get('name') == world_name
    robot = world.find("model[@name='ranger_mini_v3_upper']")
    assert list(map(float, robot.findtext('pose').split())) == spawn
    if scene == DEFAULT_SCENE:
        return
    assets = package / 'worlds' / scene
    files = {'floor1': ('lobby.obj', 'lobby.mtl', 'lobby.png'),
             'floor16': ('corridor.obj', 'corridor.mtl', 'interior.png')}[scene]
    mesh = assets / files[0]
    assert world.findtext("model[@name='observed_surfaces']//mesh/uri") == mesh.resolve().as_uri()
    for name in files:
        assert (assets / name).is_file()
    world.remove(robot)
    assert len(world.findall('.//collision')) == {'floor1': 184, 'floor16': 69}[scene]
    if scene == 'floor1':
        assert len(world.findall('.//collision/geometry/cylinder')) == 20


def test_geometry(monkeypatch):
    monkeypatch.setenv('RANGER_LIDAR','ouster')
    model = ET.fromstring(subprocess.check_output(
        ['ros2', 'run', 'ranger_mapping_test_scene', 'prepare_scene', '--urdf']))
    def origin(joint, key='xyz'):
        return list(map(float, model.find(f"./joint[@name='{joint}']/origin").get(key).split()))
    for wheel, x, y in [('fl',1,1),('fr',1,-1),('rl',-1,1),('rr',-1,-1)]:
        assert origin(wheel+'_steering_joint')[:2] == [x*Drive.HALF_L, y*Drive.HALF_W]
        radius = model.find(f"./link[@name='{wheel}_wheel_link']/collision/geometry/cylinder")
        assert float(radius.get('radius')) == Drive.WHEEL_RADIUS
        contacts = model.findall(f"./link[@name='{wheel}_wheel_link']/collision")
        assert len(contacts) == 2
        for shape in contacts:
            assert float(shape.find('origin').get('rpy').split()[0]) == pytest.approx(math.pi/2)
        shoulder = contacts[1].find('geometry/cylinder')
        assert float(shoulder.get('radius')) < Drive.WHEEL_RADIUS
        assert float(shoulder.get('length')) == pytest.approx(.08)
        assert float(radius.get('length')) < float(shoulder.get('length'))
    chain = ['base_footprint_joint','upper_assembly_mount','os_mount_joint','os_lidar_mount']
    assert sum(origin(j)[2] for j in chain) == pytest.approx(.6929)
    assert sum(origin(j)[0] for j in chain) == pytest.approx(.2037)
    assert origin('os_lidar_mount','rpy')[2] == pytest.approx(math.pi)
    cfg = Path(share('ranger_upper_self_filter')) / 'config/os1_128_filtered.yaml'
    ext = yaml.safe_load(cfg.read_text())['/**']['ros__parameters']['mapping']
    assert origin('os_imu_mount','rpy')[2] == pytest.approx(math.pi)
    assert ext['extrinsic_R'] == [-1,0,0,0,-1,0,0,0,1]
    x,y,z = origin('os_imu_mount')
    assert [x,y,-z] == pytest.approx(ext['extrinsic_T'])


def test_map(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','100')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    pcd, target = named_map('demo01',tmp_path)
    with pytest.raises(ValueError):
        named_map('../escape',tmp_path)
    target.parent.mkdir()
    target.write_text('image: test.pgm\nresolution: 0.05\norigin: [0,0,0]\n')
    with pytest.raises(ValueError):
        checked_map(target)
    (target.parent/'test.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    assert checked_map(target) == target
    with pytest.raises(FileExistsError):
        convert(pcd,target)


def test_domain(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','0')
    with pytest.raises(RuntimeError):
        require_sim()

@pytest.mark.parametrize('origin,yaw,center', [
    ([-30.,-24.], 0., [-13.,-10.]),
    ([-4.,-4.], 0., [13.,10.]),
    ([0.,0.], math.pi/2, [-14.,17.]),
])
def test_map_view(tmp_path, origin, yaw, center):
    from PIL import Image
    from ranger_gazebo.maps import fit_nav_view
    Image.new('L',(680,560)).save(tmp_path/'ring.pgm')
    meta = tmp_path/'map.yaml'
    meta.write_text(yaml.safe_dump(dict(image='ring.pgm', origin=origin+[yaw], resolution=.05)))
    template = Path(share('ranger_gazebo'))/'config/nav.rviz'
    view = fit_nav_view(template, meta, tmp_path/'nav.rviz')
    views = yaml.safe_load(view.read_text())['Visualization Manager']['Views']
    current = views['Current']
    assert [current['X'],current['Y']] == pytest.approx(center)
    assert current['Scale'] > 0
    assert views['Saved'][0]['Target Frame'] == 'base_footprint'

def test_steering_interlock_and_spin():
    """A stop holds the last steering direction, but never the drive speed."""
    from unittest.mock import Mock
    from rclpy.time import Time

    drive = object.__new__(Drive)
    clock = Mock()
    drive.get_clock = lambda: clock
    drive.last_cmd_time = drive.last_update = Time(seconds=1)
    drive.current_vx = drive.current_vy = drive.output_vx = drive.output_vy = 0.
    drive.current_wz = drive.output_wz = .03
    drive.wheel_pos = {'fl': (Drive.HALF_L, Drive.HALF_W)}
    drive.steering_joints = {'fl': 'angle'}
    drive.joint_positions = {'angle': 0.}
    drive.wheel_pubs = {'fl': Mock()}
    drive.steer_pubs = {'fl': Mock()}
    for key in ('steering_target','aligned_angle','last_direction','wheel_target'):
        setattr(drive, key, {'fl': 0.})
    drive.drive_aligned = {'fl': False}

    def tick(ms):
        clock.now.return_value = Time(nanoseconds=1000000000 + ms*1000000)
        drive.update()

    tick(20)
    target = drive.last_direction['fl']
    assert target == pytest.approx(-math.atan2(Drive.HALF_L, Drive.HALF_W))
    assert drive.wheel_target['fl'] == 0.
    drive.joint_positions['angle'] = target
    tick(60)
    assert drive.wheel_target['fl'] < 0.
    tick(500)
    assert drive.current_wz == 0.
    assert drive.wheel_target['fl'] == 0.
    assert drive.last_direction['fl'] == target

def test_os1_floor_estimate(tmp_path):
    import numpy as np
    from ranger_gazebo.maps import os1_floor
    nominal=-0.664365
    x,y=np.meshgrid(np.linspace(-2,28,65),np.linspace(0,21,64))
    z=.0026*x+.0042*y-.675
    z[::7,:]+=.16
    samples=np.column_stack((x.ravel(),y.ravel(),z.ravel())).astype('<f4')
    path=tmp_path/'tilted.pcd'
    path.write_bytes(b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA binary\n"+samples.tobytes())
    assert os1_floor(path,nominal)==pytest.approx((.0026,.0042,-.675),abs=1.e-5)
    path.write_bytes(b"DATA ascii\n")
    assert os1_floor(path,nominal)==(0.,0.,nominal)
