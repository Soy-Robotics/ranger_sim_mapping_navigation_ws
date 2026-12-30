"""Tests for the bag format, scan matcher, frame conventions and output protection."""
import struct
from types import SimpleNamespace

import numpy as np
import pytest

from bag_to_gazebo.cli import options, validate
from bag_to_gazebo.odometry import (floor_fit, integrate_imu, level_matrix,
                                    match, reference, rot, surfaces)
from bag_to_gazebo.reader import cloud_view, records


@pytest.mark.parametrize('endian,colour,datatype', [('<', 'rgb', 7), ('>', 'rgba', 6)])
def test_cloud_layout(endian, colour, datatype):
    fields = [SimpleNamespace(name=name, count=1, offset=i*4, datatype=kind)
              for i, (name, kind) in enumerate(zip(
                  ('x', 'y', 'z', 't', colour), (7, 7, 7, 6, datatype)))]
    step = 20 * 128 + 8
    data = bytearray(8 * step)
    struct.pack_into(endian+'fffII', data, 3 * step + 80, 1., -2., .5, 35000000, 0xFF0631AA)
    msg = SimpleNamespace(fields=fields, data=data, width=128, height=8, point_step=20,
                          row_step=step, is_bigendian=(endian == '>'))
    rows = records(cloud_view(msg), -1, .88, 25)
    assert len(rows) == 1 and rows[0]['rgb'] == 0xFF0631AA
    assert np.allclose(rows[0]['xyz'], [-1., 2., .5])
    assert rows[0]['dt'] == pytest.approx(.035)
    msg.fields.pop()
    with pytest.raises(ValueError, match='rgb/rgba'):
        cloud_view(msg)


def test_imu_integration_and_coverage():
    t = np.arange(41)*.05
    raw = np.column_stack((t, np.full_like(t, .2)))
    yaw, bias = integrate_imu(raw[::-1], np.array([.3, .9, 1.7]))
    assert bias == 0 and np.allclose(yaw, [.06, .18, .34])
    with pytest.raises(ValueError, match='overlap'):
        integrate_imu(raw, np.array([.5, 3.5]))
    with pytest.raises(ValueError, match='discontinuous'):
        integrate_imu(raw[[0, 2, 39, 40]], np.array([.03, 1.95]))


def test_floor_level():
    x, y = np.random.default_rng(9).uniform(-2, 2, size=(2, 4000))
    points = np.column_stack((x, y, .012*x-.015*y-.72))
    plane = floor_fit(points, .70)
    assert np.allclose(plane, [.012, -.015, .72])
    matrix, h = level_matrix(plane)
    assert np.max(np.abs(points @ matrix[2] + h)) < 1.e-7
    assert floor_fit(points, 1.9) is None


def test_point_to_line_registration():
    x = np.linspace(-2, 2, 250)
    world = np.vstack([np.column_stack((x, x*0-3)),
                       np.column_stack((x*0+2, x)),
                       np.column_stack((x, x*0+3)),
                       np.column_stack((x*0-2, x))])
    pose = np.array([.062, -.045, .018])
    local = (world-pose[:2]) @ rot(pose[2])
    result, count, error = match(local, np.zeros(3), reference([surfaces(world)]))
    assert count > 950 and error < .001
    assert np.allclose(result, pose, atol=.001)


def test_existing_scene_and_input_protected(tmp_path):
    bag = tmp_path/'sample bag'
    bag.mkdir()
    out = tmp_path/'scenes'
    args = options().parse_args([str(bag), '--output', str(out)])
    target = validate(args)
    assert target == out/'sample_bag'
    target.mkdir(parents=True)
    with pytest.raises(FileExistsError):
        validate(args)
    args.output = bag/'results'
    with pytest.raises(ValueError, match='outside'):
        validate(args)
    args.output, args.name = out, '../name'
    with pytest.raises(ValueError, match='scene name'):
        validate(args)
