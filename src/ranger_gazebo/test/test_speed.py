"""Speed profiles must not leak into the vehicle config or the mapping stack."""
from pathlib import Path
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from ranger_gazebo.speed import configure


def vehicle_yaml():
    return (Path(get_package_share_directory('ranger_ros2')) / 'config/nav2_real.yaml').read_text()


def test_unchanged_by_default():
    raw = vehicle_yaml()
    assert configure(raw, 'default') == raw
    for invalid in ('0', 'nan', '2.0', '-1.5'):
        with pytest.raises(ValueError):
            configure(raw, invalid)


@pytest.mark.parametrize('mode', ['1.0', '1.5'])
def test_limits_and_local_range(mode):
    raw = vehicle_yaml()
    settings = yaml.safe_load(configure(raw, mode))
    original = yaml.safe_load(raw)
    planner = settings['controller_server']['ros__parameters']
    path = planner['FollowPath']
    smoother = settings['velocity_smoother']['ros__parameters']
    local = settings['local_costmap']['local_costmap']['ros__parameters']
    v = float(mode)
    assert path['max_speed_xy'] == v
    assert .998*v <= path['max_vel_x'] <= v
    if mode == '1.5':
        assert path['max_vel_x']**2 + (4/60)**2 <= v**2
    assert path['RangerMotion.cruise'] == smoother['max_velocity'][0] == v
    assert path['max_vel_x'] / (path['vx_samples'] - 1) <= .03
    assert min(local['width'], local['height']) / 2 >= v*path['sim_time'] + local['robot_radius']
    assert local['voxel_layer']['scan']['obstacle_max_range'] >= v*path['sim_time']
    before = original['controller_server']['ros__parameters']
    assert planner['general_goal_checker'] == before['general_goal_checker']
    for key in ('max_vel_y','max_vel_theta','acc_lim_x','decel_lim_x','critics'):
        assert path[key] == before['FollowPath'][key]
    assert original['bt_navigator'] == settings['bt_navigator']
    assert vehicle_yaml() == raw
