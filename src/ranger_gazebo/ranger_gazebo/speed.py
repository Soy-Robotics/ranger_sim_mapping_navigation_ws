"""Opt-in profiles for the temporary Gazebo Nav2 parameter file only."""
import math
import yaml

PROFILES = ('default', '1.0', '1.5')


def configure(text, profile):
    if profile not in PROFILES:
        raise ValueError('Unsupported Gazebo speed profile')
    if profile == 'default':
        return text
    speed = float(profile)
    cfg = yaml.safe_load(text)
    dwb = cfg['controller_server']['ros__parameters']['FollowPath']
    smooth = cfg['velocity_smoother']['ros__parameters']
    local = cfg['local_costmap']['local_costmap']['ros__parameters']
    if dwb['RangerMotion.class'] != 'ranger_dwb_plugins::RangerMotionCritic':
        raise ValueError('Expected Ranger motion critic')
    # At high speed a small lateral correction would discard the entire
    # top x bin at the combined XY cap. Reserve the component needed for
    # a two-degree correction plus one lateral grid step for tracking.
    high = speed == 1.5
    lateral_step = (dwb['max_vel_y'] - dwb['min_vel_y']) / (dwb['vy_samples'] - 1)
    reserve = speed * math.sin(math.radians(2)) + lateral_step
    forward = math.sqrt(speed**2 - reserve**2) if high else speed
    # Bound DWB rollout cost at 20 Hz, while retaining low-speed samples.
    dwb.update(max_vel_x=forward, max_speed_xy=speed, vx_samples=51 if high else 61,
               forward_prune_distance=3.1)
    dwb['RangerMotion.cruise'] = speed
    smooth['max_velocity'][0] = speed
    # 1.7 s prediction at 1.5 m/s plus the robot radius fits in 3.5 m.
    local.update(width=7, height=7)
    local['voxel_layer']['scan'].update(obstacle_max_range=3.5, raytrace_max_range=4.0)
    return yaml.safe_dump(cfg, sort_keys=False)
