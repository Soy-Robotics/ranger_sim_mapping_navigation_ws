"""Isolated Gazebo demo. Convert a new PCD on first navigation by name."""
import argparse
import os
from .speed import PROFILES
from .maps import DEFAULT_MAP, checked_map, named_map, convert


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=['mapping', 'nav', 'convert'])
    p.add_argument('name', nargs='?', help='map name or existing YAML for nav')
    p.add_argument('--scene', choices=['loop_corridor', 'mapping_test', 'high_speed_corridor'],
                   default='loop_corridor')
    p.add_argument('--headless', action='store_true', help='hide Gazebo GUI')
    p.add_argument('--no-rviz', action='store_true')
    p.add_argument('--speed', choices=PROFILES, default='default',
                   help='simulation navigation speed cap in m/s')
    args = p.parse_args()
    if args.mode != 'nav' and args.speed != 'default':
        p.error('--speed is only available in nav mode')
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='100',
                      RANGER_SIM_ROS_DOMAIN_ID='100')
    cmd = ['ros2', 'launch', 'ranger_gazebo', 'demo.launch.py',
           'mode:=' + args.mode, 'speed:=' + args.speed, 'scene:=' + args.scene,
           'headless:=' + str(args.headless).lower(),
           'show_rviz:=' + str(not args.no_rviz).lower()]
    if args.mode == 'nav' and not args.name:
        if args.scene != 'loop_corridor':
            p.error('Specify a matching map for this scene')
        path = checked_map(DEFAULT_MAP)
    elif args.mode == 'nav' and args.name.endswith(('.yaml', '.yml')):
        path = checked_map(args.name)
    else:
        if not args.name:
            p.error('Provide a new map name, e.g. demo01')
        pcd, path = named_map(args.name)
        if args.mode == 'mapping':
            if pcd.exists() or path.parent.exists():
                p.error(f'Map already exists: {args.name}')
            print('PCD:', pcd, flush=True)
            cmd.append('pcd:=' + str(pcd))
        elif args.mode == 'convert' or not path.exists():
            print('Converting', pcd, flush=True)
            convert(pcd, path)
    if args.mode != 'mapping':
        print('Map:', checked_map(path), flush=True)
        if args.mode == 'convert':
            return
        cmd.append('map:=' + str(path))
    os.execvp(cmd[0], cmd)
