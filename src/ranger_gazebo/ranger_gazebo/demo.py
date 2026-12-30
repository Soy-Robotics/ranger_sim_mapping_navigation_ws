"""Isolated Gazebo demo. Convert a new PCD on first navigation by name."""
import argparse
import os
from .maps import default_map, checked_map, named_map, convert


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=['mapping', 'nav', 'convert'])
    p.add_argument('name', nargs='?', help='map name or existing YAML for nav')
    p.add_argument('--scene', choices=['loop_corridor', 'mapping_test', 'high_speed_corridor', 'floor16'],
                   default='loop_corridor')
    p.add_argument('--lidar', choices=['ouster', 'ouster_rev8', 'mid360', 'fairy'], default='ouster',
                   help='Select the physical sensor and its simulated data pipeline')
    p.add_argument('--headless', action='store_true', help='hide Gazebo GUI')
    p.add_argument('--no-rviz', action='store_true')
    args = p.parse_args()
    os.environ.update(RANGER_LIDAR=args.lidar, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='100',
                      RANGER_SIM_ROS_DOMAIN_ID='100')
    if args.mode != 'convert':
        print('Simulated lidar:', args.lidar, flush=True)
    cmd = ['ros2', 'launch', 'ranger_gazebo', 'demo.launch.py',
           'mode:=' + args.mode, 'scene:=' + args.scene,
           'headless:=' + str(args.headless).lower(),
           'show_rviz:=' + str(not args.no_rviz).lower()]
    if args.mode == 'nav' and not args.name:
        if args.scene != 'loop_corridor':
            p.error('Specify a matching map for this scene')
        path = checked_map(default_map(args.lidar))
    elif args.mode == 'nav' and args.name.endswith(('.yaml', '.yml')):
        path = checked_map(args.name)
    else:
        if not args.name:
            p.error('Provide a new map name, e.g. demo01')
        pcd, path = named_map(args.name)
        if args.mode == 'mapping':
            if pcd.exists() or path.parent.exists():
                p.error(f'Map already exists: {args.name}')
            pcd.with_suffix('.lidar').write_text(args.lidar + '\n')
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
