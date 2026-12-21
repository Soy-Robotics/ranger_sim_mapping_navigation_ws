"""Switch only the Gazebo GUI camera. Never move the simulated vehicle."""
import argparse
import math
import os
import subprocess
from ranger_gazebo.maps import require_sim


def request(service, msg, body):
    env = dict(os.environ, IGN_PARTITION='ranger_mapping_scene')
    command = ['ign', 'service', '-s', '/gui/'+service,
               '--reqtype', 'ignition.msgs.'+msg, '--reptype', 'ignition.msgs.Boolean',
               '--timeout', '2500', '--req', body]
    result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=8)
    if result.returncode or 'data: true' not in result.stdout:
        raise SystemExit('No Gazebo GUI response to '+service+'. Start demo without --headless. '
                         +result.stderr.strip())


def main():
    require_sim()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('shot', choices=['follow','wide'])
    shot = parser.parse_args().shot
    if shot == 'follow':
        request('follow','StringMsg','data: "ranger_mini_v3_upper"')
        request('follow/offset','Vector3d','x: -2.7, y: -1.65, z: 2.0')
    else:
        request('follow','StringMsg','data: ""')
        s = math.sin(.55) / math.sqrt(2)
        c = math.cos(.55) / math.sqrt(2)
        request('move_to/pose','GUICamera',
                'pose: {position: {x: 0, y: -18, z: 33}, '
                f'orientation: {{x: {-s}, y: {s}, z: {c}, w: {c}}}}}')
    print('Gazebo camera:',shot)


if __name__ == '__main__':
    main()
