"""Map handling shared by the standalone launch and demo entry point."""
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

MAPS = Path(get_package_prefix('ranger_gazebo')).parents[1] / 'maps'
def default_map(kind):
    name = {'fairy': 'fairy96', 'ouster': 'os128', 'ouster_rev8': 'os128r8', 'mid360': 'livox01'}[kind]
    return MAPS / f'{name}_2d' / f'{name}.yaml'



def require_sim():
    if os.getenv('ROS_DOMAIN_ID') != '100' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Set ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1 for simulation')


def checked_map(value):
    path = Path(value).expanduser().resolve(strict=True)
    data = yaml.safe_load(path.read_text())
    image = path.parent / data['image']
    if not image.is_file() or not image.stat().st_size:
        raise ValueError(f'Missing or empty map image: {image}')
    if not math.isfinite(data['resolution']) or data['resolution'] <= 0 or len(data['origin']) != 3:
        raise ValueError(f'Invalid map metadata: {path}')
    return path


def named_map(name, root=MAPS):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,80}', name):
        raise ValueError('Use letters, digits, hyphen or underscore for the map name')
    return root / f'{name}.pcd', root / f'{name}_2d' / f'{name}.yaml'


def os1_floor(pcd, nominal):
    """Robust plane for near-level simulations. Fall back for unfamiliar PCD formats."""
    import numpy as np
    fallback = (0., 0., nominal)
    header = {}
    with pcd.open('rb') as file:
        for _ in range(32):
            words = file.readline(1024).split()
            if words:
                header[words[0]] = words[1:]
            if words[:1] == [b'DATA']:
                break
        fields = header.get(b'FIELDS', [])
        if (header.get(b'DATA') != [b'binary'] or fields[:3] != [b'x',b'y',b'z']
                or header.get(b'SIZE') != [b'4']*len(fields)
                or header.get(b'TYPE') != [b'F']*len(fields)
                or header.get(b'COUNT') != [b'1']*len(fields)):
            return fallback
        raw = np.fromfile(file, dtype='<f4')
    if raw.size % len(fields):
        return fallback
    xyz = raw.reshape(-1, len(fields))[:, :3]
    pts = xyz[np.isfinite(xyz).all(axis=1) & (np.abs(xyz[:,2]-nominal) < .25)]
    if len(pts) < 500:
        return fallback
    pts = pts[::max(1, len(pts)//50000)].astype(float)
    mat = np.column_stack((pts[:,0],pts[:,1],np.ones(len(pts))))
    keep = np.ones(len(pts),dtype=bool)
    for threshold in (.09,.06,.04,.04):
        coeff, _, rank, _ = np.linalg.lstsq(mat[keep],pts[keep,2],rcond=None)
        keep = np.abs(mat @ coeff - pts[:,2]) < threshold
        if rank < 3 or keep.mean()<.45:
            return fallback
    a,b,c = coeff
    if np.hypot(a,b)>.025 or abs(c-nominal)>.15:
        return fallback
    return float(a), float(b), float(c)


def convert(pcd, output):
    require_sim()
    if output.parent.exists():
        raise FileExistsError(output.parent)
    with pcd.open('rb') as stream:
        if not re.search(rb'(?m)^POINTS +[1-9][0-9]*', stream.read(2048)):
            raise ValueError(f'No points in {pcd}')
    cfg = Path(get_package_share_directory('ranger_gazebo')) / 'config/sim_grid.yaml'
    sensor_file = pcd.with_suffix('.lidar')
    sensor = sensor_file.read_text().strip() if sensor_file.exists() else os.getenv('RANGER_LIDAR', 'ouster')
    print('Map source lidar:', sensor, flush=True)
    floor_z = {'mid360': -0.6595879, 'ouster': -0.664365, 'ouster_rev8': -0.6643529, 'fairy': -0.6616279}[sensor]
    # The shallow -7 degree lower beam leaves little floor support on a flat loop.
    # Project a wall-height band on the MID360 map, retaining the full live scan.
    projection = ['-p', 'h_min:=0.55', '-p', 'h_max:=1.20'] if sensor == 'mid360' else []
    if sensor in ('ouster', 'ouster_rev8', 'fairy'):
        floor_x, floor_y, floor_z = os1_floor(pcd, floor_z)
        print(sensor, 'floor z =', floor_x, '* x +', floor_y, '* y +', floor_z, flush=True)
        # Retain the less densely sampled inner wall of the loop. A coarse
        # voxel grid followed by aggressive SOR discarded long wall segments.
        projection = ['-p', f'floor_x:={floor_x}', '-p', f'floor_y:={floor_y}',
                      '-p', 'downsample_leaf_size:=0.05', '-p', 'stddev_mul:=3.0']
    with tempfile.TemporaryDirectory(dir=pcd.parent, prefix='.grid_') as tmp:
        subprocess.run(['ros2', 'run', 'pcd2pgm', 'pcd2pgm_node', '--ros-args',
                        '-r', '__node:=pcd2pgm_node', '--params-file', str(cfg), '-p', f'pcd_path:={pcd}',
                        '-p', f'floor_z:={floor_z}', *projection,
                        '-p', f'output_dir:={tmp}', '-p', f'save_map_name:={output.stem}'],
                       check=True)
        candidate = checked_map(Path(tmp) / output.name)
        meta = yaml.safe_load(candidate.read_text())
        meta['image'] = Path(meta['image']).name
        candidate.write_text(yaml.safe_dump(meta, sort_keys=False))
        checked_map(candidate)
        Path(tmp).rename(output.parent)
    return checked_map(output)


def fit_nav_view(template, metadata, destination):
    """Frame the actual grid, including older maps with reversed axes."""
    from PIL import Image
    meta = yaml.safe_load(metadata.read_text())
    with Image.open(metadata.parent / meta['image']) as image:
        width, height = [v * meta['resolution'] for v in image.size]
    x, y, yaw = meta['origin']
    c, s = math.cos(yaw), math.sin(yaw)
    width_px, height_px = 800, 540
    scale = min(width_px / (abs(c)*width + abs(s)*height),
                height_px / (abs(s)*width + abs(c)*height))
    config = yaml.safe_load(template.read_text())
    view = config['Visualization Manager']['Views']['Current']
    view.update(X=x + (c*width - s*height)/2,
                Y=y + (s*width + c*height)/2, Scale=scale)
    destination.write_text(yaml.safe_dump(config, sort_keys=False))
    return destination
