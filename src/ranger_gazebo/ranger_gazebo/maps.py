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
DEFAULT_MAP = MAPS / 'ring_demo_1346_2d/ring_demo_1346.yaml'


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


def convert(pcd, output):
    require_sim()
    if output.parent.exists():
        raise FileExistsError(output.parent)
    with pcd.open('rb') as stream:
        if not re.search(rb'(?m)^POINTS +[1-9][0-9]*', stream.read(2048)):
            raise ValueError(f'No points in {pcd}')
    cfg = Path(get_package_share_directory('ranger_gazebo')) / 'config/sim_grid.yaml'
    with tempfile.TemporaryDirectory(dir=pcd.parent, prefix='.grid_') as tmp:
        subprocess.run(['ros2', 'run', 'pcd2pgm', 'pcd2pgm_node', '--ros-args',
                        '-r', '__node:=pcd2pgm_node', '--params-file', str(cfg), '-p', f'pcd_path:={pcd}',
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
