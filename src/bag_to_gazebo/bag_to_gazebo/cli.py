"""Command line entry points. No ROS publishers, live playback or hardware drivers."""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import time
import xml.etree.ElementTree as ET


def options():
    p = argparse.ArgumentParser(description='Convert an indoor ROS 2 RGB Ouster bag to a Gazebo Fortress scene.')
    p.add_argument('bag', type=Path, help='rosbag2 directory, metadata.yaml, .db3 or .mcap')
    p.add_argument('--output', type=Path, default=Path('scenes'), help='parent directory (default: scenes)')
    p.add_argument('--name', help='new scene directory and SDF name (default: derived from bag)')
    p.add_argument('--points', default='/ouster/points')
    p.add_argument('--imu', default='/ouster/imu')
    p.add_argument('--frame', choices=['os_lidar','forward'], default='os_lidar',
                   help='os_lidar: rotate XY by pi. forward: X already points forward.')
    p.add_argument('--hz',type=float,default=10.,help='LiDAR revolutions per second')
    p.add_argument('--height',type=float,default=.70,help='approximate LiDAR height above ground (m)')
    p.add_argument('--near',type=float,default=.88,help='exclude self returns closer than this range (m)')
    p.add_argument('--far',type=float,default=25.,help='maximum retained range (m)')
    p.add_argument('--stride',type=int,default=3,help='interlaced sample stride, 1 for full density')
    p.add_argument('--voxel',type=float,default=.04,help='repeated-observation geometry grid (m)')
    p.add_argument('--radius',type=float,default=.48,help='robot footprint radius for path review (m)')
    p.add_argument('--atlas-size',type=int,default=4096,choices=(512,1024,2048,4096,8192))
    p.add_argument('--keep-work',action='store_true',help='preserve raw, pose and point intermediates')
    p.add_argument('--preview',action='store_true',help='open the resulting static world after export')
    return p


def validate(args):
    if args.bag.name == 'metadata.yaml':
        args.bag = args.bag.parent
    args.bag = args.bag.expanduser().resolve(strict=True)
    args.output = args.output.expanduser().resolve()
    if args.name is None:
        args.name = re.sub('[^A-Za-z0-9_-]+','_',args.bag.stem).strip('_-') or 'indoor'
    if not re.fullmatch('[A-Za-z0-9_][A-Za-z0-9_-]{0,95}',args.name):
        raise ValueError('Use a short scene name with ASCII letters, digits, _ or -')
    if args.output == args.bag or args.bag in args.output.parents:
        raise ValueError('Choose an output directory outside the input bag')
    target = args.output/args.name
    if target.exists() or target.is_symlink():
        raise FileExistsError(f'{target} already exists. Select another --name.')
    if not (1 <= args.hz <= 50 and .25 < args.height < 4 and .01 <= args.voxel <= .1
            and .1 <= args.near < args.far <= 100 and 1 <= args.stride <= 8 and 0 < args.radius < 5):
        raise ValueError('Check scan rate, height, voxel size, ranges, stride and radius')
    return target


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf8')


def environment(scene):
    env = os.environ.copy()
    env['IGN_PARTITION'] = f'bag_to_gazebo_{os.getuid()}_{os.getpid()}'
    for var, entry in [('IGN_GAZEBO_RESOURCE_PATH',scene.parent),
                       ('GZ_SIM_RESOURCE_PATH',scene.parent)]:
        env[var] = str(entry) + (os.pathsep+env[var] if env.get(var) else '')
    # Fortress on Ubuntu (including Jetson) can install OGRE outside its search path.
    arch = sysconfig.get_config_var('MULTIARCH')
    if arch:
        directory = Path('/usr/lib')/arch/'ign-rendering-6'/'engine-plugins'
        if directory.is_dir():
            key = 'IGN_RENDERING_PLUGIN_PATH'
            env[key] = os.pathsep.join(filter(None, [env.get(key), str(directory)]))
    return env


def check_assets(scene):
    name = scene.name
    path = scene/(name+'.sdf')
    world = ET.parse(path).find('world')
    if (world is None or world.get('name') != name or
            world.findtext('.//mesh/uri') != f'model://{name}/scene.obj' or
            len(world.findall('.//collision')) < 2):
        raise ValueError('Invalid world, missing mesh, or insufficient geometry')
    for item in ('scene.obj','scene.mtl','texture.png',name+'_gui.config'):
        if not (scene/item).stat().st_size:
            raise ValueError(f'Empty asset: {item}')
    return path


def preview(scene, check=False):
    scene = Path(scene).expanduser().resolve(strict=True)
    path = check_assets(scene)
    env = environment(scene)
    if check:
        subprocess.run(['ign','sdf','-k',str(path)],check=True,env=env)
    else:
        subprocess.run(['ign','gazebo','-v','3','--render-engine','ogre','--gui-config',
                        str(scene/(scene.name+'_gui.config')),str(path)],check=True,env=env)


def convert(args):
    target = validate(args)
    import cv2
    from .reader import import_bag
    from .odometry import estimate
    from .fusion import fuse
    cv2.setNumThreads(2)
    cfg = {k:v for k,v in vars(args).items() if k not in ('bag','output','keep_work','preview')}
    report = {'bag':args.bag.name,'options':cfg,'timing_s':{}}
    def stage(key, fn, *a, **kw):
        print(f'[{key}]', flush=True)
        started = time.monotonic()
        value = fn(*a,**kw)
        report['timing_s'][key] = round(time.monotonic()-started,3)
        return value
    args.output.mkdir(parents=True, exist_ok=True)
    # Publish an entire directory after success, never a mixed previous/new scene.
    with tempfile.TemporaryDirectory(prefix='.b2g_',dir=args.output) as temp:
        dest = Path(temp)/args.name
        dest.mkdir()
        if args.keep_work:
            work = Path(tempfile.mkdtemp(prefix='.work_',dir=args.output))
            print('Intermediates:',work, flush=True)
        else:
            work = Path(temp)/'.work'
            work.mkdir()
        report['input'] = stage('decode',import_bag,args.bag,work,**cfg)
        report['motion'] = stage('estimate',estimate,work,**cfg)
        track,xyz,rgb,report['fusion'] = stage('fuse',fuse,work,dest,args.hz,args.voxel)
        from . import geometry, world, texture
        layout = stage('geometry',geometry.extract,xyz,track,args.radius)
        if not layout['columns'] and not any(b[-1]!='roof' for b in layout['boxes']):
            raise ValueError('No structural geometry extracted. Check indoor coverage and scale.')
        dump(dest/'layout.json',layout)
        del xyz
        report['texture'] = stage('texture',texture.bake,layout,rgb,dest,args.atlas_size)
        report['world'] = stage('export',world.export,layout,track,dest,args.name,args.radius)
        check_assets(dest)
        report['sdf_checked'] = bool(shutil.which('ign'))
        if report['sdf_checked']:
            preview(dest,check=True)
        for warning in report['world']['warnings']:
            print('WARNING:',warning,file=sys.stderr)
        dump(dest/'report.json',report)
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        dest.rename(target)
    print('Scene:',target/(args.name+'.sdf'),flush=True)
    print(json.dumps(report['world'],indent=2),flush=True)
    if args.preview:
        preview(target)
    return target


def main():
    args = options().parse_args()
    try:
        convert(args)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError,ValueError,RuntimeError,subprocess.CalledProcessError,ImportError) as exc:
        print('bag_to_gazebo:',exc,file=sys.stderr)
        return 1


def preview_main():
    p = argparse.ArgumentParser(description='View or validate an exported scene directory')
    p.add_argument('scene',type=Path)
    p.add_argument('--check',action='store_true',help='check assets and SDF without a GUI')
    args=p.parse_args()
    try:
        preview(args.scene,args.check)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError,ValueError,ET.ParseError,subprocess.CalledProcessError) as exc:
        print('Preview failed:',exc,file=sys.stderr)
        return 1
