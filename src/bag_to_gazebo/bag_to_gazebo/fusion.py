"""Transform individual LiDAR points into the levelled scene frame."""
import subprocess
from pathlib import Path
import numpy as np

from .odometry import level_matrix, rot
from .reader import SAMPLE


def matrices(work, out, hz):
    scans = np.load(work/'scans.npy')
    with np.load(work/'poses.npz') as f:
        xyh, planes = f['xyh'], f['planes']
    stamp = scans[:, 1]+.5/hz
    offsets = np.linspace(-.5/hz,.5/hz,3)
    times = stamp[:,None]+offsets
    def interp(x):
        return np.column_stack([np.interp(times.ravel(),stamp,c) for c in x.T])
    records = []
    for (x,y,yaw),slope in zip(interp(xyh),interp(planes)):
        R, h = level_matrix(slope)
        R[:2,:] = rot(yaw) @ R[:2,:]
        records.append(np.column_stack((R,[x,y,h])).ravel())
    poses = np.asarray(records).reshape(len(scans),3,12)
    track = poses[:,1,[3,7,11]]
    np.savetxt(work/'matrices.txt', np.column_stack((scans[:,3],poses.reshape(len(scans),36))),
               fmt=['%d']+['%.12g']*36)
    np.savetxt(out/'trajectory.csv',np.column_stack((scans[:,0],stamp,track,xyh[:,2])),
               delimiter=',',fmt=['%d','%.9f','%.6f','%.6f','%.6f','%.9f'],
               header='scan,stamp_mid_s,x_m,y_m,z_m,yaw_rad',comments='')
    return track


def fuse(work, out, hz, voxel):
    from ament_index_python.packages import get_package_prefix
    exe = Path(get_package_prefix('bag_to_gazebo'))/'lib'/'bag_to_gazebo'/'internal'/'accumulate'
    track = matrices(work,out,hz)
    xyzfile, colors = work/'xyz.bin', work/'samples.bin'
    subprocess.run([str(exe), str(work/'raw.bin'), str(work/'matrices.txt'), str(xyzfile),
                    str(colors),str(voxel),str(hz)],check=True)
    xyz = np.memmap(xyzfile,mode='r',dtype='<f4').reshape(-1,3)
    info = dict(voxel_m=voxel,repeated_voxels=len(xyz),rgb_samples=colors.stat().st_size//SAMPLE.itemsize)
    return track, xyz, colors, info
