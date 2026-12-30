"""Flat-floor LiDAR/gyro SLAM for organized indoor Ouster data.

Estimate the floor at each scan, deskew around its midpoint, match planar
returns to local submaps, then add non-local constraints on revisits.
The map origin is the first LiDAR centre projected onto the ground.
"""
import json
import math

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import lsqr

from .reader import RAW


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def floor_fit(xyz, nominal):
    """Estimate z=ax+by-h. Reject far ranges, tall objects and steps."""
    p = xyz[::4]
    p = p[(abs(p[:, 2]+nominal) < .29) & (np.sum(p[:, :2]**2, axis=1) < 36)]
    if len(p) < 70:
        return None
    bins = np.histogram(p[:, 2], bins=50, range=(-nominal-.30, -nominal+.30))
    z = bins[1][np.argmax(bins[0])]+.006
    ids = abs(p[:, 2]-z) < .105
    h = np.column_stack((p[:, :2], -np.ones(len(p))))
    for threshold in (.052, .033, .025):
        if ids.sum() < 60:
            return None
        plane = np.linalg.lstsq(h[ids], p[ids, 2], rcond=None)[0]
        ids = abs(h @ plane-p[:, 2]) < threshold
    if np.linalg.norm(plane[:2]) < .098 and abs(plane[2]-nominal) < .28:
        return plane
    return None


def level_matrix(plane):
    a, b, height = plane
    # Rotate the measured upward normal (-a,-b,1) onto the vertical.
    angle = math.hypot(a, b)
    k = math.atan(angle)/max(1.e-12, angle)
    return Rotation.from_rotvec(np.array([-b*k, a*k, 0.])).as_matrix(), height/math.sqrt(1+angle**2)


def ring(rows, plane, hz, bins=1536):
    # Select near-horizontal returns in bearing order. Keep actual acquisition
    # times so that destaggering, missing beams and time wrap are harmless.
    p = rows['xyz']
    ix = np.flatnonzero(abs(p[:, 2]) < .13)
    xyz = p[ix]
    angle = np.arctan2(xyz[:, 1], xyz[:, 0])
    bucket = np.floor((angle+np.pi)*(bins/(2*np.pi))).astype(int) % bins
    # Argmin |z| per beam. Prefer returns on the scan plane over the floor.
    score = abs(xyz[:, 2])
    best = np.full(bins, np.inf, dtype='f4')
    np.minimum.at(best, bucket, score)
    ids = np.full(bins, -1, dtype=int)
    valid = score == best[bucket]
    ids[bucket[valid]] = ix[valid]
    pick = ids[ids >= 0]
    matrix, height = level_matrix(plane)
    return p[pick] @ matrix[:2].T, rows['dt'][pick]-.5/hz, height


def deskew(xy, dt, velocity, yaw_rate):
    c, s = np.cos(dt*yaw_rate), np.sin(dt*yaw_rate)
    return np.column_stack((c*xy[:, 0]-s*xy[:, 1], s*xy[:, 0]+c*xy[:, 1])) + dt[:, None]*velocity


def surfaces(x):
    # Normals only on locally smooth runs of returns.
    a, b = np.roll(x, 2, axis=0), np.roll(x, -2, axis=0)
    d = b-a
    span = np.linalg.norm(d, axis=1)
    n = d[:, ::-1]*np.array([-1, 1])/np.maximum(span[:, None], 1.e-8)
    error = np.abs(np.sum((x-a)*n, axis=1))
    ok = (span > .01) & (span < .60) & (error < .027)
    return x[ok], n[ok]


def reference(surfs):
    p, n = (np.vstack(a) for a in zip(*surfs))
    return cKDTree(p), n


def match(x, seed, ref, limits=(.19,.095,.055,.035,.032)):
    tree, normals = ref
    pose = seed.copy()
    count, med = 0, 1.
    for cap in limits:
        p = x @ rot(pose[2]).T
        world = p+pose[:2]
        dist, ids = tree.query(world, distance_upper_bound=cap*2+.07)
        ok = np.isfinite(dist)
        near = ids[ok]
        n = normals[near]
        diff = np.sum((world[ok]-tree.data[near])*n, axis=1)
        keep = abs(diff) < cap
        diff, n, q = diff[keep], n[keep], p[ok][keep]
        count = len(diff)
        if count < 45:
            return seed.copy(), count, 1.
        J = np.column_stack((n, q[:, 0]*n[:, 1]-q[:, 1]*n[:, 0]))
        JT = J.T/(1+(diff/(cap*.44))**2)
        # Retain the motion prior along directions unobservable in a corridor.
        damp = np.diag([2., 2., 50.])
        step = np.linalg.solve(JT@J+damp, -JT@diff+damp@(seed-pose))
        pose += step
        med = float(np.median(abs(diff)))
        if cap <= .05 and np.linalg.norm(step) < .00015:
            break
    return pose, count, med


def integrate_imu(imu, stamps):
    imu = imu[np.isfinite(imu).all(axis=1)]
    imu = imu[np.argsort(imu[:, 0])]
    if len(imu) < 4:
        raise ValueError('No usable angular velocity samples')
    t, rate = imu.T
    coverage = (min(t[-1], stamps[-1])-max(t[0], stamps[0]))/(stamps[-1]-stamps[0])
    if coverage < .9:
        raise ValueError('LiDAR and IMU timestamps do not overlap sufficiently')
    dt = np.diff(t)
    if (np.max(np.diff(t)) > 1. or np.ptp(stamps) <= 0):
        raise ValueError('IMU stream discontinuous or invalid scan stamps')
    # Fit a small zero-rate bias from the quietest angular samples only.
    quiet = rate[abs(rate) < .012]
    bias = float(np.median(quiet)) if len(quiet) > len(t)*.025 else 0.
    increments = (.5*(rate[1:]+rate[:-1])-bias)*dt
    yaw = np.r_[0., np.cumsum(increments)]
    return np.interp(stamps, t, yaw), bias


def add_revisits(traj, keys, parts):
    """Sparse linearized SE(2) graph. Revisit matches must agree in both directions."""
    kposes = traj[keys]
    n = len(keys)
    edges = []
    for i in range(n):
        if i < 18 or i % 2:
            continue
        d = np.linalg.norm(kposes[:i-15, :2]-kposes[i, :2], axis=1)
        j = int(np.argmin(d))
        if d[j] > 2.2:
            continue
        def align(a, b):
            ref = reference(parts[max(0,b-1):b+2])
            p = kposes[a]
            x = (parts[a][0]-p[:2]) @ rot(p[2])
            out, count, err = match(x, p, ref, (.55,.33,.20,.11,.07,.05,.045,.04))
            return out-p, count/max(1, len(x)), err
        corr, ratio, err = align(i,j)
        if (ratio < .47 or err > .024 or abs(corr[2]) > .045 or
                np.linalg.norm(corr[:2]) > .6):
            continue
        back, ratio, err = align(j,i)
        if (ratio >= .47 and err < .024 and np.linalg.norm((corr+back)*[1,1,6]) < .075):
            edges.append((j,i,.5*(corr-back)))
    if not edges:
        return traj.copy(), 0
    row, col, val, rhs = [], [], [], []
    def eq(terms, goal, w):
        for idx, v in terms:
            row.append(len(rhs))
            col.append(idx)
            val.append(w*v)
        rhs.append(w*goal)
    for k in range(3):
        eq([(k,1.)], 0., 100.)
    for j,i,delta in [(i-1,i,np.zeros(3)) for i in range(1,n)] + edges:
        dx,dy = kposes[i,:2]-kposes[j,:2]
        w = 1. if j == i-1 else .45
        eq([(3*i,1.), (3*j,-1.), (3*j+2,dy)], delta[0], w)
        eq([(3*i+1,1.), (3*j+1,-1.), (3*j+2,-dx)], delta[1], w)
        eq([(3*i+2,1.), (3*j+2,-1.)], delta[2], w*8.)
    A = coo_matrix((val,(row,col)), shape=(len(rhs),3*n)).tocsr()
    update = lsqr(A,rhs,atol=1e-8,btol=1e-8,iter_lim=10*n)[0].reshape(-1,3)
    update -= update[0]
    corr = np.column_stack([np.interp(np.arange(len(traj)),keys,q) for q in update.T])
    return traj+corr, len(edges)


def dominant_axis(points):
    """Sub-degree Manhattan orientation from XY projection concentration."""
    sample = points[::max(1,len(points)//60000)]
    def score(a):
        p = sample @ rot(a).T
        total = 0
        for z in p.T:
            density = np.bincount(((z-z.min())/.07).astype(int))
            total += int(density@density)
        return total
    angle = 0.
    for width, count in [(45,181),(.5,41),(.04,17)]:
        angle = max(np.linspace(angle-math.radians(width),angle+math.radians(width),count),key=score)
    return float(angle)


def estimate(work, **opt):
    scans = np.load(work/'scans.npy')
    points = np.memmap(work/'raw.bin', mode='r', dtype=RAW)
    hz = opt['hz']
    times = scans[:,1]+.5/hz
    yaw, bias = integrate_imu(np.load(work/'gyro.npy'), times)
    hz_rate = np.gradient(yaw, times)
    seed_plane = np.array([0.,0.,opt['height']])
    planes, poses, errors, keys, surfaces_map = [], [], [], [], []
    fallback, missing = [], 0
    velocity = np.zeros(2)
    for i,(scan,stamp,offset,length) in enumerate(scans):
        rows = points[int(offset):int(offset+length)]
        plane = floor_fit(rows['xyz'],opt['height'])
        if plane is None:
            missing += 1
            plane = seed_plane
        seed_plane = plane
        planes.append(plane)
        xy, dt, _ = ring(rows,plane,hz)
        if len(xy) < 100:
            raise ValueError(f'Scan {scan:g}: insufficient near-horizontal returns for indoor registration')
        if not i:
            pose = np.zeros(3)
            local = xy
        else:
            duration = times[i]-times[i-1]
            if duration > 1.:
                raise ValueError(f'Scan {scan:g}: gap exceeds 1 second, split the bag at missing data')
            seed = poses[-1]+np.r_[velocity*duration, yaw[i]-yaw[i-1]]
            local = deskew(xy,dt,velocity@rot(seed[2]),hz_rate[i])
            pose, count, err = match(local,seed,ref)
            if (count < max(70,.18*len(local)) or err > .034 or
                    np.linalg.norm(pose[:2]-seed[:2]) > .48 or abs(pose[2]-seed[2]) > .09):
                fallback.append(int(scan))
                pose = seed
                if len(fallback) >= 6 and scan-fallback[-6] <= 6:
                    raise ValueError(f'Lost scan matching at frame {scan:g}, check gyro frame and overlap')
            else:
                errors.append(err)
            current = (pose[:2]-poses[-1][:2])/duration
            velocity = .65*current+.35*velocity
        poses.append(pose)
        if not i or np.linalg.norm((pose-poses[keys[-1]])*[1,1,1.7]) > .85:
            keys.append(i)
            surface = surfaces(local@rot(pose[2]).T+pose[:2])
            if len(surface[0]) < 50:
                raise ValueError('Not enough static surfaces to build an indoor submap')
            surfaces_map.append(surface)
            ref = reference(surfaces_map[-5:])
        if i % 150 == 0:
            print('LIO',i,pose.round(3),'fallback',len(fallback),flush=True)
    if not errors:
        raise ValueError('No usable scan matches. Check indoor coverage.')
    if missing > len(poses)*.5:
        raise ValueError('Ground not observed reliably. Check --height and use a level indoor recording.')
    path = np.asarray(poses)
    refined, loops = add_revisits(path,keys,surfaces_map)
    axes = np.vstack([(p[0]-path[k,:2]) @ rot(path[k,2]-refined[k,2]) + refined[k,:2]
                      for k,p in zip(keys,surfaces_map)])
    angle = dominant_axis(axes)
    refined[:,:2] = refined[:,:2] @ rot(angle).T
    refined[:,2] += angle
    planes = np.asarray(planes)
    np.savez(work/'poses.npz',xyh=refined,planes=planes)
    info = dict(imu_bias_rad_s=bias, keyframes=len(keys), revisit_edges=loops,
                floor_fallback=missing, odometry_fallback_scans=fallback,
                median_scan_residual_m=float(np.median(errors)), axis_rotation_rad=angle,
                max_graph_adjustment_m=float(np.linalg.norm(path[:,:2]-refined[:,:2]@rot(angle),axis=1).max()))
    (work/'odometry.json').write_text(json.dumps(info,indent=2))
    print('Odometry:',info,flush=True)
    return info
