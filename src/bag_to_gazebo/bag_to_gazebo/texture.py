"""Bake surveyed XYZRGB returns into a portable Gazebo OBJ, MTL and PNG."""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np


@dataclass
class _Surface:
    kind: str
    role: str
    geometry: tuple
    span: tuple
    density: float
    tolerance: float
    down: bool = False
    uv: tuple = ()


def _surfaces(layout):
    """XY tiles, directed wall segments with outward normals, and cylindrical strips."""
    def plane(x, y, r, t, z, role, down=False):
        if r <= x or t <= y:
            raise ValueError('Plane with nonpositive area')
        density, tolerance = {
            'roof': (.42, .16), 'floor': (.68, .085), 'cap': (.48, .06)
        }[role]
        yield _Surface('H', role, (x, y, r, t, z, z), (r-x, t-y), density, tolerance, down)

    yield from plane(*layout['floor'], 0., 'floor')
    for name, x, y, r, t, bottom, top, style in layout['boxes']:
        if top <= bottom or r <= x or t <= y:
            raise ValueError(f'Degenerate box {name}')
        if style == 'roof':
            yield from plane(x, y, r, t, bottom, 'roof', True)
            continue
        corners = [(x, y), (r, y), (r, t), (x, t)]
        for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1]):
            span = math.hypot(x1-x0, y1-y0), top-bottom
            # Allocate more pixels at eye level than on thin returns or tall walls.
            density = .55 if span[0] < .32 else min(1., math.sqrt(4. / span[1]))
            yield _Surface('W', 'wall', (x0, y0, x1, y1, bottom, top), span, density, .21)
        yield from plane(x, y, r, t, top, 'cap')
        if bottom > 0:
            yield from plane(x, y, r, t, bottom, 'cap', True)

    for name, x, y, radius, height, *_ in layout['columns']:
        if radius <= 0 or height <= 0:
            raise ValueError(f'Degenerate cylinder {name}')
        yield _Surface('C', 'column', (x, y, radius, 0., 0., height),
                       (math.tau*radius, height), .8, .14)


def _tiles(surfaces, size):
    """Bound the memory of individual image pyramids, even for an 8K atlas."""
    area = sum(f.density**2 * math.prod(f.span) for f in surfaces)
    if not math.isfinite(area) or area <= 0:
        raise ValueError('Invalid scene dimensions')
    scale = min(size / math.sqrt(area), 100.)
    target = min(1400., size * .48)
    for f in surfaces:
        if not all(map(math.isfinite, f.geometry)):
            raise ValueError('Nonfinite surface coordinate')
        if f.kind != 'H':
            yield f
            continue
        x, y, r, t, z, _ = f.geometry
        nx, ny = [max(1, math.ceil(d * f.density * scale / target)) for d in f.span]
        for i in range(nx):
            for j in range(ny):
                l, b = x+(r-x)*i/nx, y+(t-y)*j/ny
                u, v = x+(r-x)*(i+1)/nx, y+(t-y)*(j+1)/ny
                yield _Surface('H', f.role, (l, b, u, v, z, z), (u-l, v-b),
                               f.density, f.tolerance, f.down)


def _pack(surfaces, size, pad):
    """Shelf-pack the UV islands at the largest feasible texel density."""
    ordered = sorted(surfaces, key=lambda f: -f.density*f.span[1])

    def fits(scale):
        shelves = []
        used = 0
        for f in ordered:
            w, h = [max(3, math.ceil(d * f.density * scale)) for d in f.span]
            if w + 2*pad > size:
                return False
            for shelf in shelves:
                if shelf[0] + w + 2*pad <= size and h + 2*pad <= shelf[2]:
                    break
            else:
                shelf = [0, used, h + 2*pad]
                used += shelf[2]
                if used > size:
                    return False
                shelves.append(shelf)
            f.uv = (shelf[0] + pad, shelf[1] + pad, w, h)
            shelf[0] += w + 2*pad
        return True

    if not fits(0.):
        raise ValueError('Too many UV islands for texture. Increase atlas size.')
    lo, hi = 0., 100.
    for _ in range(16):
        mid = (lo+hi) / 2
        if fits(mid):
            lo = mid
        else:
            hi = mid
    fits(lo)
    return lo


def _mesh(surfaces, size, dest):
    """All OBJ indices are one-based, with V measured from the image bottom."""
    n = 0
    with (dest / 'scene.obj').open('w', encoding='ascii') as out:
        out.write('mtllib scene.mtl\no scene\nusemtl measured\n')

        def quad(vertices, normal, a=0., b=1.):
            nonlocal n
            for (x, y, z), (s, t) in zip(vertices, [(a, 1), (b, 1), (b, 0), (a, 0)]):
                u = (left + .5 + (width - 1)*s) / size
                v = 1. - (top + .5 + (height - 1)*t) / size
                out.write(f'v {x:.6f} {y:.6f} {z:.6f}\nvt {u:.9f} {v:.9f}\n')
                out.write('vn %.7f %.7f %.7f\n' % normal)
            for triangle in ((1, 2, 3), (1, 3, 4)):
                out.write('f ' + ' '.join(f'{n+k}/{n+k}/{n+k}' for k in triangle) + '\n')
            n += 4

        for f in surfaces:
            left, top, width, height = f.uv
            x, y, r, t, z, h = f.geometry
            if f.kind == 'H':
                points = [(x, y, z), (r, y, z), (r, t, z), (x, t, z)]
                if f.down:
                    quad([points[i] for i in (1, 0, 3, 2)], (0, 0, -1), 1., 0.)
                else:
                    quad(points, (0, 0, 1))
            elif f.kind == 'W':
                normal = ((t-y)/f.span[0], (x-r)/f.span[0], 0.)
                quad([(x, y, z), (r, t, z), (r, t, h), (x, y, h)], normal)
            else:
                steps = min(96, max(24, math.ceil(f.span[0]/.08)))
                for i in range(steps):
                    a, b = i / steps, (i+1) / steps
                    q = math.pi*(a+b)
                    p0 = (x+r*math.cos(math.tau*a), y+r*math.sin(math.tau*a))
                    p1 = (x+r*math.cos(math.tau*b), y+r*math.sin(math.tau*b))
                    quad([(*p0, z), (*p1, z), (*p1, h), (*p0, h)],
                         (math.cos(q), math.sin(q), 0.), a, b)
    (dest / 'scene.mtl').write_text(
        'newmtl measured\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1.0\nillum 1\nmap_Kd texture.png\n',
        encoding='ascii')
    return n // 2


def _fill(rgb, confidence, fallback):
    """Pull reliable samples into holes, retaining observed high-frequency detail."""
    h, w = confidence.shape
    if max(h, w) < 4:
        base = np.empty_like(rgb)
        base[:] = fallback
    else:
        mass = cv2.pyrDown(confidence)
        coarse = cv2.pyrDown(rgb * confidence[:, :, None])
        coarse /= np.maximum(.0001, mass[:, :, None])
        base = cv2.resize(_fill(coarse, mass, fallback), (w, h))
    alpha = np.minimum(1., confidence[:, :, None])
    base *= 1. - alpha
    base += rgb * alpha
    return base


def _priors(pixels, surfaces):
    """Conservative fill colours from observations on similar surfaces."""
    neutral = {'floor': 141, 'wall': 164, 'column': 159, 'roof': 189, 'cap': 154}
    samples = {role: [] for role in neutral}
    for f in surfaces:
        u, v, w, h = f.uv
        tile = pixels[v:v+h:6, u:u+w:6]
        good = tile[:, :, 3] >= .5
        if np.any(good):
            samples[f.role].append(tile[good, :3])
    result = {}
    for role, chunks in samples.items():
        colour = neutral[role]
        if sum(map(len, chunks)) >= 64:
            colour = .5 * colour + .5 * np.median(np.concatenate(chunks), axis=0)
        result[role] = colour
    return result


def _texture(pixels, surfaces, size, pad, dest):
    atlas = np.zeros((size, size, 3), np.uint8)
    fallback = _priors(pixels, surfaces)
    observed = area = 0
    for f in surfaces:
        u, v, w, h = f.uv
        tile = pixels[v:v+h, u:u+w]
        weights = np.minimum(tile[:, :, 3], 4.)
        valid = int(np.count_nonzero(weights > .05))
        observed += valid
        area += w*h
        if valid:
            colour = _fill(tile[:, :, :3], weights, fallback[f.role])
            image = np.clip(colour + .5, 0, 255).astype(np.uint8)
            if f.kind == 'C':
                # Keep motion around the cylinder's angular seam continuous.
                edge = cv2.addWeighted(image[:, 0], .5, image[:, -1], .5, 0)
                image[:, 0] = image[:, -1] = edge
        else:
            image = np.full((h, w, 3), fallback[f.role], np.uint8)
        atlas[v-pad:v+h+pad, u-pad:u+w+pad] = cv2.copyMakeBorder(
            image, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    ok, png = cv2.imencode('.png', atlas[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not ok:
        raise OSError('Cannot write texture.png')
    (dest / 'texture.png').write_bytes(png.tobytes())
    return observed, area


def _painter():
    from ament_index_python.packages import get_package_prefix
    return Path(get_package_prefix('bag_to_gazebo')) / 'lib' / 'bag_to_gazebo' / 'internal' / 'paint'


def bake(layout, samples, dest, atlas_size=4096):
    """Create a measured mesh using a little-endian XYZ float32 + RGBx uint8 stream."""
    if not isinstance(atlas_size, int) or not 256 <= atlas_size <= 8192:
        raise ValueError('Atlas size must be an integer between 256 and 8192')
    dest, samples = Path(dest), Path(samples)
    length = samples.stat().st_size
    if length == 0 or length % 16:
        raise ValueError('Empty or truncated XYZRGBx sample file')
    pad = max(1, min(4, atlas_size // 512))
    faces = list(_tiles(list(_surfaces(layout)), atlas_size))
    scale = _pack(faces, atlas_size, pad)
    with tempfile.TemporaryDirectory(dir=dest) as work:
        tmp = Path(work)
        with (tmp / 'surfaces.txt').open('w', encoding='ascii') as spec:
            print(atlas_size, len(faces), *layout['floor'], file=spec)
            for f in faces:
                print(f.kind, *f.uv, *f.geometry, f.tolerance, file=spec)
        with samples.open('rb') as raw:
            proc = subprocess.run([os.fspath(_painter())], stdin=raw, cwd=tmp,
                                  capture_output=True, text=True)
        if proc.returncode:
            raise RuntimeError(proc.stderr.strip() or f'paint exited with {proc.returncode}')
        count, projected = map(int, proc.stdout.split())
        if count * 16 != length:
            raise OSError('Sample count changed during texture projection')
        pixels = np.memmap(tmp / 'texels.bin', mode='r', dtype='<f4',
                           shape=(atlas_size, atlas_size, 4))
        try:
            measured, total = _texture(pixels, faces, atlas_size, pad, dest)
        finally:
            del pixels
    triangles = _mesh(faces, atlas_size, dest)
    return dict(atlas_size=atlas_size, surfaces=len(faces), triangles=triangles,
                wall_pixels_per_m=round(scale, 2), input_samples=count,
                projected_samples=projected, measured_texels=measured,
                surface_texels=total, direct_coverage=round(measured/total, 5))
