"""Surface projection checks on a small building translated away from the origin."""
import json
from pathlib import Path
import shutil
import subprocess

import cv2
import numpy as np
import pytest

from bag_to_gazebo import texture


LAYOUT = {
    'floor': [-110., 211., -106., 214.],
    'boxes': [
        ['desk', -109., 212., -108., 212.2, 0., 1.1, 'panel'],
        ['top', -110., 211., -106., 214., 3.2, 3.3, 'roof'],
    ],
    'columns': [['post', -107., 213., .27, 3.2]],
}


@pytest.fixture(scope='module')
def painter(tmp_path_factory):
    # Colcon test uses the installed helper; standalone pytest can build a
    # disposable helper without installing ROS on a development machine.
    try:
        installed = texture._painter()
        if installed.exists():
            return installed
    except (ImportError, LookupError):
        pass
    if not shutil.which('g++'):
        pytest.skip('Run colcon build first, or install a C++17 compiler')
    out = tmp_path_factory.mktemp('paint') / 'paint'
    source = Path(__file__).resolve().parents[1] / 'src' / 'paint.cpp'
    subprocess.run(['g++', '-std=c++17', str(source), '-o', str(out)], check=True)
    return out if out.exists() else out.with_suffix('.exe')


def test_projection_and_mesh(painter, monkeypatch, tmp_path):
    monkeypatch.setattr(texture, '_painter', lambda: painter)
    dest = tmp_path / 'textured scene'
    dest.mkdir()
    xyz = [(-109.6, 212.1, .01), (-108.5, 211.99, .73),
           (-106.73, 213., 2.), (-109.6, 212.1, 3.21),
           (-108.5, 212.1, 1.1), (-109.6, 212.1, 1.5), (0., 0., 1.)]
    data = np.zeros(len(xyz), dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 4)])
    data['xyz'] = xyz
    data['rgb'][:, :3] = [225, 10, 40]
    data['rgb'][5:, :3] = [2, 230, 23]
    samples = tmp_path / 'raw samples.bin'
    data.tofile(samples)
    stats = texture.bake(LAYOUT, samples, dest, 512)
    json.dumps(stats, allow_nan=False)
    assert stats['projected_samples'] == stats['measured_texels'] == 5
    image = cv2.imread(str(dest / 'texture.png'))[:, :, ::-1]
    assert image.shape == (512, 512, 3)
    assert np.any(np.all(image == [225, 10, 40], axis=-1))
    assert not np.any(np.all(image == [2, 230, 23], axis=-1))
    assert 'map_Kd texture.png' in (dest / 'scene.mtl').read_text()
    obj = (dest / 'scene.obj').read_text().splitlines()
    assert obj[0] == 'mtllib scene.mtl'
    assert sum(s.startswith('f ') for s in obj) == stats['triangles']
    uv = np.asarray([s.split()[1:] for s in obj if s.startswith('vt ')], float)
    assert np.all((uv > 0) & (uv < 1))
    vertices = np.asarray([s.split()[1:] for s in obj if s.startswith('v ')], float)
    normals = np.asarray([s.split()[1:] for s in obj if s.startswith('vn ')], float)
    assert len(vertices) == len(uv) == len(normals)
    assert np.any(normals[:, 2] < -.99)
    for s in obj:
        if s.startswith('f '):
            ids = [int(q.split('/')[0]) - 1 for q in s.split()[1:]]
            a, b, c = vertices[ids]
            assert np.cross(b-a, c-a) @ normals[ids[0]] > 0


def test_invalid_stream_and_geometry(tmp_path):
    samples = tmp_path / 'truncated'
    samples.write_bytes(b'abc')
    with pytest.raises(ValueError, match='truncated'):
        texture.bake(LAYOUT, samples, tmp_path)
    with pytest.raises(ValueError, match='Atlas size'):
        texture.bake(LAYOUT, samples, tmp_path, 50000)
    samples.write_bytes(bytes(16))
    with pytest.raises(ValueError, match='nonpositive'):
        texture.bake(dict(LAYOUT, floor=[1, 2, 1, 3]), samples, tmp_path)


def test_too_many_surfaces():
    faces = list(texture._surfaces(LAYOUT))
    with pytest.raises(ValueError, match='Too many'):
        texture._pack(faces * 100, 256, 4)
