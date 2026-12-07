import base64
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pc_html import (colors, floor_z, path_length, read_pcd, read_tum, save_html,  # noqa: E402
                     voxel_downsample)


def _write_pcd(path, pts):
    """Point-LIO map.pcd와 같은 8필드 binary PCD."""
    hdr = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
           "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
           f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(hdr.encode() + np.asarray(pts, np.float32).tobytes())


def test_read_pcd_xyz_intensity_and_drops_nan(tmp_path):
    pts = [[1, 2, 3, 7, 0, 0, 0, 0], [np.nan, 0, 0, 1, 0, 0, 0, 0], [4, 5, 6, 9, 0, 0, 0, 0]]
    p = tmp_path / "m.pcd"
    _write_pcd(p, pts)
    xyz, inten = read_pcd(str(p))
    assert xyz.tolist() == [[1, 2, 3], [4, 5, 6]]
    assert inten.tolist() == [7, 9]


def test_voxel_downsample_keeps_one_per_cell():
    xyz = np.array([[0.01, 0, 0], [0.02, 0, 0], [0.5, 0, 0]], np.float32)
    inten = np.array([1, 2, 3], np.float32)
    x2, i2 = voxel_downsample(xyz, 0.1, inten)
    assert len(x2) == 2 and i2.tolist() == [1, 3]
    assert voxel_downsample(xyz, 0, None)[0] is xyz


def test_floor_z_is_low_percentile():
    z = np.concatenate([np.full(980, 2.0), np.full(20, -0.4)])
    assert abs(floor_z(z) - (-0.4)) < 1e-6


def test_path_length_ignores_high_rate_jitter():
    t = np.arange(0, 10, 0.001)                       # 1 kHz, 10 s 정지 + ±1cm 떨림
    p = np.zeros((len(t), 3), np.float32)
    p[:, 0] = 0.01 * np.sign(np.sin(t * 2000))
    assert path_length(t, p) < 0.5                     # 떨림을 다 더하면 ~200 m
    t2 = np.linspace(0, 10, 101)                       # 직선 5 m
    p2 = np.stack([t2 * 0.5, 0 * t2, 0 * t2], -1)
    assert abs(path_length(t2, p2) - 5.0) < 1e-3


def test_read_tum(tmp_path):
    p = tmp_path / "t.tum"
    p.write_text("1.0 1 2 3 0 0 0 1\n2.0 4 5 6 0 0 0 1\n")
    t, xyz = read_tum(str(p))
    assert t.tolist() == [1.0, 2.0] and xyz[1].tolist() == [4, 5, 6]


def test_save_html_embeds_points_and_traj(tmp_path):
    xyz = np.random.default_rng(0).random((100, 3)).astype(np.float32)
    ch, ci = colors(xyz, None)
    assert ci is None and ch.shape == (100, 3) and ch.dtype == np.uint8
    traj = np.zeros((20000, 3), np.float32)
    path = tmp_path / "v.html"
    n = save_html(xyz, ch, None, str(path), "T", "I", traj=traj, max_points=50)
    assert n == 50
    s = path.read_text(encoding="utf-8")
    d = json.loads(s[s.index("const D=") + 8:s.index(";\nfunction dec")])
    assert len(base64.b64decode(d["p"])) == 50 * 12
    assert len(base64.b64decode(d["traj"])) <= 5000 * 12
    assert "__" not in s.replace("__proto__", "")  # 자리표시자 모두 치환
