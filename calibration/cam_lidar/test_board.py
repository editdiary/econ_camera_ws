"""판 기반 Cam-LiDAR 순수 로직 테스트(합성 데이터).

실행: cd calibration/cam_lidar && python3 -m pytest -q test_board.py
"""
import sys, pathlib

import numpy as np
import pytest

from chain import se3_from_rpy_xyz, se3_inv, transform, extrinsic_diff
import board as bd

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "verify"))
from ds_model import DoubleSphereCamera, CameraRig  # noqa: E402


def _rig():
    mk = lambda n, cx: DoubleSphereCamera(xi=-0.2, alpha=0.605, fx=292.0, fy=292.0, cx=cx, cy=355.0,
                                          width=1280, height=720, name=n)
    T = {"front": np.eye(4),
         "left": se3_from_rpy_xyz(0, 70, 0, 0.45, 0.10, -0.25),
         "right": se3_from_rpy_xyz(0, -70, 0, -0.45, 0.10, -0.25)}
    return CameraRig({n: mk(n, 640.0) for n in T}, T, {0: "front", 1: "right", 2: "left"})


T_TRUE = se3_from_rpy_xyz(-60, 3, 90, 0.02, -0.12, -0.18)   # 임의의 기울어진 LiDAR→front


def _board_in_cam(rig, cam, center, yaw, pitch, size, rng, noise_px=0.7):
    """카메라 좌표계에서 판을 놓고 → LiDAR 평면·점, 클릭(잡음) 생성."""
    w, h = size
    R = se3_from_rpy_xyz(pitch, yaw, 0, *center)
    loc = np.array([[-w / 2, -h / 2, 0], [w / 2, -h / 2, 0], [w / 2, h / 2, 0], [-w / 2, h / 2, 0]])
    Cc = transform(R, loc)                                     # 카메라 좌표계 꼭짓점(좌상→…)
    T_lidar_cam = se3_inv(rig.T_cam_front[cam] @ T_TRUE)
    C_l = transform(T_lidar_cam, Cc)
    u, v, ok = rig.cams_by_name[cam].project(Cc)
    assert ok.all() and (u > 0).all() and (u < 1280).all() and (v > 0).all() and (v < 720).all()
    uv = np.stack([u, v], -1) + rng.normal(0, noise_px, (4, 2))
    # LiDAR 점: 판 위 균일 + 거리 잡음 1cm
    st = rng.uniform(0, 1, (800, 2))
    pts = C_l[0] + st[:, :1] * (C_l[1] - C_l[0]) + st[:, 1:] * (C_l[3] - C_l[0])
    n = np.cross(C_l[1] - C_l[0], C_l[3] - C_l[0]); n /= np.linalg.norm(n)
    pts += rng.normal(0, 0.01, (800, 1)) * n
    return uv, pts, C_l


def _scene(rng, noise_px=0.7):
    rig = _rig()
    specs = [("s1", "front", "A", (0.3, 0.1, 2.2), 20, -10, (0.608, 0.46)),
             ("s1", "left", "B", (-0.2, 0.0, 2.0), -25, 10, (0.457, 0.305)),
             ("s1", "right", "C", (0.1, 0.1, 2.4), 30, 0, (0.369, 0.342)),
             ("s2", "front", "A", (-0.4, 0.0, 2.6), -30, 15, (0.608, 0.46)),
             ("s2", "left", "C", (0.3, 0.2, 2.5), 15, -15, (0.369, 0.342)),
             ("s2", "right", "B", (-0.3, 0.0, 1.9), -20, 20, (0.457, 0.305))]
    obs, boards, truth, bpts = [], {}, {}, {}
    for sc, cam, name, c, yaw, pitch, size in specs:
        uv, pts, C_l = _board_in_cam(rig, cam, c, yaw, pitch, size, rng, noise_px)
        n, d, m = bd.fit_plane(pts)
        boards[(sc, name)] = bd.Board((sc, name), n, d, pts[m].mean(0), size)
        obs.append(dict(scene=sc, cam=cam, board=name, uv=uv.tolist()))
        truth[(sc, name)] = C_l
        bpts[(sc, name)] = pts[m]
    return rig, obs, boards, truth, bpts


def test_fit_plane_recovers_plane_with_outliers():
    rng = np.random.default_rng(1)
    P = np.c_[rng.uniform(-1, 1, (500, 2)), np.zeros(500)] + [0, 0, 2.0]
    P[:, 2] += rng.normal(0, 0.005, 500)
    P = np.vstack([P, rng.uniform(-1, 3, (100, 3))])           # 이상점
    n, d, m = bd.fit_plane(P)
    assert abs(abs(n[2]) - 1) < 1e-3 and abs(d - 2.0) < 5e-3 and m[:500].mean() > 0.95


def test_init_picks_swapped_template():
    b = bd.Board("k", [0, 0, 1.0], 0.0, [0, 0, 0], (0.6, 0.4))
    ab = np.array([[-0.2, -0.3], [0.2, -0.3], [0.2, 0.3], [-0.2, 0.3]])   # 세로로 세운 판
    pose, rms = bd.init_board_pose(b, ab)
    assert rms < 1e-9 and np.allclose(b.to_plane(b.corners(*pose)), ab, atol=1e-9)


def test_solve_recovers_extrinsic_from_perturbed_init():
    rng = np.random.default_rng(0)
    rig, obs, boards, _, bpts = _scene(rng)
    T_init = T_TRUE @ se3_from_rpy_xyz(2.0, -1.5, 2.5, 0.06, -0.04, 0.05)
    out = bd.solve(obs, boards, rig, T_init, board_points=bpts)
    deg, m = extrinsic_diff(out["T"], T_TRUE)
    assert out["rms"] < 1.5
    assert deg < 0.3 and m < 0.015, (deg, m)
    assert 0 < out["sigma"][0] < 1.0 and 0 < out["sigma"][1] < 0.05


def test_board_corners_match_truth_and_lidar_inside():
    rng = np.random.default_rng(3)
    rig, obs, boards, truth, bpts = _scene(rng, noise_px=0.3)
    out = bd.solve(obs, boards, rig, T_TRUE @ se3_from_rpy_xyz(1, 1, -1, 0.03, 0.03, -0.03), board_points=bpts)
    for k, b in boards.items():
        assert np.abs(b.corners(*out["poses"][k]) - truth[k]).max() < 0.02
    b = boards[("s1", "A")]
    C = truth[("s1", "A")]
    st = rng.uniform(0.05, 0.95, (200, 2))
    P = C[0] + st[:, :1] * (C[1] - C[0]) + st[:, 1:] * (C[3] - C[0])
    assert bd.lidar_inside_ratio(b, out["poses"][("s1", "A")], P) > 0.99


def test_ray_behind_plane_is_nan():
    Q = bd.ray_plane(np.zeros(3), np.array([[0, 0, -1.0]]), np.array([0, 0, 1.0]), -2.0)
    assert np.isnan(Q).all()


def test_observation_outside_fisheye_raises():
    rig = _rig()
    with pytest.raises(ValueError):
        bd.observation_rays(dict(scene="s", cam="front", board="A", uv=[[0, 0]] * 4), rig, T_TRUE)


def test_plane_only_is_weaker_than_with_lidar_outline():
    """LiDAR 외곽 조건이 평면 나란 방향 이동을 잡아 주는지(회귀 방지)."""
    rng = np.random.default_rng(0)
    rig, obs, boards, _, bpts = _scene(rng)
    T_init = T_TRUE @ se3_from_rpy_xyz(2.0, -1.5, 2.5, 0.06, -0.04, 0.05)
    with_o = bd.solve(obs, boards, rig, T_init, board_points=bpts)
    assert with_o["sigma"][1] < 0.02


def test_solve_with_hidden_corners():
    rng = np.random.default_rng(5)
    rig, obs, boards, _, bpts = _scene(rng)
    obs[0]["uv"][2] = None                                     # 한 판의 우하 꼭짓점 가려짐
    obs[3]["uv"][0] = None
    out = bd.solve(obs, boards, rig, T_TRUE @ se3_from_rpy_xyz(2, -1, 1, 0.04, -0.03, 0.03), board_points=bpts)
    deg, m = extrinsic_diff(out["T"], T_TRUE)
    assert out["rms"] < 1.5 and deg < 0.7 and m < 0.03, (deg, m)
