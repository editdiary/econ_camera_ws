"""라이다→카메라 투영 체인과 DS-PnP 최적화(순수 로직).

extrinsic 규약: T_<target>_<source> = source 점 → target 점.
투영: pixel = cam.project(T_cam_front · T_front_lidar · P_lidar).
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares


def se3(rvec, tvec):
    """rvec(축각,rad,(3,)) + tvec((3,)) → 4x4."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.asarray(rvec, float)).as_matrix()
    T[:3, 3] = np.asarray(tvec, float)
    return T


def se3_inv(T):
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def se3_to_rvec_tvec(T):
    rvec = Rotation.from_matrix(T[:3, :3]).as_rotvec()
    return rvec, T[:3, 3].copy()


def se3_from_rpy_xyz(roll, pitch, yaw, x, y, z, degrees=True):
    R = Rotation.from_euler("xyz", [roll, pitch, yaw], degrees=degrees).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def transform(T, P):
    """T(4x4) 로 P(...,3) 변환 → (...,3)."""
    P = np.asarray(P, float)
    return P @ T[:3, :3].T + T[:3, 3]


_INVALID_PENALTY = 1e3


def project(P_lidar, T_front_lidar, T_cam_front, cam):
    """라이다 점 → 카메라 픽셀. cam=DoubleSphereCamera. 반환 (u, v, valid)."""
    P_front = transform(T_front_lidar, P_lidar)
    P_cam = transform(T_cam_front, P_front)
    return cam.project(P_cam)


def residuals(params, corrs, rig):
    """params=(6,) rvec+tvec → 대응점별 (u,v) 재투영 잔차 평탄화(2N,)."""
    T = se3(params[:3], params[3:])
    out = np.empty(2 * len(corrs), float)
    for i, c in enumerate(corrs):
        cam = rig.cams_by_name[c["cam"]]
        u, v, ok = project(np.asarray(c["xyz"], float), T, rig.T_cam_front[c["cam"]], cam)
        if ok:
            out[2 * i] = u - c["uv"][0]
            out[2 * i + 1] = v - c["uv"][1]
        else:
            out[2 * i] = out[2 * i + 1] = _INVALID_PENALTY
    return out


def solve(corrs, rig, init_T, huber=2.0):
    """대응점→T_front_lidar. 반환 (T(4,4), rms_px, per_point_px(N,))."""
    r0, t0 = se3_to_rvec_tvec(init_T)
    x0 = np.concatenate([r0, t0])
    res = least_squares(residuals, x0, args=(corrs, rig), loss="huber", f_scale=huber)
    T = se3(res.x[:3], res.x[3:])
    r = res.fun.reshape(-1, 2)
    per = np.hypot(r[:, 0], r[:, 1])
    rms = float(np.sqrt(np.mean(per ** 2)))
    return T, rms, per


def per_camera_rms(corrs, per):
    """대응점별 오차(per, px) → {cam: (rms_px, n)}."""
    out = {}
    for name in sorted({c["cam"] for c in corrs}):
        e = np.array([per[i] for i, c in enumerate(corrs) if c["cam"] == name])
        out[name] = (float(np.sqrt(np.mean(e ** 2))), len(e))
    return out


class _SingleCamRig:
    """카메라 1대를 자기 기준(T_cam_front=I)으로 보는 residuals 용 최소 리그."""

    def __init__(self, cams_by_name, name):
        self.cams_by_name = cams_by_name
        self.T_cam_front = {name: np.eye(4)}


def solve_per_camera(corrs, rig, init_T_front_lidar, huber=2.0, min_corrs=6):
    """카메라마다 T_cam_lidar 를 독립으로 푼다(카메라 간 extrinsic 미사용).

    초기값만 rig.T_cam_front · init_T_front_lidar 를 쓰고, 최적화는 그 카메라 대응점만으로 한다.
    반환 {cam: (T_cam_lidar(4,4), rms_px, n)}. 대응점 min_corrs 미만 카메라는 제외.
    """
    out = {}
    for name in sorted({c["cam"] for c in corrs}):
        sub = [c for c in corrs if c["cam"] == name]
        if len(sub) < min_corrs:
            continue
        T0 = rig.T_cam_front[name] @ init_T_front_lidar
        T, rms, _ = solve(sub, _SingleCamRig(rig.cams_by_name, name), T0, huber=huber)
        out[name] = (T, rms, len(sub))
    return out


def extrinsic_diff(T_a, T_b):
    """두 4x4 의 차이 → (회전 차 deg, 이동 차 m)."""
    dR = T_a[:3, :3] @ T_b[:3, :3].T
    deg = float(np.degrees(np.linalg.norm(Rotation.from_matrix(dR).as_rotvec())))
    return deg, float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))


def camera_center(T_cam_front):
    """T_cam_front → front 프레임에서 그 카메라 광학 중심."""
    return -T_cam_front[:3, :3].T @ T_cam_front[:3, 3]


def init_from_corrs(corrs, rig, min_corrs=6):
    """대응점만으로 T_front_lidar 초기값 추정(장착 방향을 몰라도 됨).

    카메라마다 클릭 픽셀을 DS 역투영해 광선으로 바꾸고, 광축 ±75° 안쪽 광선을 정규화 좌표로 써서
    SQPnP(cv2) 로 T_cam_lidar 를 구한 뒤 T_front_lidar = T_cam_front⁻¹ · T_cam_lidar 로 옮긴다.
    카메라별 후보 중 전체 대응점 재투영 RMS 가 가장 작은 것을 반환 (T, rms, 출처카메라).
    """
    import cv2

    best = None
    for name in sorted({c["cam"] for c in corrs}):
        sub = [c for c in corrs if c["cam"] == name]
        cam = rig.cams_by_name[name]
        uv = np.array([c["uv"] for c in sub], float)
        rays, ok = cam.unproject(uv[:, 0], uv[:, 1])
        ok = ok & (rays[:, 2] > np.cos(np.radians(75)))
        if ok.sum() < min_corrs:
            continue
        norm = rays[ok, :2] / rays[ok, 2:3]
        obj = np.array([c["xyz"] for c in sub], float)[ok]
        good, rvec, tvec = cv2.solvePnP(obj, norm, np.eye(3), None, flags=cv2.SOLVEPNP_SQPNP)
        if not good:
            continue
        T_cl = se3(rvec.ravel(), tvec.ravel())
        T_fl = se3_inv(rig.T_cam_front[name]) @ T_cl
        r = residuals(np.concatenate(se3_to_rvec_tvec(T_fl)), corrs, rig).reshape(-1, 2)
        rms = float(np.sqrt(np.mean((r ** 2).sum(1))))
        if best is None or rms < best[1]:
            best = (T_fl, rms, name)
    return best
