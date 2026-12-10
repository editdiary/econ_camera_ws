"""판(평면 사각형) 기반 Cam-LiDAR 캘리브레이션 순수 로직.

모델: 판 하나(장면·판 이름별 인스턴스)는 LiDAR 평면 위의 크기를 아는 직사각형이다.
  - LiDAR 평면(법선·오프셋)은 판에 맞은 점 수백~수천 개로 미리 고정한다(정밀, mm).
  - 미지수 = T_front_lidar(6) + 판 인스턴스마다 평면 안 자세(cx, cy, θ)(3).
  - 잔차 = 판 꼭짓점 4개를 해당 카메라에 투영한 픽셀 − 사용자가 클릭한 픽셀.
같은 판을 두 카메라가 함께 보면 평면 안 자세를 공유해 카메라끼리 묶인다.
3D 점을 손으로 고르지 않으므로 LiDAR 희소성의 영향을 받지 않는다.

클릭 순서: 이미지에서 보이는 대로 좌상 → 우상 → 우하 → 좌하(시계 방향).
가려진 꼭짓점은 None(최소 3개 보여야 함) — 잔차·초기화에서 빠진다.
판 치수 (가로, 세로) = (좌상-우상 변, 우상-우하 변). 판이 눕혀져 있어도 되게
초기화 때 가로/세로 바꿈·뒤집힘 중 가장 잘 맞는 배치를 고른다.
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares

from chain import se3, se3_inv, se3_to_rvec_tvec, transform


# ---------------------------------------------------------------- 평면
def fit_plane(P, thresh=0.02, iters=500, seed=0):
    """RANSAC + 최소제곱 정밀화. 반환 (n(3,), d, inlier mask). n·p + d = 0, d ≥ 0."""
    P = np.asarray(P, float)
    if len(P) < 3:
        raise ValueError("평면 맞춤에 점이 3개 이상 필요")
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        cnt = np.count_nonzero(np.abs(P @ n - n @ a) < thresh)
        if best is None or cnt > best[0]:
            best = (cnt, n, -n @ a)
    _, n, d = best
    for _ in range(3):                                   # 최소제곱 정밀화
        m = np.abs(P @ n + d) < thresh
        c = P[m].mean(0)
        _, _, vt = np.linalg.svd(P[m] - c, full_matrices=False)
        n = vt[2]
        d = -n @ c
    m = np.abs(P @ n + d) < thresh
    if d < 0:
        n, d = -n, -d
    return n, float(d), m


def plane_basis(n):
    """평면 법선 → 평면 안 정규직교 두 축 (e1, e2)."""
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(n, a)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2


def template(w, h, swap=False, mirror=False):
    """클릭 순서(좌상→우상→우하→좌하)에 대응하는 판 꼭짓점의 평면 좌표(4,2)."""
    if swap:
        w, h = h, w
    s = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
    if mirror:
        s[:, 1] *= -1
    return s


class Board:
    """판 인스턴스(장면 1개 × 판 1개). LiDAR 평면 + 평면 안 좌표계 + 꼭짓점 템플릿."""

    def __init__(self, key, n, d, origin, size):
        self.key = key
        self.n = np.asarray(n, float)
        self.d = float(d)
        self.e1, self.e2 = plane_basis(self.n)
        self.p0 = np.asarray(origin, float) - (self.n @ origin + self.d) * self.n  # 평면 위로
        self.size = size
        self.tmpl = template(*size)

    def corners(self, cx, cy, th):
        """평면 안 자세 → LiDAR 좌표계 꼭짓점 (4,3)."""
        c, s = np.cos(th), np.sin(th)
        R = np.array([[c, -s], [s, c]])
        ab = self.tmpl @ R.T + [cx, cy]
        return self.p0 + ab[:, :1] * self.e1 + ab[:, 1:] * self.e2

    def to_plane(self, Q):
        q = Q - self.p0
        return np.stack([q @ self.e1, q @ self.e2], -1)


def ray_plane(origin, dirs, n, d):
    """광선(origin + t·dir)과 평면 n·p+d=0 의 교점. 평면 뒤/평행이면 nan."""
    den = dirs @ n
    t = -(origin @ n + d) / np.where(np.abs(den) < 1e-9, np.nan, den)
    t = np.where(t > 0, t, np.nan)
    return origin + t[:, None] * dirs


def _rigid2d(src, dst):
    """2D 강체 정합(src→dst, 반사 없음): (θ, t, rms). dst 의 nan 행은 무시."""
    m = ~np.isnan(dst).any(1)
    src, dst = src[m], dst[m]
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        return None
    t = md - R @ ms
    rms = np.sqrt(np.mean(np.sum((src @ R.T + t - dst) ** 2, 1)))
    return np.arctan2(R[1, 0], R[0, 0]), t, rms


def init_board_pose(board, ab):
    """광선-평면 교점의 평면 좌표 ab(4,2) → 템플릿 배치 선택 + (cx, cy, θ). rms(m) 함께 반환."""
    best = None
    for swap in (False, True):
        for mirror in (False, True):
            tm = template(*board.size, swap, mirror)
            r = _rigid2d(tm, ab)
            if r is not None and (best is None or r[2] < best[0][2]):
                best = (r, tm)
    (th, t, rms), tm = best
    board.tmpl = tm
    return np.array([t[0], t[1], th]), rms


# ---------------------------------------------------------------- 풀이
def _uv(obs):
    """클릭 4점(가려짐=None) → (4,2), 가려진 곳은 nan."""
    return np.array([[np.nan, np.nan] if p is None else p for p in obs["uv"]], float)


def observation_rays(obs, rig, T_front_lidar):
    """관측(클릭 4점) → LiDAR 좌표계의 카메라 중심과 광선 방향(4,3)."""
    cam = rig.cams_by_name[obs["cam"]]
    uv = _uv(obs)
    dirs, ok = cam.unproject(uv[:, 0], uv[:, 1])
    ok = ok | np.isnan(uv[:, 0])
    if not ok.all():
        raise ValueError(f"{obs['scene']}/{obs['cam']}/{obs['board']}: 클릭점이 어안 유효영역 밖")
    T_lidar_cam = se3_inv(rig.T_cam_front[obs["cam"]] @ T_front_lidar)
    return T_lidar_cam[:3, 3], dirs @ T_lidar_cam[:3, :3].T


def init_boards(obs_list, boards, rig, T_init):
    """판 인스턴스별 평면 안 자세 초기값. 같은 판을 여러 카메라가 보면 첫 관측 사용."""
    poses, fit = {}, {}
    for o in obs_list:
        key = (o["scene"], o["board"])
        if key in poses:
            continue
        b = boards[key]
        c, D = observation_rays(o, rig, T_init)
        Q = ray_plane(c, D, b.n, b.d)
        if np.isnan(Q).any(1).sum() > np.isnan(_uv(o)).any(1).sum():
            raise ValueError(f"{key}: 초기값에서 광선이 판 평면과 안 만남(초기값·클릭 확인)")
        poses[key], fit[key] = init_board_pose(b, b.to_plane(Q))
    return poses, fit


def _unpack(x, keys):
    T = se3(x[:3], x[3:6])
    return T, {k: x[6 + 3 * i: 9 + 3 * i] for i, k in enumerate(keys)}


def lidar_rect_pose(board, P_in, theta_hint):
    """판 평면 점(P_in) 의 외곽 → 크기를 아는 직사각형의 평면 안 자세(cx, cy, θ).
    θ 는 90° 모호성이 있어 클릭 초기값(theta_hint)에 가장 가까운 것을 고른다."""
    import cv2
    ab = board.to_plane(P_in).astype(np.float32)
    (_, _), (_, _), ang = cv2.minAreaRect(ab)
    best = None
    for k in range(4):
        th = np.radians(ang) + k * np.pi / 2
        dth = (th - theta_hint + np.pi) % (2 * np.pi) - np.pi
        if best is None or abs(dth) < abs(best[1]):
            best = (theta_hint + dth, dth)
    th = best[0]
    c, s = np.cos(th), np.sin(th)
    loc = ab @ np.array([[c, s], [-s, c]]).T            # 판 축으로 회전한 좌표
    lo, hi = np.percentile(loc, 0.5, 0), np.percentile(loc, 99.5, 0)
    mid = (lo + hi) / 2
    center = np.array([c * mid[0] - s * mid[1], s * mid[0] + c * mid[1]])
    return np.array([center[0], center[1], th]), hi - lo


# LiDAR 판 점이 판 밖으로 나가면 벌점(단측). 판이 LiDAR 시야에 일부만 들어와도 쓸 수 있다.
INSIDE_MARGIN = 0.01      # 가장자리 번짐 허용(m)
INSIDE_SIGMA = 0.01       # 1cm 벗어남 = 잔차 1 (클릭 1px 과 같은 무게)


def outline_points(P, max_pts=80):
    """판 평면 점 → 외곽(볼록 껍질) 점(LiDAR 좌표). 고립점 영향을 줄이려 2% 안쪽 점 기준."""
    import cv2
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    ab = (P - c) @ vt[:2].T
    r = np.linalg.norm(ab - np.median(ab, 0), axis=1)
    keep = r <= np.percentile(r, 99)
    hull = cv2.convexHull(ab[keep].astype(np.float32)).reshape(-1, 2)
    idx = np.flatnonzero(keep)[[int(np.argmin(np.linalg.norm(ab[keep] - h, axis=1))) for h in hull]]
    idx = np.unique(idx)
    if len(idx) > max_pts:
        idx = idx[np.linspace(0, len(idx) - 1, max_pts).astype(int)]
    return P[idx]


def inside_residual(board, pose, Q):
    cx, cy, th = pose
    ab = board.to_plane(Q) - [cx, cy]
    c, s = np.cos(th), np.sin(th)
    loc = ab @ np.array([[c, s], [-s, c]]).T                 # 판 축 좌표
    half = np.abs(board.tmpl).max(0)
    ex = np.maximum(np.abs(loc) - half - INSIDE_MARGIN, 0.0)
    return (ex / INSIDE_SIGMA).ravel()


def residuals(x, obs_list, boards, keys, rig, priors=None):
    T, poses = _unpack(x, keys)
    out = []
    if priors:
        for k in keys:
            if k in priors:
                out.append(inside_residual(boards[k], poses[k], priors[k]))
    for o in obs_list:
        b = boards[(o["scene"], o["board"])]
        Pc = transform(rig.T_cam_front[o["cam"]] @ T, b.corners(*poses[(o["scene"], o["board"])]))
        u, v, ok = rig.cams_by_name[o["cam"]].project(Pc)
        r = np.stack([u, v], -1) - _uv(o)
        r[~ok] = 1e3
        r = np.nan_to_num(r, nan=0.0)                          # 가려진 꼭짓점은 잔차 0
        out.append(r.ravel())
    return np.concatenate(out)


def solve(obs_list, boards, rig, T_init, f_scale=2.0, board_points=None):
    """반환 dict: T, rms, per_obs(px, 관측별 RMS), poses, sigma(회전 deg, 이동 m), result.

    board_points: {key: 판 평면 점(N,3)} 를 주면 'LiDAR 판 점은 판 안에 있어야 한다'(단측) 조건을 더한다.
    평면 조건만으로는 판 평면과 나란한 방향의 이동이 판 자세로 흡수돼 약하게 정해지므로 권장.
    판이 LiDAR 시야에 일부만 보여도 그 부분만큼 조건이 된다.
    """
    poses, _ = init_boards(obs_list, boards, rig, T_init)
    keys = list(poses)
    priors = {k: outline_points(P) for k, P in (board_points or {}).items() if k in poses}
    rv, tv = se3_to_rvec_tvec(T_init)
    x0 = np.concatenate([rv, tv] + [poses[k] for k in keys])
    res = least_squares(residuals, x0, args=(obs_list, boards, keys, rig, priors),
                        loss="soft_l1", f_scale=f_scale, x_scale="jac")
    T, poses = _unpack(res.x, keys)
    r = residuals(res.x, obs_list, boards, keys, rig).reshape(-1, 4, 2)
    vis = np.array([[p is not None for p in o["uv"]] for o in obs_list])
    e2 = (r ** 2).sum(-1)
    per = np.sqrt((e2 * vis).sum(-1) / vis.sum(-1))
    rms = float(np.sqrt(e2[vis].mean()))
    # 공분산(가우스-뉴턴 근사, 잔차 분산으로 스케일) → T 의 1σ
    J = res.jac
    dof = max(2 * int(vis.sum()) - J.shape[1] + 3 * len(priors), 1)
    s2 = max(float(e2[vis].sum()) / dof, 0.25)        # 잔차가 지나치게 작을 때 과신 방지
    try:
        cov = np.linalg.inv(J.T @ J) * s2
        sig = np.sqrt(np.clip(np.diag(cov)[:6], 0, None))
        sigma = (float(np.degrees(np.linalg.norm(sig[:3]))), float(np.linalg.norm(sig[3:])))
    except np.linalg.LinAlgError:
        sigma = (float("nan"), float("nan"))
    return dict(T=T, rms=rms, per_obs=per, poses=poses, sigma=sigma, result=res)


def lidar_inside_ratio(board, pose, P_inliers, margin=0.02):
    """판 평면 점 중 풀린 직사각형 안에 드는 비율(판 위치 검증용, 1에 가까울수록 좋음)."""
    cx, cy, th = pose
    ab = board.to_plane(P_inliers) - [cx, cy]
    c, s = np.cos(-th), np.sin(-th)
    ab = ab @ np.array([[c, -s], [s, c]]).T
    hw, hh = np.abs(board.tmpl).max(0)
    return float(np.mean((np.abs(ab[:, 0]) <= hw + margin) & (np.abs(ab[:, 1]) <= hh + margin)))
