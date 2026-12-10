"""판 기반 Cam-LiDAR 실행 스크립트: 클릭(board_corners.json) + 장면별 누적 점군 → T_front_lidar.

폴더 구조(<dir>):
  boards.json            {"sizes": {"CAL": [w, h], "WHITE": [w, h], ...}}  (m, 이름 접두어로 매칭)
  inventory.json         [{"scene", "cam", "board", "frame", ...}]  (선택, 오버레이 이미지 프레임)
  board_corners.json     {"scene/cam/board": {"uv": [[u,v]|null]*4} | {"skip": true}}   (구형 클릭 도구)
  board_corners_free.json {"scene/cam": [{"board", "uv"}, ...]}   (pick_board_free.py)
  frames*.json           {"scene": "frame_NNNNNN"}  (inventory.json 대신 오버레이 프레임 지정)
  <scene>_cloud.npy      정지 누적 점군(LiDAR 좌표, x y z i)
  <scene>_ext/<frame>/cam{N}.jpg

실행 예:
  python solve_board.py <dir> --calib run2/calib.yaml --orientation run2/orientation.json \
      --init temp_lidar/T_free.npy [--write]
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "verify"))
from ds_model import load_rig  # noqa: E402

import board as bd  # noqa: E402
from chain import extrinsic_diff, se3_inv, transform  # noqa: E402
from calib_io import write_extrinsic  # noqa: E402


def front_of(Pc, max_deg=95.0):
    """광축에서 max_deg 이내 점만. DS 는 카메라 뒤쪽 점도 '유효'로 투영할 수 있어 거른다."""
    return Pc[:, 2] > np.linalg.norm(Pc, axis=1) * np.cos(np.radians(max_deg))


def size_for(name, sizes):
    for k in sorted(sizes, key=len, reverse=True):
        if name.startswith(k):
            return tuple(sizes[k])
    raise KeyError(f"boards.json 에 '{name}' 크기가 없다")


def inside_poly(u, v, poly):
    path = poly.astype(np.float32).reshape(-1, 1, 2)
    return np.array([cv2.pointPolygonTest(path, (float(a), float(b)), False) >= 0 for a, b in zip(u, v)])


def scale_poly(poly, f):
    c = poly.mean(0)
    return c + f * (poly - c)


CAND_SCALE = 2.0


def extract_board(P, obs_group, rig, T_init, size):
    """같은 판(장면 1개)을 본 관측들 → LiDAR 판 점(평면 inlier, 연결 성분) + 평면."""
    seeds, cands = [], []
    for o in obs_group:
        uv = np.array([p for p in o["uv"] if p is not None], float)
        T = rig.T_cam_front[o["cam"]] @ T_init
        Pc = transform(T, P)
        u, v, ok = rig.cams_by_name[o["cam"]].project(Pc)
        ok &= front_of(Pc)
        dist = np.linalg.norm(Pc, axis=1)
        box = ok & (u > uv[:, 0].min() - 400) & (u < uv[:, 0].max() + 400) & \
            (v > uv[:, 1].min() - 400) & (v < uv[:, 1].max() + 400)
        idx = np.flatnonzero(box)
        core = idx[inside_poly(u[idx], v[idx], scale_poly(uv, 0.6))]
        if len(core) < 30:
            continue
        dc = dist[core]
        seeds.append(core[dc < np.percentile(dc, 30) + 0.25])     # 가장 앞 표면(판)
        cands.append(idx[inside_poly(u[idx], v[idx], scale_poly(uv, CAND_SCALE))])
    if not seeds:
        return None
    seed = np.unique(np.concatenate(seeds))
    n, d, m = bd.fit_plane(P[seed], thresh=0.02)
    cand = np.unique(np.concatenate(cands))
    on = cand[np.abs(P[cand] @ n + d) < 0.03]
    # 평면 위 연결 성분 중 seed 중심을 포함하는 것만 = 판.
    # 판과 같은 평면을 스치는 가는 띠(바닥·받침과의 교선)는 열림 연산으로 끊는다.
    cell = 0.02
    b = bd.Board(None, n, d, P[seed][m].mean(0), size)
    ab = b.to_plane(P[on])
    g = np.floor(ab / cell).astype(int)
    g0 = g.min(0)
    g -= g0
    img = np.zeros(g.max(0) + 1, np.uint8)
    img[g[:, 0], g[:, 1]] = 255
    img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    opened = cv2.morphologyEx(img, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    _, lab = cv2.connectedComponents(opened)
    c0 = np.floor(b.to_plane(P[seed][m].mean(0)[None])[0] / cell).astype(int) - g0
    c0 = np.clip(c0, 0, np.array(img.shape) - 1)
    keep_lab = lab[c0[0], c0[1]]
    if keep_lab == 0:
        sel = lab[g[:, 0], g[:, 1]]
        keep_lab = np.bincount(sel[sel > 0]).argmax() if (sel > 0).any() else 0
    comp = cv2.dilate((lab == keep_lab).astype(np.uint8), np.ones((5, 5), np.uint8)) & (img > 0)
    pts = P[on][comp[g[:, 0], g[:, 1]] > 0]
    n, d, m = bd.fit_plane(pts, thresh=0.03)
    return pts[m], n, d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--orientation", required=True)
    ap.add_argument("--init", required=True, help="초기 T_front_lidar (.npy 4x4)")
    ap.add_argument("--out", default=None, help="결과 폴더(기본 <dir>/result)")
    ap.add_argument("--write", action="store_true", help="calib.yaml 에 T_front_lidar 기록")
    ap.add_argument("--scenes", default=None, help="쉼표로 장면 제한(예: scene_05,scene_06)")
    ap.add_argument("--min-visible", type=int, default=3, help="꼭짓점이 이만큼 이상 보이는 관측만")
    a = ap.parse_args()

    D = pathlib.Path(a.dir)
    out_dir = pathlib.Path(a.out or D / "result")
    out_dir.mkdir(parents=True, exist_ok=True)
    rig = load_rig(a.calib, a.orientation)
    T_init = np.load(a.init)
    sizes = json.loads((D / "boards.json").read_text())["sizes"]
    frames = {}
    if (D / "inventory.json").exists():
        for o in json.loads((D / "inventory.json").read_text()):
            frames[o["scene"]] = o["frame"]
    for fj in D.glob("frames*.json"):
        frames.update(json.loads(fj.read_text()))
    clicks = json.loads((D / "board_corners.json").read_text()) if (D / "board_corners.json").exists() else {}
    obs = []
    # 자유 선택형(pick_board_free.py) 결과: {"scene/cam": [{"board", "uv"}, ...]}
    if (D / "board_corners_free.json").exists():
        for k, lst in json.loads((D / "board_corners_free.json").read_text()).items():
            sc, cam = k.split("/")
            for j, b in enumerate(lst):
                name = b["board"]
                if name == "WHITE":                       # 어느 판인지 모름 → 카메라끼리 묶지 않음
                    name = f"WHITE_{cam}{j}"
                obs.append(dict(scene=sc, cam=cam, board=name, uv=b["uv"]))
    for k, v in clicks.items():
        if "uv" in v:
            sc, cam, b = k.split("/")
            obs.append(dict(scene=sc, cam=cam, board=b, uv=v["uv"]))
    if a.scenes:
        keep = set(a.scenes.split(","))
        obs = [o for o in obs if o["scene"] in keep]
    obs = [o for o in obs if sum(p is not None for p in o["uv"]) >= a.min_visible]
    print(f"관측 {len(obs)}개 (꼭짓점 4개 {sum(all(p is not None for p in o['uv']) for o in obs)}, 3개 "
          f"{sum(sum(p is not None for p in o['uv']) == 3 for o in obs)})")

    # ---- LiDAR 판 추출
    clouds, boards, bpts, log = {}, {}, {}, []
    for key in sorted({(o["scene"], o["board"]) for o in obs}):
        sc, name = key
        if sc not in clouds:
            clouds[sc] = np.load(D / f"{sc}_cloud.npy")[:, :3]
        grp = [o for o in obs if (o["scene"], o["board"]) == key]
        size = size_for(name, sizes)
        got = extract_board(clouds[sc], grp, rig, T_init, size)
        if got is None:
            print(f"  [제외] {sc}/{name}: LiDAR 점 없음")
            obs = [o for o in obs if (o["scene"], o["board"]) != key]
            continue
        pts, n, d = got
        boards[key] = bd.Board(key, n, d, pts.mean(0), size)
        _, ext = bd.lidar_rect_pose(boards[key], pts, 0.0)
        big = any(e > t + 0.15 for e, t in zip(sorted(ext), sorted(size)))
        if not big:
            bpts[key] = pts
        log.append(f"  {sc}/{name:9s} 점 {len(pts):5d}  LiDAR 범위 {ext[0]*100:5.1f}x{ext[1]*100:5.1f}cm "
                   f"(실측 {size[0]*100:.1f}x{size[1]*100:.1f})"
                   + ("  ← 판보다 큼(다른 물체와 붙음) → 평면만 사용" if big else ""))
    print("LiDAR 판 추출:\n" + "\n".join(log))

    # ---- 초기값에서 광선이 LiDAR 판 평면과 안 만나는 관측(판 추출 오류)은 제외
    bad = []
    for o in obs:
        try:
            bd.init_boards([o], {(o["scene"], o["board"]): boards[(o["scene"], o["board"])]}, rig, T_init)
        except ValueError:
            bad.append(o)
    for o in bad:
        print(f"  [제외] {o['scene']}/{o['cam']}/{o['board']}: 클릭 광선이 LiDAR 판 평면과 안 만남(판 추출 오류)")
    obs = [o for o in obs if o not in bad]
    used = {(o["scene"], o["board"]) for o in obs}
    boards = {k: v for k, v in boards.items() if k in used}
    bpts = {k: v for k, v in bpts.items() if k in used}

    # ---- 풀이
    res = bd.solve(obs, boards, rig, T_init, board_points=bpts)
    T = res["T"]
    print(f"\n전체 RMS {res['rms']:.2f}px | 1σ 회전 {res['sigma'][0]:.2f}° 위치 {res['sigma'][1]*100:.1f}cm")
    for o, e in zip(obs, res["per_obs"]):
        print(f"  {o['scene']}/{o['cam']:5s}/{o['board']:9s} {e:5.2f}px")
    for cam in ("front", "left", "right"):
        e = [x for o, x in zip(obs, res["per_obs"]) if o["cam"] == cam]
        if e:
            print(f"  [{cam}] 관측 {len(e)}개 RMS {np.sqrt(np.mean(np.square(e))):.2f}px")
    for k, b in boards.items():
        if k in bpts:
            print(f"  판 위치 검증 {k[0]}/{k[1]}: LiDAR 판 점의 {bd.lidar_inside_ratio(b, res['poses'][k], bpts[k])*100:.0f}% 가 풀린 판 안")
    d0, t0 = extrinsic_diff(T, T_init)
    p_lidar = se3_inv(T)[:3, 3]
    print(f"\n초기값 대비 {d0:.2f}°, {t0*100:.1f}cm | LiDAR 위치(front 카메라 좌표, x→오른쪽 y→아래 z→앞) "
          f"{np.round(p_lidar, 3)}")

    # ---- 판 하나씩 빼고 다시 풀기(안정성)
    loo = []
    for k in boards:
        sub = [o for o in obs if (o["scene"], o["board"]) != k]
        if len({o["cam"] for o in sub}) < 3:
            continue
        r = bd.solve(sub, {kk: v for kk, v in boards.items() if kk != k}, rig, T_init,
                     board_points={kk: v for kk, v in bpts.items() if kk != k})
        loo.append((k, *extrinsic_diff(r["T"], T)))
    if loo:
        print("\n판 하나씩 빼고 다시 풀었을 때 변화:")
        for k, dg, dm in loo:
            print(f"  -{k[0]}/{k[1]:9s} {dg:.2f}°, {dm*100:.1f}cm")
        print(f"  최대 {max(x[1] for x in loo):.2f}°, {max(x[2] for x in loo)*100:.1f}cm")

    np.save(out_dir / "T_front_lidar.npy", T)
    json.dump(dict(T_front_lidar=T.tolist(), rms_px=res["rms"], sigma_deg_m=res["sigma"],
                   n_obs=len(obs), loo=[[f"{k[0]}/{k[1]}", dg, dm] for k, dg, dm in loo]),
              open(out_dir / "result.json", "w"), indent=1)

    # ---- 오버레이(판 꼭짓점 + LiDAR 깊이)
    ci = {v: k for k, v in rig.idx_to_name.items()}
    done = set()
    for o in obs:
        sc, cam = o["scene"], o["cam"]
        if (sc, cam) in done:
            continue
        done.add((sc, cam))
        fr = frames[sc]
        img = cv2.imread(str(D / f"{sc}_ext" / fr / f"cam{ci[cam]}.jpg"))
        P = clouds[sc]
        Pc = transform(rig.T_cam_front[cam] @ T, P)
        u, v, ok = rig.cams_by_name[cam].project(Pc)
        ok &= front_of(Pc)
        dist = np.linalg.norm(Pc, axis=1)
        m = ok & (u >= 0) & (u < img.shape[1]) & (v >= 0) & (v < img.shape[0]) & (dist < 6)
        order = np.argsort(-dist[m])
        col = cv2.applyColorMap(np.clip(dist[m][order] / 5 * 255, 0, 255).astype(np.uint8)[:, None], cv2.COLORMAP_JET)[:, 0]
        ov = img.copy()
        ov[v[m][order].astype(int), u[m][order].astype(int)] = col
        img = cv2.addWeighted(img, 0.45, ov, 0.55, 0)
        for oo in obs:
            if (oo["scene"], oo["cam"]) != (sc, cam):
                continue
            b = boards[(sc, oo["board"])]
            C = transform(rig.T_cam_front[cam] @ T, b.corners(*res["poses"][(sc, oo["board"])]))
            pu, pv, _ = rig.cams_by_name[cam].project(C)
            cv2.polylines(img, [np.stack([pu, pv], -1).astype(np.int32)], True, (255, 255, 255), 2)
            for p in oo["uv"]:
                if p is not None:
                    cv2.drawMarker(img, tuple(int(x) for x in p), (0, 255, 0), cv2.MARKER_CROSS, 16, 2)
        cv2.putText(img, f"{sc} {cam}  white=solved board, green=clicked", (15, 30), 0, 0.8, (255, 255, 255), 2)
        cv2.imwrite(str(out_dir / f"overlay_{sc}_{cam}.jpg"), img)
    print(f"\n저장: {out_dir}/ (T_front_lidar.npy, result.json, overlay_*.jpg)")

    if a.write:
        write_extrinsic(a.calib, T, dict(method="board_plane", rms_px=round(res["rms"], 3),
                                         n_obs=len(obs), sigma_deg=round(res["sigma"][0], 3),
                                         sigma_m=round(res["sigma"][1], 4)))
        print(f"기록: {a.calib} 의 T_front_lidar")


if __name__ == "__main__":
    main()
