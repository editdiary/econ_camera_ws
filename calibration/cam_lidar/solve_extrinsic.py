#!/usr/bin/env python3
"""대응점(correspondences.json) → T_front_lidar → calib.yaml 기록.

correspondences.json = [{"cam":"front","uv":[u,v],"xyz":[x,y,z]}, ...]
초기값: --init-rpy/--init-xyz(대략 장착, deg·m), calib.yaml 의 기존 T_front_lidar, 또는 둘 다
없거나 --init-auto 면 대응점 PnP 자동 추정.

사용:
  python3 solve_extrinsic.py correspondences.json \
    --calib ../../data/calib_260723/calib.yaml --orientation orientation.json \
    --init-rpy -90 0 0 --init-xyz 0.05 0 0.1 --holdout 3 --stage 1
"""
import argparse
import json
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "verify"))
from ds_model import load_rig  # noqa: E402

from calib_io import load_T_front_lidar, write_extrinsic  # noqa: E402
from chain import (camera_center, extrinsic_diff, init_from_corrs, per_camera_rms,  # noqa: E402
                   residuals,
                   se3_from_rpy_xyz, se3_inv, se3_to_rvec_tvec, solve, solve_per_camera)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("corrs")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--orientation", required=True)
    ap.add_argument("--init-rpy", type=float, nargs=3, metavar=("R", "P", "Y"))
    ap.add_argument("--init-xyz", type=float, nargs=3, metavar=("X", "Y", "Z"), default=[0, 0, 0])
    ap.add_argument("--init-auto", action="store_true",
                    help="초기값을 대응점 PnP 로 자동 추정(--init-rpy·기존 T 무시). 둘 다 없을 때도 자동")
    ap.add_argument("--holdout", type=int, default=0, help="검증용으로 제외할 대응점 수")
    ap.add_argument("--huber", type=float, default=2.0)
    ap.add_argument("--stage", type=int, default=1)
    ap.add_argument("--no-write", action="store_true", help="calib.yaml 기록 생략(미리보기)")
    ap.add_argument("--per-camera", action="store_true",
                    help="카메라별 독립 풀이로 카메라 간 extrinsic(Kalibr)을 교차검증(진단, 기록 안 함)")
    args = ap.parse_args()

    corrs = json.loads(pathlib.Path(args.corrs).read_text())
    rig = load_rig(args.calib, args.orientation)

    if args.init_rpy is not None:
        init_T = se3_from_rpy_xyz(*args.init_rpy, *args.init_xyz)
    elif args.init_auto:
        init_T = None
    else:
        init_T = load_T_front_lidar(args.calib)
    if init_T is None:
        # 장착 방향을 몰라도 되게: 대응점으로 카메라별 PnP → 가장 잘 맞는 후보를 초기값으로.
        got = init_from_corrs(corrs, rig)
        if got is None:
            print("[에러] 자동 초기값 실패(한 카메라에 광축 ±75° 안 대응점 6개 이상 필요). "
                  "--init-rpy/--init-xyz 를 주거나 대응점을 늘린다", file=sys.stderr)
            sys.exit(1)
        init_T, init_rms, src = got
        print(f"자동 초기값: {src} 카메라 PnP 기반 (초기 RMS {init_rms:.1f} px)")

    hold = corrs[len(corrs) - args.holdout:] if args.holdout else []
    train = corrs[:len(corrs) - args.holdout] if args.holdout else corrs
    T, rms, per = solve(train, rig, init_T, huber=args.huber)
    print(f"T_front_lidar =\n{np.array2string(T, precision=6)}")
    print(f"train RMS = {rms:.3f} px (n={len(train)}, max={per.max():.2f})")
    for name, (r_cam, n_cam) in per_camera_rms(train, per).items():
        print(f"  {name:6s} RMS = {r_cam:.3f} px (n={n_cam})")

    hold_rms = None
    if hold:
        # 홀드아웃은 재최적화 없이 학습된 T로 재투영만.
        params = np.concatenate(se3_to_rvec_tvec(T))
        r = residuals(params, hold, rig).reshape(-1, 2)
        hold_rms = float(np.sqrt(np.mean((r ** 2).sum(1))))
        print(f"holdout RMS = {hold_rms:.3f} px (n={len(hold)})")

    if args.per_camera:
        report_per_camera(train, rig, T, args.huber)

    if not args.no_write:
        meta = {"method": "manual-pnp-ds", "reproj_rms_px": round(rms, 3), "stage": args.stage}
        if hold_rms is not None:
            meta["holdout_rms_px"] = round(hold_rms, 3)
        write_extrinsic(args.calib, T, meta)
        print(f"→ {args.calib} 에 T_front_lidar + verification.cam_lidar 기록")


def report_per_camera(corrs, rig, T_front_lidar, huber):
    """카메라별 독립 T_cam_lidar → LiDAR 경유 카메라 간 extrinsic 을 Kalibr 값과 비교."""
    print("\n── 카메라별 독립 풀이 (카메라 간 extrinsic 교차검증) ──")
    sol = solve_per_camera(corrs, rig, T_front_lidar, huber=huber)
    for name, (_, r_cam, n_cam) in sol.items():
        print(f"  {name:6s} 독립 RMS = {r_cam:.3f} px (n={n_cam})")
    if "front" not in sol:
        print("  front 대응점이 6개 미만이라 비교 불가")
        return
    T_fl = sol["front"][0]
    lidar_based = {"front": np.eye(4)}
    for name, (T_cl, _, _) in sol.items():
        if name == "front":
            continue
        T_cf = T_cl @ se3_inv(T_fl)  # LiDAR 경유 T_cam_front
        lidar_based[name] = T_cf
        deg, m = extrinsic_diff(T_cf, rig.T_cam_front[name])
        print(f"  T_{name}_front: LiDAR경유 vs Kalibr  회전차 {deg:.2f}°  이동차 {m * 1000:.0f} mm")
    names = sorted(lidar_based)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d_l = np.linalg.norm(camera_center(lidar_based[a]) - camera_center(lidar_based[b]))
            d_k = np.linalg.norm(camera_center(rig.T_cam_front[a]) - camera_center(rig.T_cam_front[b]))
            print(f"  {a}-{b} 중심거리: LiDAR경유 {d_l * 100:.1f} cm / Kalibr {d_k * 100:.1f} cm")
    print("  (독립 풀이는 대응점 수·분포에 민감 — 카메라당 10개 이상, 가깝고 먼 점을 섞을 것)")


if __name__ == "__main__":
    main()
