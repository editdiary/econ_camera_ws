"""판 배치 가이드: 카메라 이미지에서 LiDAR 도 보는 영역(밝게)만 남기고 나머지는 어둡게.

사용: python board_guide.py <cloud.npy> <frame_dir> --calib ... --orientation ... --T T_front_lidar.npy -o <out_dir>
(누적 점군·추출 프레임은 make_board_guide.sh 가 만들어 준다)
"""
import argparse
import pathlib
import sys

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "verify"))
from ds_model import load_rig  # noqa: E402
from chain import transform  # noqa: E402
from solve_board import front_of  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cloud")
    ap.add_argument("frame_dir")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--orientation", required=True)
    ap.add_argument("--T", required=True)
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    rig = load_rig(a.calib, a.orientation)
    T = np.load(a.T)
    P = np.load(a.cloud)[:, :3]
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    panels = []
    for idx in rig.indices:
        cam = rig.idx_to_name[idx]
        img = cv2.imread(str(pathlib.Path(a.frame_dir) / f"cam{idx}.jpg"))
        Pc = transform(rig.T_cam_front[cam] @ T, P)
        u, v, ok = rig.cams_by_name[cam].project(Pc)
        m = ok & front_of(Pc) & (u >= 0) & (u < img.shape[1]) & (v >= 0) & (v < img.shape[0])
        mask = np.zeros(img.shape[:2], np.uint8)
        mask[v[m].astype(int), u[m].astype(int)] = 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((15, 15), np.uint8))
        g = img.copy()
        dim = (img * 0.3).astype(np.uint8)
        g[mask == 0] = dim[mask == 0]
        cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(g, cs, -1, (0, 255, 0), 3)
        cv2.putText(g, f"{cam}: bright = LiDAR also sees", (15, 40), 0, 1.0, (0, 255, 0), 2)
        cv2.imwrite(str(out / f"guide_{cam}.jpg"), g)
        panels.append((cam, cv2.resize(g, (853, 480))))
        print(f"{cam}: 함께 보는 영역 {100 * (mask > 0).mean():.0f}%")
    order = {"left": 0, "front": 1, "right": 2}
    panels.sort(key=lambda p: order.get(p[0], 9))
    cv2.imwrite(str(out / "guide_all.jpg"), np.hstack([p[1] for p in panels]))
    print(f"저장: {out}/guide_*.jpg")


if __name__ == "__main__":
    main()
