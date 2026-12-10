"""누적 맵(LiDAR 프레임, accumulate_cloud.py 산출)을 카메라 3대에 투영한 오버레이.

사용:
  python map_overlay.py <cloud.npy> <frame_dir> --calib calib.yaml --orientation orientation.json -o <out_dir>
      [--T T_front_lidar.npy]  (없으면 calib.yaml 의 extrinsics.T_front_lidar)
      [--max-range 10]

산출: <out>/{depth,intensity}_{cam}.jpg, overlay_all.jpg(위: 깊이, 아래: 반사강도; left/front/right)
가까운 점이 먼 점을 가리도록 화소별 z-buffer 로 그린다.
"""
import argparse
import pathlib
import sys

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "verify"))
from ds_model import load_rig  # noqa: E402
from chain import transform  # noqa: E402
from solve_board import front_of  # noqa: E402


def render(img, u, v, depth, val, cmap, vmax, r=2):
    H, W = img.shape[:2]
    order = np.argsort(-depth)                     # 먼 점부터 → 가까운 점이 덮어씀
    u, v, val = u[order].astype(int), v[order].astype(int), val[order]
    col = cv2.applyColorMap(np.clip(val / vmax * 255, 0, 255).astype(np.uint8)[:, None], cmap)[:, 0]
    layer = img.copy()
    zb = np.full((H, W), np.inf)
    d = depth[order]
    for dy in range(-r + 1, r):
        for dx in range(-r + 1, r):
            x, y = u + dx, v + dy
            k = (x >= 0) & (x < W) & (y >= 0) & (y < H)
            x, y, dk, ck = x[k], y[k], d[k], col[k]
            closer = dk <= zb[y, x] + 0.05
            layer[y[closer], x[closer]] = ck[closer]
            zb[y[closer], x[closer]] = np.minimum(zb[y[closer], x[closer]], dk[closer])
    return cv2.addWeighted(layer, 0.75, img, 0.25, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cloud")
    ap.add_argument("frame_dir")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--orientation", required=True)
    ap.add_argument("--T")
    ap.add_argument("--max-range", type=float, default=10.0)
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    rig = load_rig(a.calib, a.orientation)
    T = np.load(a.T) if a.T else np.array(yaml.safe_load(open(a.calib))["extrinsics"]["T_front_lidar"])
    C = np.load(a.cloud)
    P, I = C[:, :3], C[:, 3]
    keep = np.linalg.norm(P, axis=1) < a.max_range
    P, I = P[keep], I[keep]
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = {"depth": [], "intensity": []}
    order = {"left": 0, "front": 1, "right": 2}
    for idx in sorted(rig.indices, key=lambda i: order.get(rig.idx_to_name[i], 9)):
        cam = rig.idx_to_name[idx]
        img = cv2.imread(str(pathlib.Path(a.frame_dir) / f"cam{idx}.jpg"))
        Pc = transform(rig.T_cam_front[cam] @ T, P)
        u, v, ok = rig.cams_by_name[cam].project(Pc)
        m = ok & front_of(Pc) & (u >= 0) & (u < img.shape[1]) & (v >= 0) & (v < img.shape[0])
        dist = np.linalg.norm(Pc[m], axis=1)
        for kind, val, cmap, vmax in [("depth", dist, cv2.COLORMAP_TURBO, 6.0),
                                      ("intensity", I[m], cv2.COLORMAP_JET, max(np.percentile(I, 95), 1))]:
            o = render(img, u[m], v[m], dist, val, cmap, vmax)
            cv2.putText(o, f"{cam} {kind}", (15, 35), 0, 1.0, (255, 255, 255), 2)
            cv2.imwrite(str(out / f"{kind}_{cam}.jpg"), o)
            rows[kind].append(cv2.resize(o, (853, 480)))
    cv2.imwrite(str(out / "overlay_all.jpg"), np.vstack([np.hstack(rows["depth"]), np.hstack(rows["intensity"])]))
    print(f"저장: {out}/  (depth 색: 파랑=가까움 → 빨강=6m+)")


if __name__ == "__main__":
    main()
