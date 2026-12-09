#!/usr/bin/env python3
"""수동 2D–3D 대응점 수집 → correspondences.json.

흐름(카메라 1대씩): (1) 이미지 창에서 물리 점 픽셀 클릭 → (2) open3d 창에서 같은 점 클릭.
이미지: 좌클릭=점 추가, z=마지막 점 취소, 다른 키=종료.
open3d VisualizerWithEditing: shift+좌클릭=점 선택, shift+우클릭=취소, 창 닫으면 종료.
의존성은 cv2·numpy·open3d 뿐이라 이 파일만 다른 PC(예: Windows 노트북)로 복사해 써도 된다.

사용:
  python3 pick_correspondences.py --cloud cloud.npy --image extracted/frame_000800/cam2.jpg \
    --cam front --out correspondences.json --append
"""
import argparse
import json
import pathlib

import cv2
import numpy as np
import open3d as o3d


def pick_pixels(image_path):
    """이미지 창 클릭 → [(u,v), ...]. z=마지막 점 취소, 그 외 키=종료."""
    base = cv2.imread(image_path)
    if base is None:
        raise FileNotFoundError(image_path)
    win = "image (click points, z=undo, other key=done)"
    pts = []

    def redraw():
        img = base.copy()
        for k, (x, y) in enumerate(pts, 1):
            cv2.circle(img, (int(x), int(y)), 5, (0, 0, 255), -1)
            cv2.putText(img, str(k), (int(x) + 6, int(y)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 255), 2)
        cv2.imshow(win, img)

    def on_click(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            pts.append((float(x), float(y)))
            redraw()

    redraw()
    cv2.setMouseCallback(win, on_click)
    while True:
        key = cv2.waitKey(0) & 0xFF
        if key == ord("z"):
            if pts:
                pts.pop()
            redraw()
            continue
        break
    cv2.destroyAllWindows()
    return pts


def intensity_colors(intensity):
    """반사강도 → RGB(0~1). 상하위 2% 잘라 정규화 후 turbo 컬러맵."""
    lo, hi = np.percentile(intensity, [2, 98])
    g = np.clip((intensity - lo) / max(hi - lo, 1e-6), 0, 1)
    bgr = cv2.applyColorMap((g * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO)
    return bgr.reshape(-1, 3)[:, ::-1].astype(np.float64) / 255.0


def pick_points_3d(xyzi):
    """open3d 편집 뷰 → 선택 점 인덱스 리스트.

    shift+좌클릭=선택, shift+우클릭=마지막 선택 취소, 창 닫기=종료. 색=반사강도.
    """
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(xyzi[:, :3])
    if xyzi.shape[1] >= 4:
        pc.colors = o3d.utility.Vector3dVector(intensity_colors(xyzi[:, 3]))
    vis = o3d.visualization.VisualizerWithEditing()
    vis.create_window("cloud (shift+click same points, shift+right=undo, close=done)")
    vis.add_geometry(pc)
    vis.get_render_option().point_size = 3.0
    vis.run()
    vis.destroy_window()
    return vis.get_picked_points()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cloud", required=True)
    ap.add_argument("--image", required=True)
    ap.add_argument("--cam", required=True, help="orientation.json 의 방향명(front/right/left[/rear])")
    ap.add_argument("--out", required=True)
    ap.add_argument("--append", action="store_true", help="기존 out에 이어붙임")
    args = ap.parse_args()

    xyzi = np.load(args.cloud)
    uv = pick_pixels(args.image)
    idx = pick_points_3d(xyzi)
    n = min(len(uv), len(idx))
    if len(uv) != len(idx):
        print(f"[WARN] 2D {len(uv)} != 3D {len(idx)} -> using first {n} pairs")

    corrs = []
    if args.append and pathlib.Path(args.out).exists():
        corrs = json.loads(pathlib.Path(args.out).read_text(encoding="utf-8"))
    for i in range(n):
        corrs.append({"cam": args.cam, "uv": list(uv[i]),
                      "xyz": xyzi[idx[i], :3].tolist()})
    pathlib.Path(args.out).write_text(json.dumps(corrs, indent=1), encoding="utf-8")
    print(f"{n} pairs saved (total {len(corrs)}) -> {args.out}")


if __name__ == "__main__":
    main()
