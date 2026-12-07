#!/usr/bin/env python3
"""녹화 bag의 특정 시각 t 한 장면을 시각화: 카메라 이미지 + LiDAR 3D 점군.

산출물(기본 <bag>/viz_t<초>/):
  - cams.jpg          : t에 가장 가까운 카메라별 프레임을 나란히 (토픽명·시각 표기)
  - cam{N}.jpg        : 카메라별 원본 JPEG (재인코딩 없이 그대로)
  - lidar_3d.html     : 브라우저에서 마우스로 돌려보는 3D 점군 뷰어 (오프라인·단일 파일)
  - lidar_3d.png      : 정적 3면도 (원근 3D / 위에서 / 옆에서)
LiDAR는 t 주변 --window 초 동안의 스캔을 센서 프레임 그대로 누적한다(LIO 없음) —
센서가 정지해 있던 구간이면 선명하고, 움직였다면 번진다.

사용:
  source /opt/ros/humble/setup.bash && source <ws>/install/setup.bash
  python3 tools/viz_bag_sample.py <bag> [--t 20] [--window 1.0] [--out DIR]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mapping"))
from check_lidar_bag import cloud_to_xyz  # noqa: E402
from pc_html import colors, save_html  # noqa: E402  (3D 뷰어 공용 모듈)

CLOUD_TOPIC = "/unilidar/cloud"
MAX_HTML_POINTS = 250_000  # 한 장면 뷰어는 가볍게


def cloud_fields(msg, names):
    """PointCloud2에서 추가 float32 필드(intensity 등)를 읽는다. 없으면 None. xyz 유한 마스크와 같은 순서."""
    off = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
    xyz = np.stack([buf[:, off[k]:off[k] + 4].copy().view(np.float32).reshape(n)
                    for k in "xyz"], -1)
    ok = np.isfinite(xyz).all(1)
    out = {}
    for nm in names:
        out[nm] = (buf[:, off[nm]:off[nm] + 4].copy().view(np.float32).reshape(n)[ok]
                   if nm in off else None)
    return out


def read_scene(bag, t_rel, window):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from sensor_msgs.msg import PointCloud2

    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id="mcap"), ConverterOptions("", ""))
    meta = r.get_metadata()
    t0 = meta.starting_time.nanoseconds
    dur = meta.duration.nanoseconds / 1e9
    if t_rel is None:
        t_rel = dur / 2
    t_rel = min(max(t_rel, 0.0), dur)
    tc = t0 + int(t_rel * 1e9)
    half = int(window * 1e9 / 2)
    cams = {}          # topic -> (|dt|, stamp, jpeg bytes)
    clouds = []        # (xyz, intensity)
    while r.has_next():
        topic, data, stamp = r.read_next()
        if topic.endswith("/image_raw/compressed"):
            dt = abs(stamp - tc)
            if dt < 200_000_000 and (topic not in cams or dt < cams[topic][0]):
                from sensor_msgs.msg import CompressedImage
                msg = deserialize_message(data, CompressedImage)
                cams[topic] = (dt, stamp, bytes(msg.data))
        elif topic == CLOUD_TOPIC and abs(stamp - tc) <= half:
            msg = deserialize_message(data, PointCloud2)
            xyz = cloud_to_xyz(msg)
            inten = cloud_fields(msg, ["intensity"])["intensity"]
            clouds.append((xyz, inten if inten is not None and len(inten) == len(xyz) else None))
    return t0, t_rel, dur, cams, clouds


def save_cams(cams, t0, out):
    import cv2
    tiles = []
    for topic in sorted(cams):
        _, stamp, jpg = cams[topic]
        name = topic.strip("/").split("/")[0]
        open(os.path.join(out, f"{name}.jpg"), "wb").write(jpg)
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        label = f"{name}  t={(stamp - t0) / 1e9:.3f}s"
        cv2.rectangle(img, (0, 0), (520, 44), (0, 0, 0), -1)
        cv2.putText(img, label, (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        tiles.append(img)
    if not tiles:
        return None
    h = min(t.shape[0] for t in tiles)
    tiles = [cv2.resize(t, (int(t.shape[1] * h / t.shape[0]), h)) for t in tiles]
    grid = np.hstack(tiles)
    if grid.shape[1] > 2560:
        grid = cv2.resize(grid, (2560, int(grid.shape[0] * 2560 / grid.shape[1])))
    p = os.path.join(out, "cams.jpg")
    cv2.imwrite(p, grid, [cv2.IMWRITE_JPEG_QUALITY, 92])
    return p


def save_png(xyz, ch, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    idx = np.random.default_rng(0).permutation(len(xyz))[:60000]
    p, c = xyz[idx], ch[idx] / 255.0
    lo, hi = np.percentile(p, 0.5, axis=0), np.percentile(p, 99.5, axis=0)
    keep = ((p >= lo) & (p <= hi)).all(1)
    p, c = p[keep], c[keep]
    fig = plt.figure(figsize=(18, 6.5))
    ax = fig.add_subplot(1, 3, 1, projection="3d")
    ax.scatter(p[:, 0], p[:, 1], p[:, 2], c=c, s=0.3, linewidths=0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(tuple(np.maximum(hi - lo, 0.1)))
    ax.view_init(elev=28, azim=-135)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
    ax.set_title("3D (perspective)")
    for i, (a, b, name) in enumerate([(0, 1, "top view (x-y)"), (0, 2, "side view (x-z)")]):
        ax2 = fig.add_subplot(1, 3, i + 2)
        ax2.scatter(p[:, a], p[:, b], c=c, s=0.3, linewidths=0)
        ax2.plot(0, 0, "k+", ms=14, mew=2)
        ax2.set_aspect("equal"); ax2.set_title(name)
        ax2.set_xlabel("xyz"[a] + " [m]"); ax2.set_ylabel("xyz"[b] + " [m]")
        ax2.grid(alpha=0.3)
    fig.suptitle(title + "   (color = height, + = LiDAR)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--t", type=float, default=None, help="bag 시작 기준 초 (기본: 중간)")
    ap.add_argument("--window", type=float, default=1.0, help="LiDAR 누적 시간(초, 기본 1.0)")
    ap.add_argument("--out", default=None, help="출력 폴더 (기본 <bag>/viz_t<초>)")
    a = ap.parse_args()

    bag = os.path.abspath(a.bag.rstrip("/"))
    t0, t_rel, dur, cams, clouds = read_scene(bag, a.t, a.window)
    out = a.out or os.path.join(bag, f"viz_t{t_rel:.1f}")
    os.makedirs(out, exist_ok=True)
    name = os.path.basename(bag)
    print(f"bag: {name}  길이 {dur:.1f}s  →  t={t_rel:.2f}s")

    p = save_cams(cams, t0, out)
    print(f"카메라 {len(cams)}대: " + (p if p else "없음"))

    if not clouds:
        print(f"LiDAR: t±{a.window / 2:.2f}s 안에 {CLOUD_TOPIC} 없음")
        return
    xyz = np.concatenate([c[0] for c in clouds])
    inten = (np.concatenate([c[1] for c in clouds]) if all(c[1] is not None for c in clouds) else None)
    ch, ci = colors(xyz, inten)
    title = f"{name}  t={t_rel:.1f}s"
    info = f"{len(clouds)}스캔 누적({a.window:.1f}s), {len(xyz):,}점 · 센서 프레임(LIO 없음)"
    n = save_html(xyz, ch, ci, os.path.join(out, "lidar_3d.html"), title, info,
                  max_points=MAX_HTML_POINTS)
    save_png(xyz, ch, os.path.join(out, "lidar_3d.png"), f"{title}  ({len(clouds)} scans, {len(xyz):,} pts)")
    print(f"LiDAR {len(clouds)}스캔 {len(xyz):,}점 → lidar_3d.html({n:,}점), lidar_3d.png")
    print(f"출력: {out}")


if __name__ == "__main__":
    main()
