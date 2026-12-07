"""녹화 런치(record / record_all)의 공통 순수 로직 — 하드웨어·ROS 없이 테스트 가능.

- `resolve_devices`: 런치 인자 `devices`(기본 `auto`)를 실제 녹화할 `/dev/videoN` 번호 목록으로
  해석한다. `auto`는 연결된 AR0234 전부, 명시 목록은 연결 여부를 검증한다.
- `record_cmd`: `ros2 bag record` 명령. 토픽은 항상 **명시**한다(`-a` 전체기록 금지).
- `output_path`: bag 저장 경로. 기본은 실행 위치와 무관하게 `<ws>/data/lab_test/rosbag2_<시각>`.

카메라 감지(`econ_cam.controls.detect_cameras`)는 런치 파일이 호출해 결과만 넘긴다.
"""

import os
import re
from datetime import datetime

EXPECTED_CAMERAS = 4
LIDAR_TOPICS = ["/unilidar/cloud", "/unilidar/imu", "/tf", "/tf_static"]
# record_robot: 로봇 /tf와 섞이지 않게 LiDAR 드라이버의 /tf를 /unilidar/tf로 remap해 기록한다.
LIDAR_TF_REMAPPED = "/unilidar/tf"
LIDAR_TOPICS_REMAPPED = ["/unilidar/cloud", "/unilidar/imu", LIDAR_TF_REMAPPED]
DEFAULT_OUTPUT_DIR = os.path.join("data", "lab_test")  # ws 루트 기준


def camera_topic(dev):
    return f"/camera{dev}/image_raw/compressed"


def parse_device_list(spec):
    """'0,1,2' / '[0, 1, 2]' / '0 1 2' -> [0, 1, 2]. 숫자 외 토큰·중복은 ValueError."""
    tokens = [t for t in re.split(r"[\s,\[\]]+", spec) if t]
    if not tokens:
        raise ValueError(f"devices 값이 비어 있다: {spec!r}")
    try:
        devs = [int(t) for t in tokens]
    except ValueError:
        raise ValueError(f"devices는 'auto' 또는 숫자 목록(예: 0,1,2)이어야 한다: {spec!r}") from None
    dupes = sorted({d for d in devs if devs.count(d) > 1})
    if dupes:
        raise ValueError(f"devices에 중복 번호가 있다: {dupes}")
    return devs


def resolve_devices(spec, detected):
    """런치 인자 → 녹화할 장치 번호(오름차순).

    spec: 'auto'(또는 빈 값) | '0,1,2' 형태. detected: 연결된 AR0234 장치 번호 목록.
    연결 카메라가 없거나, 명시한 번호가 연결돼 있지 않으면 ValueError — 없는 장치를
    파이프라인에 넣으면 GStreamer가 에러 없이 전체 정지하므로 시작 전에 막는다.
    """
    detected = sorted(set(detected))
    text = (spec or "").strip()
    if text.lower() in ("", "auto"):
        if not detected:
            raise ValueError("연결된 AR0234 카메라가 없다 (v4l2-ctl --list-devices로 확인)")
        return detected
    devs = parse_device_list(text)
    missing = [d for d in devs if d not in detected]
    if missing:
        raise ValueError(
            f"지정한 카메라가 연결돼 있지 않다: {['/dev/video%d' % d for d in missing]} "
            f"(연결된 AR0234: {detected or '없음'})")
    return sorted(devs)


def device_summary(devs):
    """(로그 문장, 경고 여부). 기대 대수(4)보다 적으면 경고."""
    msg = f"녹화 카메라 {len(devs)}대: {['/dev/video%d' % d for d in devs]}"
    if len(devs) < EXPECTED_CAMERAS:
        return msg + f" — 기대 {EXPECTED_CAMERAS}대보다 적다(빠진 카메라 연결 확인)", True
    return msg, False


def ws_root_from_prefix(package_prefix):
    """`<ws>/install/econ_camera_ros`(colcon 기본 isolated 설치) -> `<ws>`."""
    return os.path.dirname(os.path.dirname(os.path.abspath(package_prefix)))


def output_path(output, ws_root, now=None):
    """bag 폴더 경로. output이 비면 `<ws_root>/data/lab_test/rosbag2_YYYY_MM_DD-HH_MM_SS`
    (ros2 bag 기본 이름 형식). 지정하면 그 값(상대 경로는 실행 디렉터리 기준)을 절대 경로로."""
    if output:
        return os.path.abspath(output)
    stamp = (now or datetime.now()).strftime("rosbag2_%Y_%m_%d-%H_%M_%S")
    return os.path.join(ws_root, DEFAULT_OUTPUT_DIR, stamp)


def record_cmd(devs, lidar=False, output="", extra_topics=()):
    """ros2 bag record(mcap) 명령. output이 비면 현재 디렉터리에 rosbag2_<timestamp>/.
    extra_topics: 카메라(·LiDAR) 뒤에 붙일 토픽(중복은 한 번만)."""
    topics = [camera_topic(d) for d in devs] + (LIDAR_TOPICS if lidar else [])
    for t in extra_topics:
        if t not in topics:
            topics.append(t)
    cmd = ["ros2", "bag", "record", "-s", "mcap"]
    if output:
        cmd += ["-o", output]
    return cmd + topics
