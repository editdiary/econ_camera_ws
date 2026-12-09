"""카메라 번호(camN) ↔ 물리 방향 매핑으로 Kalibr 토픽 순서를 정렬.

Kalibr 다중 카메라 캘리브레이션은 --topics 순서상 연속된 쌍이 겹친다고 가정하므로,
토픽을 물리적으로 인접한 순서로 넘겨야 extrinsic 이 풀린다. 지원 배치:

- 4대 링(카트 리그): front-right-rear-left. 인접(90° 이웃)만 겹치고 반대편은 안 겹친다.
- 3대 체인(Vision60 로봇): left-front-right. front 를 가운데 두어 left-front, front-right 가
  연속 쌍이 된다(left-right 는 뒤쪽이 로봇 몸체라 안 겹침). 기준(front)이 Kalibr cam1 이 되므로
  calib_convert 가 front 기준으로 재기준화한다.

orientation.json = {"cam0":"front", "cam1":"right", "cam2":"left"}
(모니터 커버 테스트로 각 cam 의 방향을 확인해 수동 작성). camN 의 N 은 /dev/videoN.

순수 로직(order_from_json·adjacent_pairs)만 단위 테스트하고, CLI 출력은 run_kalibr.sh 에서 수동 검증.

실행:
    python3 -m econ_camera_ros.cam_layout orientation.json --topics
    python3 -m econ_camera_ros.cam_layout orientation.json --map
    python3 -m econ_camera_ros.cam_layout orientation.json --count
"""

import argparse
import json
import re

# 대수 → (Kalibr 토픽 순서, 닫힌 링 여부). front = extrinsic 기준.
LAYOUTS = {
    4: (["front", "right", "rear", "left"], True),
    3: (["left", "front", "right"], False),
}
RING = LAYOUTS[4][0]   # 하위 호환
_KEY_RE = re.compile(r"^cam(\d+)$")


def _layout_for(orientation):
    n = len(orientation)
    if n not in LAYOUTS:
        raise ValueError(f"지원 대수는 {sorted(LAYOUTS)} 대 (받음: {n}대 {sorted(orientation)})")
    return LAYOUTS[n]


def order_from_json(orientation):
    """{"cam0":"front", ...} → Kalibr 토픽 순서 [(cam_idx, direction), ...]. 검증 포함."""
    for k in orientation:
        if not _KEY_RE.match(k):
            raise ValueError(f"orientation 키는 camN 형식이어야 함 (받음: {k!r})")
    order, _ = _layout_for(orientation)
    dirs = list(orientation.values())
    if sorted(dirs) != sorted(order):
        raise ValueError(f"{len(order)}대 orientation 값은 {order} 각 1개씩이어야 함 (받음: {dirs})")
    dir_to_idx = {d: int(_KEY_RE.match(k).group(1)) for k, d in orientation.items()}
    return [(dir_to_idx[d], d) for d in order]


def adjacent_pairs(orientation):
    """시야가 겹치는 인접 방향 쌍 [(dirA, dirB), ...] (4대는 링, 3대는 체인)."""
    order, closed = _layout_for(orientation)
    pairs = [(order[i], order[i + 1]) for i in range(len(order) - 1)]
    if closed:
        pairs.append((order[-1], order[0]))
    return pairs


def main():
    p = argparse.ArgumentParser(description="orientation.json → Kalibr 토픽 순서")
    p.add_argument("orientation", help="cam↔방향 매핑 json")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--topics", action="store_true", help="Kalibr 순서 /camN/image_raw 목록")
    g.add_argument("--map", action="store_true", help="Kalibr cam인덱스 ↔ 방향 ↔ 토픽 표")
    g.add_argument("--count", action="store_true", help="카메라 대수")
    a = p.parse_args()

    with open(a.orientation) as f:
        order = order_from_json(json.load(f))
    if a.topics:
        print(" ".join(f"/cam{idx}/image_raw" for idx, _ in order))
    elif a.count:
        print(len(order))
    else:
        for i, (idx, d) in enumerate(order):
            print(f"Kalibr cam{i} = {d} (/cam{idx}/image_raw)")


if __name__ == "__main__":
    main()
