import pytest
from econ_camera_ros import cam_layout as cl


def test_order_from_json_ring_order():
    orientation = {"cam0": "left", "cam1": "right", "cam2": "front", "cam3": "rear"}
    assert cl.order_from_json(orientation) == [(2, "front"), (1, "right"), (3, "rear"), (0, "left")]


def test_order_from_json_identity_mapping():
    # cam0=front..cam3=left 이면 링 순서 인덱스가 [0,1,2,3] 그대로.
    orientation = {"cam0": "front", "cam1": "right", "cam2": "rear", "cam3": "left"}
    assert cl.order_from_json(orientation) == [(0, "front"), (1, "right"), (2, "rear"), (3, "left")]


def test_order_from_json_missing_direction():
    # rear 누락 + left 중복 → 무효.
    orientation = {"cam0": "left", "cam1": "right", "cam2": "front", "cam3": "left"}
    with pytest.raises(ValueError):
        cl.order_from_json(orientation)


def test_order_from_json_unknown_direction():
    orientation = {"cam0": "left", "cam1": "right", "cam2": "front", "cam3": "top"}
    with pytest.raises(ValueError):
        cl.order_from_json(orientation)


def test_order_from_json_wrong_keys():
    # camN 형식이 아닌 키(video3)는 무효.
    orientation = {"cam0": "left", "cam1": "right", "cam2": "front", "video3": "rear"}
    with pytest.raises(ValueError):
        cl.order_from_json(orientation)


def test_order_from_json_noncontiguous_device_numbers():
    # /dev/video2 가 빠지고 video3 으로 연결돼도 camN 번호 그대로 쓴다.
    orientation = {"cam0": "left", "cam1": "right", "cam3": "front", "cam4": "rear"}
    assert cl.order_from_json(orientation) == [(3, "front"), (1, "right"), (4, "rear"), (0, "left")]


def test_order_from_json_three_cam_chain_puts_front_in_middle():
    # 로봇 3대: Kalibr 순서는 left-front-right (연속 쌍이 모두 겹침).
    orientation = {"cam0": "front", "cam1": "right", "cam2": "left"}
    assert cl.order_from_json(orientation) == [(2, "left"), (0, "front"), (1, "right")]


def test_order_from_json_three_cam_rejects_rear():
    # 3대 배치는 front/left/right 만 지원.
    orientation = {"cam0": "front", "cam1": "right", "cam2": "rear"}
    with pytest.raises(ValueError):
        cl.order_from_json(orientation)


def test_order_from_json_unsupported_count():
    with pytest.raises(ValueError):
        cl.order_from_json({"cam0": "front", "cam1": "right"})


def test_adjacent_pairs_ring_vs_chain():
    four = {"cam0": "front", "cam1": "right", "cam2": "rear", "cam3": "left"}
    assert cl.adjacent_pairs(four) == [("front", "right"), ("right", "rear"),
                                       ("rear", "left"), ("left", "front")]
    three = {"cam0": "front", "cam1": "right", "cam2": "left"}
    assert cl.adjacent_pairs(three) == [("left", "front"), ("front", "right")]
