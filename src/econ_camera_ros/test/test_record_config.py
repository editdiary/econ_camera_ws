import pytest

from econ_camera_ros import record_config as rc


@pytest.mark.parametrize("spec", ["auto", "AUTO", "", "  auto "])
def test_auto_uses_all_detected_sorted(spec):
    assert rc.resolve_devices(spec, [2, 0, 1]) == [0, 1, 2]


def test_auto_without_cameras_fails():
    with pytest.raises(ValueError, match="카메라가 없다"):
        rc.resolve_devices("auto", [])


@pytest.mark.parametrize("spec", ["0,1,2", "[0, 1, 2]", "0 1 2", "2,0,1"])
def test_explicit_list_formats(spec):
    assert rc.resolve_devices(spec, [0, 1, 2, 3]) == [0, 1, 2]


def test_explicit_missing_device_fails_and_names_it():
    with pytest.raises(ValueError, match="/dev/video3"):
        rc.resolve_devices("0,1,2,3", [0, 1, 2])


@pytest.mark.parametrize("spec, msg", [("0,x", "숫자 목록"), ("0,0,1", "중복"), (",", "비어")])
def test_explicit_invalid(spec, msg):
    with pytest.raises(ValueError, match=msg):
        rc.resolve_devices(spec, [0, 1, 2])


def test_summary_warns_below_four():
    msg, warn = rc.device_summary([0, 1, 2])
    assert warn and "3대" in msg and "/dev/video2" in msg
    assert rc.device_summary([0, 1, 2, 3])[1] is False


def test_record_cmd_camera_only():
    cmd = rc.record_cmd([0, 2])
    assert cmd[:5] == ["ros2", "bag", "record", "-s", "mcap"]
    assert cmd[5:] == ["/camera0/image_raw/compressed", "/camera2/image_raw/compressed"]
    assert "-a" not in cmd and "/unilidar/cloud" not in cmd


def test_record_cmd_with_lidar_and_output():
    cmd = rc.record_cmd([0, 1, 2], lidar=True, output="run01")
    assert cmd[5:7] == ["-o", "run01"]
    assert cmd[7:] == [rc.camera_topic(d) for d in (0, 1, 2)] + rc.LIDAR_TOPICS


def test_ws_root_from_prefix():
    assert rc.ws_root_from_prefix("/home/u/ws/install/econ_camera_ros") == "/home/u/ws"


def test_output_path_default_is_lab_test_with_ros2_name():
    from datetime import datetime
    out = rc.output_path("", "/home/u/ws", now=datetime(2026, 12, 1, 17, 42, 5))
    assert out == "/home/u/ws/data/lab_test/rosbag2_2026_12_01-17_42_05"


def test_output_path_explicit_overrides(tmp_path, monkeypatch):
    assert rc.output_path("/abs/run01", "/home/u/ws") == "/abs/run01"
    monkeypatch.chdir(tmp_path)
    assert rc.output_path("run01", "/home/u/ws") == str(tmp_path / "run01")


def test_record_cmd_extra_topics_dedup():
    cmd = rc.record_cmd([0], output="o", extra_topics=rc.LIDAR_TOPICS_REMAPPED + ["/tf", "/tf"])
    assert cmd[7:] == [rc.camera_topic(0)] + rc.LIDAR_TOPICS_REMAPPED + ["/tf"]
    assert "/unilidar/tf" in cmd
