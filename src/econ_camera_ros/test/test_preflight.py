"""tools/preflight.py · tools/check_robot_topics.py 순수 판정 함수 테스트(네트워크·ROS 불필요)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools"))
from check_robot_topics import BAD, EVENT, OK, SILENT, classify  # noqa: E402
from preflight import (FAIL, PASS, WARN, disp_width, find_addr, pad, parse_cidrs,  # noqa: E402
                       parse_ping, ping_hint, verdict)

PING_OK = """2 packets transmitted, 2 received, 0% packet loss, time 1001ms
rtt min/avg/max/mdev = 0.811/0.843/0.875/0.032 ms"""
PING_UNREACH = """From 192.168.1.2 icmp_seq=1 Destination Host Unreachable
3 packets transmitted, 0 received, +3 errors, 100% packet loss, time 2034ms"""
PING_NOROUTE = "ping: connect: Network is unreachable"
PING_TIMEOUT = "2 packets transmitted, 0 received, 100% packet loss, time 1010ms"


def test_parse_ping_cases():
    assert parse_ping(PING_OK) == (True, 0.843, "")
    assert parse_ping(PING_UNREACH) == (False, None, "no_answer")
    assert parse_ping(PING_NOROUTE) == (False, None, "no_route")
    assert parse_ping(PING_TIMEOUT) == (False, None, "timeout")


def test_ping_hint_points_to_address_setup_only_when_no_route():
    assert "§0-3" in ping_hint("no_route", "LiDAR")
    assert "전원" in ping_hint("no_answer", "LiDAR") and "§0-3" not in ping_hint("timeout", "LiDAR")


def test_parse_cidrs_and_find_addr():
    saved = parse_cidrs("192.168.168.200/24, 192.168.1.2/24")
    assert saved == ["192.168.168.200/24", "192.168.1.2/24"]
    assert find_addr(saved, "192.168.1.62") == "192.168.1.2/24"
    assert find_addr(saved, "192.168.168.105") == "192.168.168.200/24"
    assert find_addr(["192.168.168.200/24"], "192.168.1.62") is None
    assert find_addr([], "192.168.1.62") is None


def test_pad_aligns_korean_by_display_width():
    assert disp_width("로봇 ab") == 7
    assert disp_width(pad("로봇", 8)) == 8 and disp_width(pad("ab", 8)) == 8


def test_verdict_counts():
    rs = [("a", PASS, "", "", ""), ("a", FAIL, "", "", ""), ("b", WARN, "", "", ""), ("b", PASS, "", "", "")]
    assert verdict(rs) == (1, 1, 2)


def test_classify_robot_topics():
    topics = ["/mcu/state/vel", "/joy", "/odom", "/mcu/state/d_imu", "/mcu/state/imu", "/mm/status"]
    rows = classify({"/mcu/state/vel": 50}, 10.0, {"/mcu/state/d_imu": "draper_msgs/msg/ImuBundle"},
                    {"/mcu/state/imu"}, topics)
    kind = {t: k for t, _, k, _ in rows}
    assert kind == {"/mcu/state/vel": OK, "/joy": EVENT, "/odom": SILENT,
                    "/mcu/state/d_imu": BAD, "/mcu/state/imu": BAD, "/mm/status": BAD}
    st = {t: s for t, _, _, s in rows}
    assert "5.0 Hz" in st["/mcu/state/vel"] and "draper_msgs" in st["/mcu/state/d_imu"]
    assert "구독됨" in st["/mcu/state/imu"] and "발행자 없음" in st["/mm/status"]
