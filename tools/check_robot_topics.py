#!/usr/bin/env python3
"""Vision60 로봇 토픽 50개가 지금 이 Orin에서 '실제로 기록되는지' 짧게 시험 녹화해 판정한다.

동료 기록기와 같은 조건(도메인 123 + CycloneDDS, eno1 고정)으로 `ros2 bag record`를 N초 돌리고
토픽별로 다음 중 하나로 분류한다.
  ✅ 수신        메시지가 들어옴(Hz 표시)
  ⏸ 이벤트 0건  명령류 — 누가 보낼 때만 나오므로 정지 상태 0건은 정상
  ❌ 형 정의 없음 Ghost 전용 메시지 형이 이 환경에 없어 rosbag2가 건너뜀
  ❌ 발행자 없음  지금 그 토픽을 내는 노드가 없음
  ❌ 0건         구독은 됐지만 메시지가 안 옴

사용(ROS source 필요, 이 ws 루트에서):
  source /opt/ros/humble/setup.bash
  python3 tools/check_robot_topics.py                 # 20초 시험, 임시 bag은 지움
  python3 tools/check_robot_topics.py --secs 30 --keep data/lab_test/robot_probe
  python3 tools/check_robot_topics.py --iface eno1    # 로봇망 인터페이스가 다르면 지정
종료 코드: 계속 나와야 할(state) 토픽 중 하나라도 ❌면 1.
"""
import argparse
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "econ_camera_ros"))
from econ_camera_ros.robot_topics import EVENT_TOPICS, ROBOT_IFACE, ROBOT_TOPICS, robot_env  # noqa: E402


def run_probe(secs, out, env):
    """`ros2 bag record`를 secs초 돌리고 (로그, bag 폴더)를 돌려준다."""
    cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", out] + ROBOT_TOPICS
    p = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        log, _ = p.communicate(timeout=secs)
    except subprocess.TimeoutExpired:
        p.send_signal(signal.SIGINT)
        log, _ = p.communicate(timeout=30)
    return log


def bag_counts(bag, env):
    """{토픽: 메시지 수}와 bag 길이(초)."""
    info = subprocess.run(["ros2", "bag", "info", bag], env=env, capture_output=True, text=True).stdout
    counts = {m.group(1): int(m.group(2))
              for m in re.finditer(r"Topic: (\S+) \| Type: \S+ \| Count: (\d+)", info)}
    d = re.search(r"Duration:\s+([\d.]+)s", info)
    return counts, (float(d.group(1)) if d else 0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--secs", type=float, default=20, help="시험 녹화 길이(초), 기본 20")
    ap.add_argument("--iface", default=ROBOT_IFACE, help=f"로봇망 인터페이스, 기본 {ROBOT_IFACE}")
    ap.add_argument("--keep", metavar="DIR", help="시험 bag을 이 경로에 남김(기본: 임시 폴더 후 삭제)")
    a = ap.parse_args()

    if not shutil.which("ros2"):
        sys.exit("ros2 명령이 없다 — 먼저 `source /opt/ros/humble/setup.bash`")
    env = dict(os.environ, **robot_env(a.iface))
    tmp = None
    if a.keep:
        out = a.keep
        if os.path.exists(out):
            sys.exit(f"이미 있는 경로: {out}")
    else:
        tmp = tempfile.mkdtemp(prefix="robot_probe_")
        out = os.path.join(tmp, "bag")

    print(f"도메인 {env['ROS_DOMAIN_ID']} · {env['RMW_IMPLEMENTATION']} · 인터페이스 {a.iface} "
          f"— {len(ROBOT_TOPICS)}토픽 {a.secs:.0f}초 시험 녹화 중...")
    log = run_probe(a.secs, out, env)
    unknown = dict(re.findall(r"Topic '(\S+)' has unknown type '(\S+)'", log))
    subscribed = set(re.findall(r"Subscribed to topic '(\S+)'", log))
    counts, dur = bag_counts(out, env) if os.path.isdir(out) else ({}, 0.0)
    dur = dur if dur > 1 else a.secs

    rows, bad = [], 0
    for t in ROBOT_TOPICS:
        n = counts.get(t, 0)
        if n > 0:
            st = f"✅ 수신 {n / dur:7.1f} Hz" if t != "/tf_static" else f"✅ 수신 {n}건(정적)"
        elif t in unknown:
            st = f"❌ 형 정의 없음 ({unknown[t].split('/')[0]})"
        elif t in EVENT_TOPICS:
            st = "⏸ 이벤트 0건(정상)"
        elif t in subscribed:
            st = "❌ 0건(구독됨, 메시지 없음)"
        else:
            st = "❌ 발행자 없음"
        if st.startswith("❌") and t not in EVENT_TOPICS:
            bad += 1
        rows.append((t, n, st))

    print(f"\n{'토픽':32s} {'건수':>6s}  판정")
    for t, n, st in rows:
        print(f"{t:32s} {n:6d}  {st}")
    ok = sum(1 for _, _, s in rows if s.startswith("✅"))
    ev = sum(1 for _, _, s in rows if s.startswith("⏸"))
    print(f"\n요약: 수신 {ok} · 이벤트 0건 {ev} · 문제 {len(rows) - ok - ev} / 전체 {len(rows)}"
          f"  (시험 {dur:.1f}s)")
    if unknown:
        pk = sorted({ty.split("/")[0] for ty in unknown.values()})
        print(f"형 정의 없음 → 해당 메시지 패키지를 source해야 기록된다: {', '.join(pk)}")
    if not counts:
        print("아무것도 안 들어옴 → 로봇 전원·eno1 연결·--iface 확인")
    if a.keep:
        print(f"시험 bag: {out}")
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
