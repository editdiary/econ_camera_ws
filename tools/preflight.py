#!/usr/bin/env python3
"""녹화 전 사전 점검 — 네트워크·카메라·환경·로봇 상태를 한 번에 확인해 요약한다.

`record_robot.launch.py`를 켜기 전에 돌린다. 하는 일:
  [네트워크] eno1 주소(로봇·LiDAR 대역, 재부팅 후 유지 여부) · LiDAR ping · 로봇(Xavier) ping
  [카메라]   연결된 AR0234 대수
  [환경]     ws source · domain_bridge · Ghost 메시지 패키지 5개 · 이미 돌고 있는 녹화/드라이버
  [로봇]     robot_logger 시계 맞춤 · sim_node 꺼짐 · 로봇 토픽 실제 수신(N초 시험 녹화)
기록·설정은 아무것도 바꾸지 않는다(로봇 토픽 시험 bag은 임시 폴더에 만들고 지운다).

사용(ws 루트, `source install/setup.bash` 상태):
  python3 tools/preflight.py                 # 전체 점검(로봇 토픽 10초 시험 포함)
  python3 tools/preflight.py --quick         # 로봇 토픽 시험 생략(수 초)
  python3 tools/preflight.py --cams 4        # 카메라가 정확히 4대여야 통과
  python3 tools/preflight.py -v              # 로봇 토픽 50개 표까지 출력
종료 코드: ❌가 하나라도 있으면 1, 아니면 0.
"""
import argparse
import ipaddress
import os
import re
import shutil
import subprocess
import sys
import unicodedata
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "src", "econ_camera_ros"))
from econ_camera_ros.robot_topics import (CUSTOM_TYPE_PACKAGES, ROBOT_HOST,  # noqa: E402
                                          ROBOT_IFACE)

LIDAR_IP = "192.168.1.62"   # Unitree L2 공장 설정(unitree_lidar_ros2 launch의 lidar_ip)
PASS, WARN, FAIL, INFO = "✅", "⚠️ ", "❌", "ℹ️ "

# 이미 돌고 있으면 녹화와 충돌하는 우리 쪽 프로세스(카메라 점유 / LiDAR 포트 6201 점유)
CONFLICT_PATTERNS = {
    "capture_node": "카메라 캡처 노드",
    "unitree_lidar_ros2_node": "LiDAR 드라이버",
}


# ---------------------------------------------------------------- 순수 판정 함수
def parse_ping(out):
    """ping 출력 → (성공 여부, 평균 rtt[ms] 또는 None, 실패 사유 or '')."""
    m = re.search(r"(\d+) received", out)
    received = int(m.group(1)) if m else 0
    if received > 0:
        r = re.search(r"= [\d.]+/([\d.]+)/", out)
        return True, (float(r.group(1)) if r else None), ""
    if "Network is unreachable" in out:
        return False, None, "no_route"
    if "Host Unreachable" in out:
        return False, None, "no_answer"
    return False, None, "timeout"


def ping_hint(reason, what):
    """no_answer(Host Unreachable)와 timeout은 같은 상황 — 상대 장비가 안 보임."""
    if reason == "no_route":
        return "Orin에 이 대역 주소가 없음 → 문서 §0-3 (LiDAR 주소 영구 등록)"
    return f"{what} 전원(켠 직후면 10~20초 대기)·{what}↔허브 케이블 확인"


def parse_cidrs(text):
    """'192.168.168.200/24, 192.168.1.2/24' → ['192.168.168.200/24', '192.168.1.2/24']."""
    return re.findall(r"\d+\.\d+\.\d+\.\d+/\d+", text)


def find_addr(addrs, host):
    """addrs(['192.168.1.2/24', ...]) 중 host와 같은 대역인 것. 없으면 None."""
    ip = ipaddress.ip_address(host)
    for a in addrs:
        if ip in ipaddress.ip_interface(a).network:
            return a
    return None


def disp_width(s):
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def pad(s, width):
    return s + " " * max(0, width - disp_width(s))


def verdict(results):
    """results [(섹션, 상태, 이름, 내용, 조치)] → (❌ 수, ⚠️ 수, ✅ 수)."""
    return tuple(sum(1 for r in results if r[1] == s) for s in (FAIL, WARN, PASS))


# ---------------------------------------------------------------- 시스템 조회
def sh(cmd, timeout=10):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.stdout + p.stderr
    except (OSError, subprocess.TimeoutExpired):
        return ""


def iface_addrs(iface):
    return re.findall(r"inet (\S+)", sh(["ip", "-o", "-4", "addr", "show", "dev", iface]))


def saved_addrs(iface):
    """NetworkManager에 저장된(재부팅 후에도 붙는) 주소. (프로필 이름, [주소]) 또는 (None, [])."""
    for line in sh(["nmcli", "-t", "-f", "NAME,DEVICE", "con", "show", "--active"]).splitlines():
        name, _, dev = line.rpartition(":")
        if dev == iface:
            # 첫 줄 = 저장된 ipv4.addresses ("a/24, b/24"). 뒤에 활성 상태 블록이 붙어 나올 수 있다.
            got = sh(["nmcli", "-g", "ipv4.addresses", "con", "show", name]).strip()
            return name, parse_cidrs(got.splitlines()[0] if got else "")
    return None, []


def ping(host):
    return parse_ping(sh(["ping", "-c", "2", "-W", "1", host], timeout=8))


def processes():
    """[(pid, user, args)]"""
    out = sh(["ps", "-eo", "pid=,user=,args="])
    rows = []
    for line in out.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3:
            rows.append((int(parts[0]), parts[1], parts[2]))
    return rows


def detect_cameras():
    try:
        from econ_cam.controls import detect_cameras as det
        return [c["dev"] for c in det()]
    except ImportError:   # econ_cam 미설치 장비: v4l2-ctl로 직접
        devs = []
        for i in range(16):
            if os.path.exists(f"/dev/video{i}") and \
                    "ar0234" in sh(["v4l2-ctl", "-d", f"/dev/video{i}", "--info"]).lower():
                devs.append(i)
        return devs


def ros_packages():
    try:
        from ament_index_python.packages import get_packages_with_prefixes
        return set(get_packages_with_prefixes())
    except ImportError:
        return None


# ---------------------------------------------------------------- 점검 항목
def check_network(iface):
    res = []
    addrs = iface_addrs(iface)
    robot_a, lidar_a = find_addr(addrs, ROBOT_HOST), find_addr(addrs, LIDAR_IP)
    profile, saved = saved_addrs(iface)
    lidar_saved = find_addr(saved, LIDAR_IP) if saved else None
    if not addrs:
        res.append(("네트워크", FAIL, f"{iface} 주소", "주소 없음 (랜선 빠짐?)",
                    f"Orin {iface} 랜선이 허브에 꽂혔는지 확인"))
    else:
        missing = [n for n, a in (("로봇용", robot_a), ("LiDAR용", lidar_a)) if not a]
        detail = " · ".join(f"{a}({n})" for n, a in (("로봇", robot_a), ("LiDAR", lidar_a)) if a)
        if missing:
            res.append(("네트워크", FAIL, f"{iface} 주소", f"{'·'.join(missing)} 주소 없음  [{detail}]",
                        "문서 §0-3 (LiDAR 주소 영구 등록)"))
        elif not lidar_saved:
            res.append(("네트워크", WARN, f"{iface} 주소", f"{detail} — LiDAR 주소가 임시(재부팅 시 사라짐)",
                        f"문서 §0-3으로 프로필 '{profile or '?'}'에 저장"))
        else:
            res.append(("네트워크", PASS, f"{iface} 주소", f"{detail}, 프로필 '{profile}'에 저장됨", ""))

    with ThreadPoolExecutor(2) as ex:
        lidar_f, robot_f = ex.submit(ping, LIDAR_IP), ex.submit(ping, ROBOT_HOST)
    for name, host, (ok, rtt, why), what in (("LiDAR 연결", LIDAR_IP, lidar_f.result(), "LiDAR"),
                                             ("로봇 연결", ROBOT_HOST, robot_f.result(), "로봇")):
        if ok:
            res.append(("네트워크", PASS, name, f"{host} 응답 {rtt:.1f} ms" if rtt else f"{host} 응답", ""))
        else:
            res.append(("네트워크", FAIL, name, f"{host} 응답 없음", ping_hint(why, what)))
    return res


def check_cameras(expect):
    devs = detect_cameras()
    names = ", ".join(f"/dev/video{d}" for d in devs)
    if not devs:
        return [("카메라", FAIL, "AR0234 인식", "0대",
                 "Orin 전원 끈 상태에서 카메라 재연결(핫플러그 불가)")]
    if expect and len(devs) != expect:
        return [("카메라", FAIL, "AR0234 인식", f"{len(devs)}대 (기대 {expect}대)  [{names}]",
                 "빠진 카메라를 Orin 전원 끈 상태에서 재연결")]
    return [("카메라", PASS, "AR0234 인식", f"{len(devs)}대  [{names}]", "")]


def check_env(procs, me):
    res = []
    pk = ros_packages()
    if pk is None or "econ_camera_ros" not in pk:
        res.append(("환경", FAIL, "ws source", "econ_camera_ros를 못 찾음",
                    "source /opt/ros/humble/setup.bash && source install/setup.bash"))
        return res
    res.append(("환경", PASS, "ws source", "econ_camera_ros 찾음", ""))
    if "domain_bridge" in pk:
        res.append(("환경", PASS, "domain_bridge", "설치됨", ""))
    else:
        res.append(("환경", FAIL, "domain_bridge", "없음 — 로봇 토픽이 하나도 녹화되지 않음",
                    "sudo apt install -y ros-humble-domain-bridge"))
    miss = [p for p in CUSTOM_TYPE_PACKAGES if p not in pk]
    if miss:
        res.append(("환경", FAIL, "Ghost 메시지", f"{len(miss)}개 없음: {', '.join(miss)}",
                    "src/ghost_msgs/ 복사 후 colcon build (문서 §0-2)"))
    else:
        res.append(("환경", PASS, "Ghost 메시지", f"{len(CUSTOM_TYPE_PACKAGES)}개 패키지 모두 있음", ""))

    running = [(pid, label) for pid, user, args in procs if user == me and "preflight" not in args
               for pat, label in CONFLICT_PATTERNS.items() if pat in args]
    ours_rec = [pid for pid, user, args in procs
                if user == me and "bag record" in args and "robot_probe_" not in args]
    if running or ours_rec:
        what = sorted({label for _, label in running} | ({"bag 녹화"} if ours_rec else set()))
        pids = sorted({p for p, _ in running} | set(ours_rec))
        res.append(("환경", WARN, "실행 중인 녹화", f"이미 실행 중: {', '.join(what)} (pid {pids[:4]})",
                    "이전 녹화를 Ctrl-C로 끝낸 뒤 시작 (카메라·LiDAR 포트 충돌)"))
    else:
        res.append(("환경", PASS, "실행 중인 녹화", "없음 (카메라·LiDAR 사용 가능)", ""))
    return res


def check_robot_procs(procs):
    res = []
    if any("robot_logger.time_server" in a for _, _, a in procs):
        res.append(("로봇", PASS, "robot_logger", "실행 중 (로봇 시계 맞춤 동작)", ""))
    else:
        res.append(("로봇", WARN, "robot_logger", "꺼져 있음 — 로봇 토픽 시각이 센서와 어긋날 수 있음",
                    "승운님께 robot_logger 실행 요청"))
    sims = [pid for pid, _, a in procs if "sim_node" in a and "preflight" not in a]
    if sims:
        res.append(("로봇", FAIL, "sim_node", f"실행 중 (pid {sims[:3]}) — 가짜 로봇 데이터가 섞임",
                    "녹화 전에 sim_node 종료"))
    else:
        res.append(("로봇", PASS, "sim_node", "꺼져 있음", ""))
    return res


def check_robot_topics(secs, iface, verbose):
    from check_robot_topics import BAD, EVENT, OK, SILENT, probe
    rows, dur, unknown = probe(secs, iface)
    by = {k: [r for r in rows if r[2] == k] for k in (OK, EVENT, SILENT, BAD)}
    n_state = len(by[OK]) + len(by[BAD])
    detail = (f"상태 토픽 {len(by[OK])}/{n_state} 수신 · 이벤트 0건 {len(by[EVENT])}(정상) · "
              f"평소 미발행 {len(by[SILENT])}(무시)  [{dur:.0f}초 시험]")
    if verbose:
        print(f"\n  {'토픽':32s} {'건수':>6s}  판정")
        for t, n, _, st in rows:
            print(f"  {t:32s} {n:6d}  {st}")
    if not by[OK]:
        return [("로봇", FAIL, "로봇 토픽", detail, "아무것도 안 들어옴 → 로봇 전원·로봇 ping·robot_logger 확인")]
    if by[BAD]:
        names = ", ".join(t for t, *_ in by[BAD][:4]) + (" …" if len(by[BAD]) > 4 else "")
        hint = ("메시지 형 없음 → 문서 §0-2 빌드" if unknown
                else "해당 토픽 발행 노드 확인 (-v로 전체 표)")
        return [("로봇", FAIL, "로봇 토픽", f"{detail}\n안 들어옴: {names}", hint)]
    return [("로봇", PASS, "로봇 토픽", detail, "")]


# ---------------------------------------------------------------- 출력
def report(results, manual):
    width = max(disp_width(r[2]) for r in results) + 2
    section = None
    for sec, st, name, detail, hint in results:
        if sec != section:
            print(f"\n[{sec}]")
            section = sec
        lines = detail.split("\n")
        print(f"  {st} {pad(name, width)}{lines[0]}")
        for extra in lines[1:]:
            print(f"     {pad('', width)}{extra}")
        if hint and st != PASS:
            print(f"     {pad('', width)}→ {hint}")
    print("\n[직접 확인 (스크립트로 알 수 없음)]")
    for m in manual:
        print(f"  {INFO}{m}")
    f, w, p = verdict(results)
    print("\n" + "=" * 64)
    if f:
        print(f"  ❌ 녹화 불가 — 문제 {f} · 주의 {w} · 정상 {p}.  ❌ 항목부터 해결하세요.")
    elif w:
        print(f"  ⚠️  녹화 가능(주의) — 주의 {w} · 정상 {p}.  ⚠️ 항목을 확인하세요.")
    else:
        print(f"  ✅ 녹화 준비 완료 — 정상 {p}.  ros2 launch econ_camera_ros record_robot.launch.py")
    print("=" * 64)
    return 1 if f else 0


MANUAL = [
    "카메라 동기화 보드 스위치 = Internal sync (External이면 ~1fps로 멈춤)",
    "녹화 시작 후 로그 `워밍업 … 완료`, `동기 spread=0.00ms`, `제외 0개` 확인 (문서 §2-2)",
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--quick", action="store_true", help="로봇 토픽 시험 녹화 생략")
    ap.add_argument("--robot-secs", type=float, default=10, help="로봇 토픽 시험 길이(초), 기본 10")
    ap.add_argument("--cams", type=int, default=0, help="기대 카메라 대수(지정 시 다르면 ❌)")
    ap.add_argument("--iface", default=ROBOT_IFACE, help=f"로봇·LiDAR 유선 인터페이스, 기본 {ROBOT_IFACE}")
    ap.add_argument("-v", "--verbose", action="store_true", help="로봇 토픽 표 전체 출력")
    a = ap.parse_args()

    print(f"=== 녹화 전 사전 점검  {datetime.now():%Y-%m-%d %H:%M:%S} ===")
    me = os.environ.get("USER") or sh(["id", "-un"]).strip()
    procs = processes()
    results = check_network(a.iface) + check_cameras(a.cams) + check_env(procs, me) \
        + check_robot_procs(procs)
    if a.quick:
        results.append(("로봇", INFO, "로봇 토픽", "건너뜀 (--quick)", ""))
    elif not shutil.which("ros2"):
        results.append(("로봇", FAIL, "로봇 토픽", "ros2 명령 없음", "source /opt/ros/humble/setup.bash"))
    else:
        print(f"(로봇 토픽 {a.robot_secs:.0f}초 시험 녹화 중...)", flush=True)
        results += check_robot_topics(a.robot_secs, a.iface, a.verbose)
    sys.exit(report(results, MANUAL))


if __name__ == "__main__":
    main()
