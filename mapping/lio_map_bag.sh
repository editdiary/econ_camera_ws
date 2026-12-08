#!/bin/bash
# lio_map_bag.sh — bag을 Point-LIO로 매핑해 {map.pcd, trajectory.tum, run_info, preview} 생성
# 사용법: ./mapping/lio_map_bag.sh <bag_path> <out_dir> [--no-preview] [--max-secs N] [--self-mask]
#   --self-mask  : 카트 뒤 수집자 박스를 map.pcd 에서 제거(카트 bag 전용). 기본 OFF = 로봇 장착 수집.
#   --max-secs N : bag 재생을 N초에서 중단(온전한 구간만 매핑). LIO 발산·낙하 등
#                  오염 구간을 잘라낼 때 사용. 재생은 realtime이라 벽시계 N초 ≈ bag N초.
set -uo pipefail

BAG="${1:?사용법: $0 <bag_path> <out_dir> [--no-preview] [--max-secs N] [--self-mask]}"
OUT="${2:?사용법: $0 <bag_path> <out_dir> [--no-preview] [--max-secs N] [--self-mask]}"
PREVIEW=1
MAX_SECS=0
SELF_MASK=false
shift 2
while [ $# -gt 0 ]; do
    case "$1" in
        --no-preview) PREVIEW=0 ;;
        --max-secs)   MAX_SECS="${2:?--max-secs 뒤에 초 값 필요}"; shift ;;
        --self-mask)  SELF_MASK=true ;;
        *) echo "[lio_map_bag] 알 수 없는 인자: $1" >&2; exit 2 ;;
    esac
    shift
done

WS="$(cd "$(dirname "$0")/.." && pwd)"
MAP_DIR="$WS/mapping"
PCD_SRC="$WS/src/point_lio/PCD/scans.pcd"

mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"

set +u   # ROS2 ament setup 스크립트는 set -u(unbound variable)와 호환되지 않음
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

echo "[lio_map_bag] bag=$BAG  out=$OUT  self_mask=$SELF_MASK"
rm -f "$PCD_SRC"   # 이전 실행 잔여 맵 제거

# 1) 궤적 로거 (백그라운드)
python3 "$MAP_DIR/pose_logger.py" "$OUT/trajectory.tum" &
LOGGER_PID=$!

# 2) 매핑 노드 (프로세스 그룹 분리)
setsid ros2 launch point_lio mapping_unilidar_l2.launch.py rviz:=false self_mask:=$SELF_MASK \
    > "$OUT/point_lio.log" 2>&1 &
NODE_PGID=$!

sleep 6   # 노드 초기화 대기

# 3) bag 재생 (블로킹). --max-secs 지정 시 그 시점에서 중단.
if [ "$MAX_SECS" -gt 0 ]; then
    echo "[lio_map_bag] 재생 시작... (최대 ${MAX_SECS}s)"
    timeout "$MAX_SECS" ros2 bag play "$BAG"
else
    echo "[lio_map_bag] 재생 시작..."
    ros2 bag play "$BAG"
fi
echo "[lio_map_bag] 재생 종료"

# 3.5) 노드가 밀린 스캔을 다 처리할 때까지 대기.
#   재생은 realtime 인데 노드가 못 따라가면 뒤처진 만큼 bag 뒷부분이 통째로 누락된다.
#   `sleep 3` 고정이던 시절 실측: 같은 bag 재실행마다 궤적이 129s/120s/108s 로 잘려
#   맵 끝이 x=36.3/34.2/30.2 m 로 제각각이었다(경고 없이 조용히 잘린다).
#   pose_logger 가 trajectory.tum 을 계속 append 하므로, 파일이 안 커지면 처리가 끝난 것.
DRAIN_MAX=${DRAIN_MAX:-180}
last=-1; still=0
for _ in $(seq 1 "$DRAIN_MAX"); do
    cur=$(stat -c %s "$OUT/trajectory.tum" 2>/dev/null || echo 0)
    if [ "$cur" = "$last" ]; then still=$((still + 1)); else still=0; last=$cur; fi
    [ "$still" -ge 5 ] && break
    sleep 1
done
echo "[lio_map_bag] 처리 완료(궤적 파일 정지 확인)"

# 4) 매핑 노드 SIGINT → scans.pcd 저장
kill -INT -"$NODE_PGID" 2>/dev/null || kill -INT "$NODE_PGID" 2>/dev/null || true
for _ in $(seq 1 40); do kill -0 "$NODE_PGID" 2>/dev/null || break; sleep 1; done

# 5) 로거 종료
kill -INT "$LOGGER_PID" 2>/dev/null || true
wait "$LOGGER_PID" 2>/dev/null || true

# 6) 산출물 수집
if [ -f "$PCD_SRC" ]; then
    mv "$PCD_SRC" "$OUT/map.pcd"
else
    echo "[lio_map_bag] 경고: scans.pcd 없음 (맵 미생성)" >&2
fi

# 7) run_info
{
    echo "bag: $BAG"
    echo "git: $(git -C "$WS" rev-parse HEAD 2>/dev/null || echo unknown)"
    echo "self_mask: $SELF_MASK"
    [ "$MAX_SECS" -gt 0 ] && echo "max_secs: $MAX_SECS"
    echo "poses: $(wc -l < "$OUT/trajectory.tum" 2>/dev/null || echo 0)"
    # 궤적이 bag 길이만큼 나왔는지 = 뒷부분이 잘리지 않았는지 판단 근거
    [ -s "$OUT/trajectory.tum" ] && echo "traj_span_s: $(awk 'NR==1{a=$1} {b=$1} END{printf "%.1f", b-a}' "$OUT/trajectory.tum")"
    [ -f "$OUT/map.pcd" ] && echo "map_points: $(grep -a -m1 '^POINTS' "$OUT/map.pcd" | awk '{print $2}')"
} > "$OUT/run_info.txt"

# 8) 미리보기
if [ "$PREVIEW" = 1 ] && [ -f "$OUT/map.pcd" ]; then
    mkdir -p "$OUT/preview"
    python3 "$MAP_DIR/pcd_preview.py" "$OUT/map.pcd" "$OUT/preview" || true
    python3 "$MAP_DIR/bev_grid.py"   "$OUT/map.pcd" "$OUT/preview" || true
    python3 "$MAP_DIR/pc_html.py"    "$OUT/map.pcd" "$OUT/preview" || true   # 3D 뷰어 map_3d.html
fi

echo "[lio_map_bag] 완료 → $OUT"
ls -la "$OUT"
