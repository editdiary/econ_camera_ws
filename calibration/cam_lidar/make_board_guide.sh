#!/usr/bin/env bash
# 판 배치 가이드 생성: bash make_board_guide.sh <bag_dir> <calib.yaml> <orientation.json> <T_front_lidar.npy>
# 결과: <bag_dir>_guide/guide_{front,left,right,all}.jpg
set -e
BAG=$(realpath "$1"); CALIB=$(realpath "$2"); ORI=$(realpath "$3"); T=$(realpath "$4")
WS=$(cd "$(dirname "$0")/../.." && pwd); HERE="$WS/calibration/cam_lidar"; OUT="${BAG}_guide"
mkdir -p "$OUT"
( set +u; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
  ros2 run econ_camera_ros bag_extract "$BAG" -o "$OUT/ext" >/dev/null
  python3 "$HERE/accumulate_cloud.py" "$BAG" -o "$OUT/cloud.npy" --window 60 --voxel 0.02 | grep static )
FR=$(ls -d "$OUT"/ext/frame_* | sort | awk '{a[NR]=$0} END{print a[int(NR/2)+1]}')
env -u PYTHONPATH "$HOME/miniconda3/envs/calib/bin/python" "$HERE/board_guide.py" "$OUT/cloud.npy" "$FR" \
  --calib "$CALIB" --orientation "$ORI" --T "$T" -o "$OUT"
rm -rf "$OUT/ext"
