#!/usr/bin/env bash
# dataset/ + aprilgrid.yaml 을 컨테이너에 마운트해 bag 생성 후 카메라 모델별 캘리브 실행.
# 사용: bash calibration/run_kalibr.sh <DATA_DIR> [ds|eucm|all]   (docker 그룹 밖이면 sudo)
#   모델 기본 ds(Double Sphere, 하류 도구가 쓰는 모델). all = ds + eucm 비교.
#   DATA_DIR 안에 dataset/(camN/<ns>.png, 3대 또는 4대) 와 aprilgrid.yaml 이 있어야 함.
# 주의:
#   - docker 그룹 밖 계정이면 sudo 필요(docker 그룹이면 불필요).
#   - 이 Jetson 커널엔 iptables 'raw' 테이블 모듈이 없어 기본 브리지 네트워크가 실패한다.
#     Kalibr 는 오프라인이라 네트워크가 불필요하므로 --network=host 로 우회.
#   - Kalibr 이미지의 ENTRYPOINT 는 shell-form 이라 넘긴 명령을 무시한다 → --entrypoint bash 로
#     덮어써야 아래 스크립트가 실행된다. 원 엔트리포인트가 주던 KALIBR_MANUAL_FOCAL_LENGTH_INIT
#     (어안 초점거리 자동 초기화 실패 대비)은 -e 로 직접 전달.
set -euo pipefail

DATA_DIR="$(realpath "${1:?usage: run_kalibr.sh <DATA_DIR> [ds|eucm|all]}")"
case "${2:-ds}" in
  ds)   KMODELS="ds-none" ;;
  eucm) KMODELS="eucm-none" ;;
  all)  KMODELS="ds-none eucm-none" ;;
  *)    echo "ERROR: 모델은 ds|eucm|all (받음: $2)"; exit 1 ;;
esac
echo "캘리브 모델: $KMODELS"
WS="/catkin_ws"   # 컨테이너 내 catkin workspace (빌드 로그로 확인됨)
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
LAYOUT="$SCRIPT_DIR/../src/econ_camera_ros/econ_camera_ros/cam_layout.py"

# orientation.json 이 있으면 인접 순서로 토픽 정렬(4대 링 front-right-rear-left, 3대 체인
# left-front-right; 포트 재연결로 cam 번호가 바뀌어도 인접 카메라가 --topics 순서상 연속되게).
# 없으면 dataset/camN 번호 순서.
if [ -f "$DATA_DIR/orientation.json" ]; then
  TOPICS="$(python3 "$LAYOUT" "$DATA_DIR/orientation.json" --topics)"
  echo "orientation.json 적용 → Kalibr 토픽 순서: $TOPICS"
else
  # dataset/ 에 있는 camN 폴더 전부(3대·4대 공통)
  TOPICS="$(ls -d "$DATA_DIR"/dataset/cam* 2>/dev/null | xargs -n1 basename | sort -V | sed 's|.*|/&/image_raw|' | tr '\n' ' ')"
  echo "orientation.json 없음 → dataset/ 번호 순서 사용: $TOPICS"
fi

# 사전 검증: 입력이 없으면 컨테이너 안에서 불투명하게 실패하므로 미리 거른다.
[ -d "$DATA_DIR/dataset" ]        || { echo "ERROR: $DATA_DIR/dataset 없음 (kalibr_bridge 먼저 실행)"; exit 1; }
[ -f "$DATA_DIR/aprilgrid.yaml" ] || { echo "ERROR: $DATA_DIR/aprilgrid.yaml 없음 (calibration/aprilgrid.yaml 복사)"; exit 1; }
N_CAMS=$(echo $TOPICS | wc -w)
[ "$N_CAMS" -ge 2 ] || { echo "ERROR: 카메라 토픽이 2개 미만 ($TOPICS)"; exit 1; }
# 이전 실행의 bag 이 남아 있으면 bagcreater 가 실패할 수 있어 제거.
rm -f "$DATA_DIR/calib.bag"

docker run --rm --network=host -e KALIBR_MANUAL_FOCAL_LENGTH_INIT=1 \
  -v "$DATA_DIR:/data" --entrypoint bash kalibr:arm64 -c "
  set -e   # bagcreater·setup 등 준비 단계 실패는 즉시 중단(단, 모델 캘리브 실패는 아래서 개별 처리)
  source $WS/devel/setup.bash
  rosrun kalibr kalibr_bagcreater --folder /data/dataset --output-bag /data/calib.bag

  # Kalibr 모델명은 ds-none / eucm-none (도움말의 유효 목록). LABEL 은 파일 접미사용 축약.
  OK_MODELS=\"\"; FAIL_MODELS=\"\"
  for M in $KMODELS; do
    LABEL=\${M%-none}
    MODELS=\$(for i in \$(seq $N_CAMS); do printf '%s ' \$M; done)   # 카메라 수만큼 반복
    echo \"── [\$LABEL] 캘리브 시작 ──\"
    # 한 모델이 실패해도(예: eucm 발산 → nan → 리포트 IndexError) 스크립트를 멈추지 않고
    # 나머지 모델과 마무리 출력을 살리도록 if 로 감싼다(set -e 우회).
    if rosrun kalibr kalibr_calibrate_cameras \
        --bag /data/calib.bag \
        --target /data/aprilgrid.yaml \
        --models \$MODELS \
        --topics $TOPICS \
        --approx-sync 0.001 \
        --dont-show-report; then
      OK_MODELS=\"\$OK_MODELS \$LABEL\"
    else
      FAIL_MODELS=\"\$FAIL_MODELS \$LABEL\"
      echo \"── [\$LABEL] 실패(무시하고 계속). 다른 모델 결과는 유지됨 ──\" >&2
    fi
    # 성공/실패 무관하게 생성된 산출물에 모델 접미사 부여. base 파일명만 정확히 지정
    # (와일드카드로 하면 앞 모델의 이미 접미사 붙은 파일까지 다시 잡혀 이중 접미사가 됨).
    # 접미사로 옮겨 두면 실패한 nan 결과가 bare calib-camchain.yaml 로 남아 혼동되는 것도 막는다.
    for base in calib-camchain.yaml calib-results-cam.txt calib-report-cam.pdf; do
      [ -e \"/data/\$base\" ] && mv \"/data/\$base\" \"/data/\${base%.*}-\$LABEL.\${base##*.}\"
    done
  done
  echo \"── 모델 요약 — 성공:\${OK_MODELS:- 없음} / 실패:\${FAIL_MODELS:- 없음} ──\"
"
echo "DONE: 성공한 모델의 /data/*-<label>.yaml 사용(예: calib-camchain-ds.yaml)."
if [ -f "$DATA_DIR/orientation.json" ]; then
  echo "── Kalibr cam 인덱스 ↔ 방향 (results.txt 대조 / calib_convert --rms 입력용) ──"
  python3 "$LAYOUT" "$DATA_DIR/orientation.json" --map | sed 's/^/  /'
fi
