# Vision 60 상시 기록: 로봇 상태·명령·GQ7 토픽 50개를 1시간 단위 MCAP으로 남깁니다 (영상 제외)

Orin 에서 로봇이 켜져 있는 동안 ROS 2 토픽 50개를 계속 기록합니다. 영상·깊이·점구름·camera_info 는 넣지 않았습니다. 비전 쪽 실험에서 이 기록과 시각을 맞춰 쓰거나, 필요한 토픽을 더할 때 참고하세요.

**지금 상태**: 2026-12-07 12:55 부터 **꺼져 있습니다**(자동 시작 해제). 다시 켤 때까지 새 기록은 없습니다. 이전 기록은 그대로 남아 있습니다.

## 기록 방식

기록기

`ros2 bag record -s mcap --max-bag-duration 3600` — 1시간마다 새 파일, 자정에 새 날짜 폴더(1–3 초 빔)

위치(Orin)

`~/results/robot_log/YYYY-MM-DD/bag_HHMMSS/*.mcap`

ROS 설정

`ROS_DOMAIN_ID=123`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `~/.cyclonedds.xml`

보관

15일. 넘어짐 의심·비상정지가 있던 날은 90일. 남은 공간 40 GB 미만이면 오래된 날부터 지움

자동 시작

사용자 crontab(부팅 60 초 뒤 + 5분마다 확인), 우선순위 nice 10·ionice 7

시계

Xavier 시계를 Orin 에 5분마다 맞춤(기록기가 시간 응답기를 함께 띄움 — 기록을 끄면 맞춤도 멈춤)

코드

패키지 `robot_logger`(토픽 목록 `robot_logger/topics.py`, 실행기 `scripts/robot_log.sh`), Orin 설치 위치 `~/rtk_nav_ws`

## 용량

측정값 합계 약 **183 KB/s ≈ 15.8 GB/일**(로봇이 앉아 있을 때 60 초). 실제로 켜 둔 날은 약 19.5 GB/일이었습니다(걷기·명령 포함).

## 토픽 목록

주기·크기 = 2026-11-25 13:29–13:39, 로봇이 실내에 앉은 상태에서 60 초 구독한 값. 걸을 때 바뀔 수 있습니다. "이벤트" = 누가 보낼 때만 나옴(측정 때 0건).

| 토픽 | 메시지 형 | 주기 Hz | 메시지 B | KB/s | 비고 |
| --- | --- | --- | --- | --- | --- |

## 같은 날짜 폴더에 함께 남는 파일

| 파일 | 내용 | 주기 |
| --- | --- | --- |
| `params.jsonl` | 무게중심 선언 PC_PEXTB_X·Y, PAYLOAD_MASS 읽은 값 | 10분마다 + 시작 때 |
| `events.jsonl` | 넘어짐 의심(몸 기울기 > 50°), 비상정지, 로봇 상태 변화, 배터리 보호 | 사건 때 |
| `monitor_status.json` | 토픽 수신 개수·마지막 수신 뒤 시간·남은 공간 | 1분마다 덮어씀 |
| `arm_joints.jsonl` | Kinova 팔 관절각·도구 자세(읽기만), 가능하면 속도·토크·전류 | 5 Hz, 온도·전압 1 Hz |
| `arm_status.jsonl` | 팔 연결·끊김, 그리퍼 ping | 바뀔 때 + 60 초마다 |

## 읽는 법·한계

`ros2 bag info <bag_폴더>` 또는 `mcap info <파일>.mcap`. `draper_msgs`·`ghost_bms_interfaces`·`robot_control_msgs`(PlannerLog)·`ghost_manager_interfaces` 형은 Ghost 정의가 있어야 풀립니다(Orin `~/rtk_nav_ws` 에 미러 설치, 정의 원본은 Xavier).

넣지 않은 것: 카메라 영상·깊이·점구름, `/argus/*/camera_info`(25개, 합 127 KB/s). BEV 학습용 영상은 실험 때 따로 기록해야 합니다. 시각을 맞출 때는 메시지 header 시각이 Xavier 시계에서 오는 토픽이 있어(GQ7 추정) 기록 시각과 조금 다를 수 있습니다.

근거: 토픽 주기 측정 rtk_analysis/experiments/2026-11-25_topic_rates/RESULTS.md, 설치 기록 experiments/2026-11-25_robot_logging/README.md. 2026-12-07 정리.