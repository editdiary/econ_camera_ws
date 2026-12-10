# Cam–LiDAR 캘리브레이션: 판(board) + 평면 조건 방식

로봇(Vision60)에 장착한 어안 카메라 3대(front/right/left, DS 모델)와 Unitree L2 사이의
**`T_front_lidar`**(LiDAR 점 → front 카메라 좌표)를 **네모난 판**으로 구하는 절차.
2026-12-09~10 실기에서 정리했다. 규약과 `calib.yaml` 필드는 [`CAM_LIDAR_CALIBRATION.md`](CAM_LIDAR_CALIBRATION.md)와 같다.

- **이 방식을 쓰는 이유**: L2 점군은 성겨서 3D 점을 손으로 고르면 모서리에서 5~10cm씩 벗어난다
  (점 대응 방식으로 RMS 23px). 판 방식은 **3D 를 고르지 않는다.** 이미지에서는 판 꼭짓점만 클릭하고,
  LiDAR 쪽은 판에 맞은 수백~수천 점으로 평면을 맞춘다.
- **도구**: `calibration/cam_lidar/`
  - `board.py`: 순수 로직(평면 맞춤, 판 템플릿, 풀이)
  - `solve_board.py`: 실행 CLI
  - `pick_board_free.py`: 노트북용 꼭짓점 클릭 도구
  - `board_guide.py`, `make_board_guide.sh`: 배치 가이드 이미지
  - 테스트: `cd calibration/cam_lidar && conda activate calib && python -m pytest -q` (29개)
- **2026-12-10 결과(임시값)**: `data/calib_robot_261209/calib.yaml` (`verification.cam_lidar.stage: TEMPORARY`).
  §7 참고.

---

## 1. 원리

| 단계 | 내용 |
|---|---|
| 이미지 | 판 꼭짓점 4개(가려진 것은 빼고 3개 이상)를 클릭. 판이 크고 또렷해서 1~2px 정확도 |
| LiDAR | 판에 맞은 점들로 평면(법선·거리)을 맞춤. 노이즈가 평균되어 mm 수준 |
| 미지수 | `T_front_lidar`(6) + 판마다 평면 안에서의 위치·회전(3) |
| 잔차 | ① 판 템플릿(실측 가로×세로) 꼭짓점을 카메라에 투영했을 때 클릭과의 차이(px) ② LiDAR 판 점이 판 밖으로 나가면 벌점(**단측**) |

- **②가 단측인 이유**: LiDAR 가 판의 **일부만** 보는 경우가 많고, 빔 번짐 때문에 판이 가장자리마다
  3~6cm 크게 잡힌다. 그래서 "LiDAR 판 외곽 = 실제 판 외곽"으로 두면 그 차이가 위치 오차가 된다.
  "LiDAR 점은 판 안에 있어야 한다"만 쓴다.
- **판 하나를 두 카메라가 동시에 보면** 같은 판 위치를 공유해 3대를 묶는 데 효과가 크다.
- 왼쪽·오른쪽 카메라는 Kalibr cam-cam extrinsic 으로 체인 연결한다(`T_cam_front · T_front_lidar`).
  cam-cam 오차(0.2°, 3mm)는 작아서 좌우 정확도는 사실상 `T_front_lidar`가 정한다.

---

## 2. 준비물

### 판
| 조건 | 이유 |
|---|---|
| **앞면이 한 평면**, 휘지 않을 것 | LiDAR 평면 맞춤 |
| **크기를 정확히 알 것**(바깥 테두리 가로×세로, mm 단위) | 템플릿 크기. 1cm 틀리면 그대로 오차가 된다 |
| **모서리가 각질 것** | 둥근 모서리(예: 이번 CAL 보드)는 꼭짓점 클릭이 애매하다 |
| 무광, 밝은 색 | 검정·광택면은 LiDAR 점이 잘 안 나온다 |
| 60×45cm 이상 | 2.5~3m 에서 점 수·꼭짓점 선명도 확보 |
| **같은 판은 같은 크기로**, 여러 장이면 서로 구분 가능하게(뒷면 표시 등) | 이번에 흰 판 2장 세로가 44.0/45.5cm 로 달랐는데 녹화 후에 알았다 |

**다음번 권장**: 크기가 정확히 같은 폼보드(또는 합판) **3장**, 각 모서리 직각, 크기 실측 후 시작.
큰 박스는 화면에 다 안 들어오고, 작은 박스는 효과가 적었다.

### 받침
판이 **바닥에서 떠 있고 뒤쪽 벽과 50cm 이상** 떨어지게. 넘어지지 않게 고정.

### 환경
- Orin: ws 빌드, `econ_camera_ros` 런치, conda 환경 `calib`(open3d·numpy<2).
- 노트북(Windows 11): conda 환경에 `numpy`, `opencv-python`만 있으면 된다. `py -3.11` 이 아니라 `python` 으로 실행.
- Cam-Cam 결과(`calib.yaml` + `orientation.json`)가 먼저 있어야 한다([`CALIBRATION.md`](CALIBRATION.md)).

---

## 3. 배치: LiDAR 와 카메라가 **함께 보는 곳**에만

로봇 L2 는 위·바깥을 보고, 카메라는 47° 숙여 바닥을 본다. **로봇이 앉은 자세**에서 함께 보는 영역:

| 카메라 | 영역 (이미지 기준) | 실제 방향 |
|---|---|---|
| front | 화면 **위쪽 약 1/4 띠** (함께 보는 면적 24%) | 정면 약 2m 보다 먼 곳 |
| left | 화면 **오른쪽 위 쐐기** (11%) | 왼쪽 앞 대각선 |
| right | 화면 **왼쪽 위 쐐기** (13%) | 오른쪽 앞 대각선 |

- 좌우 옆·뒤는 LiDAR 가 거의 못 본다. 판을 거기 두면 쓸 수 없다.
- 판은 **영역 안에 전부** 들어가야 한다. 아래쪽이 영역 밖이면 LiDAR 에 일부만 잡힌다.
- 판을 너무 높게 두면 카메라 화면 위로 잘린다(앉은 자세에서 화면 위 끝은 수평보다 약 7° 위).
  이번에도 **front 판이 화면 맨 위 0~160px 에 몰렸고**, front 만 오차가 컸다(§7).

### 가이드 이미지 만들기 (배치 전에 한 번, 로봇 위치를 바꾸면 다시)
판 없이 10초 녹화한 뒤:
```bash
cd ~/Desktop/econ_camera_ws/data/<작업폴더>
bash ../../calibration/cam_lidar/make_board_guide.sh board/guide_tmp <calib.yaml> <orientation.json> <기존 T_front_lidar.npy>
# → board/guide_tmp_guide/guide_{front,left,right,all}.jpg (밝은 곳 = LiDAR 도 보는 곳)
```
`T_front_lidar.npy`는 대략적인 값이면 된다(이전 결과 또는 임시값).

### 장면 구성
- 판 2~3장을 **정면 / 왼쪽 앞 대각선 / 오른쪽 앞 대각선**에 나눠 둔다. 대각선 판은 front 와 옆 카메라에 동시에 잡히게.
- 장면마다 **거리(2~3.5m)와 각도(정면, 좌우 30° 돌림, 뒤로 젖힘)** 를 바꾼다. 같은 자세 반복은 효과가 적다.
- 8~10장면. **판이 비슷한 방향·거리에 몰리면 위치가 안 정해진다**(이번 scene_05~10 만으로 풀면 1σ 12cm).

### 다음번 개선 후보
- **로봇을 세운 자세로 촬영**: 카메라가 높아져 판이 화면 중앙 쪽으로 오고 함께 보는 영역이 넓어진다.
  서 있으면 미세하게 흔들리므로 녹화는 짧게, 정지 구간만 누적한다. (미검증)
- front 화면 위쪽 가장자리의 DS 모델 정확도 확인: Cam-Cam 촬영 때 AprilGrid 가 front 화면 위 가장자리까지 찍혔는지.

---

## 4. 녹화

```bash
conda deactivate
cd ~/Desktop/econ_camera_ws && source install/setup.bash
pgrep -af "record_robot|record_all|unitree_lidar" || echo "다른 녹화 없음"
mkdir -p data/<작업폴더>/board && cd data/<작업폴더>/board
ros2 launch econ_camera_ros record_all.launch.py output:=$PWD/scene_01   # 20~40초 후 Ctrl-C
```
- 로봇은 **앉힌 채 움직이지 않는다.** 장면 사이에도 로봇은 그대로, 판만 옮긴다.
- 녹화 중 **사람은 화면 밖**. 판을 놓고 물러난 뒤 시작.
- 녹화 전 `ros2 run econ_camera_ros monitor`(브라우저)로 꼭짓점이 보이는지 확인.
- 다른 녹화(`record_robot`, tmux 세션 등)가 돌고 있으면 LiDAR 포트(6201)·카메라가 잡혀
  `bind udp port failed` / `Unilidar is not initialized!` 가 나온다. 먼저 끈다.
- **첫 장면은 찍자마자 점검**(§5 의 누적 후 판 점 수 확인)하고 나머지를 찍는다.

---

## 5. 처리 (Orin)

### 5.1 이미지 추출 + 정지 누적 점군
```bash
cd ~/Desktop/econ_camera_ws && source install/setup.bash && cd data/<작업폴더>/board
for d in scene_*; do [ -d "$d" ] && [[ $d != *_ext ]] || continue
  ros2 run econ_camera_ros bag_extract $d -o ${d}_ext
  python3 ../../../calibration/cam_lidar/accumulate_cloud.py $d -o ${d}_cloud.npy --window 60 --voxel 0.01
done
```
`accumulate_cloud.py`는 rosbag2_py 가 필요해 **conda 를 끈 시스템 python** 으로 돌린다.

### 5.2 판 크기 파일 `boards.json`
```json
{"sizes": {"WHITE": [0.608, 0.4475], "WHITE_S": [0.608, 0.44], "WHITE_L": [0.608, 0.455]}}
```
- 단위 m, `[가로, 세로]`. 이름은 **접두어로** 매칭된다(긴 이름 우선).
- 판이 눕혀지거나 돌아가 있어도 가로·세로 방향은 풀이가 알아서 고른다.

### 5.3 프레임 지정 `frames.json` + 노트북 묶음
장면별로 클릭에 쓸 프레임(중간 프레임)을 정하고, 이미지 + LiDAR 영역 마스크를 묶는다.
2026-12-10 에 쓴 생성 코드는 이 문서 부록 A. 결과물:
```
board/frames.json                   {"scene_01": "frame_000500", ...}
board/laptop/images.json            [{"scene","cam","image","mask"}, ...]
board/laptop/<scene>_<cam>.jpg, <scene>_<cam>_mask.png, pick_board_free.py
```

---

## 6. 꼭짓점 클릭 (노트북)

```powershell
scp -r bev@<Orin IP>:~/Desktop/econ_camera_ws/data/<작업폴더>/board/laptop board_laptop
cd board_laptop; conda activate py311
python pick_board_free.py
scp board_corners_free.json bev@<Orin IP>:~/Desktop/econ_camera_ws/data/<작업폴더>/board/
```
- 이미지가 한 장씩 뜬다. **어두운 곳 = LiDAR 가 못 보는 곳**, 그 안의 판은 고르지 않는다.
- 판을 **드래그로 감싸면** 확대 창이 열린다 → **좌상 → 우상 → 우하 → 좌하** 클릭 → Enter → 판 번호 키
  (`1`/`2`/`0`, 도구의 `LABEL` 에 정의. 판 구성이 바뀌면 고친다).
- **가려지거나 잘린 꼭짓점은 짐작해서 찍지 말고 `x`**. 3개 이상 보여야 저장된다. 어안이라 변을 연장한 짐작은 수십 px 틀린다.
- 판 테두리(바깥)를 찍는다. 꼭짓점이 애매하면 그 판은 건너뛴다 — 정확한 판 몇 개가 애매한 판 여러 개보다 낫다.
- 키: `n` 다음, `b` 이전, `u` 마지막 판 지우기, `z` 점 취소, `q` 저장 후 종료(재실행 시 이어서).

---

## 7. 풀기 · 판정 · 기록

```bash
cd ~/Desktop/econ_camera_ws/data/<작업폴더>
conda activate calib
python ../../calibration/cam_lidar/solve_board.py board --calib calib.yaml --orientation orientation.json \
    --init <대략적인 T_front_lidar.npy> --out board/result [--scenes scene_01,scene_02] [--min-visible 4] [--write]
```
- `--init`: 수십 px·수 cm 수준의 초기값이면 된다. 처음이면 점 대응 방식(`solve_extrinsic.py`)으로 만든 임시해나 이전 결과.
- 출력: LiDAR 판 추출 로그(점 수, LiDAR 범위 vs 실측), 전체·관측별·카메라별 RMS, 1σ 불확실도,
  **판 하나씩 빼고 다시 풀었을 때 변화**, `board/result/{T_front_lidar.npy,result.json,overlay_*.jpg}`.
- `overlay_*.jpg`: 흰 선 = 풀린 판 외곽, 초록 + = 클릭. 둘이 겹쳐야 한다.
- `--write` 는 `--calib` 파일에 `extrinsics.T_front_lidar`와 `verification.cam_lidar` 를 쓴다.
  **Cam-Cam 원본(run2 등)에 바로 쓰지 말고 복사본에** 쓴다.

### 판정 기준
| 항목 | 목표 | 2026-12-10 결과 |
|---|---|---|
| 클릭 오차 RMS | 1~3px | 6.7px (front 8.6 / left 5.4 / right 5.5) |
| 1σ 불확실도 | 0.5°, 2cm 이내 | 1.1°, 3.8cm |
| 판 하나 빼기 최대 변화 | 0.5°, 2cm 이내 | 0.79°, 4.7cm |
| 오버레이 | 판 외곽·박스 모서리가 3대 모두에서 맞물림 | right·left 양호, front 몇 px 일정하게 어긋남 |

### 2026-12-10 기록
- 데이터: `data/calib_robot_261209/board/` scene_01~10 (scene_01~04: 큰/작은 박스·CAL·흰 판, scene_05~10: 흰 판 2장).
  관측 34개(꼭짓점 4개 26, 3개 10). scene_02 CAL 은 LiDAR 판 추출 오류로 자동 제외.
- 결과: `board/result_all/` → `data/calib_robot_261209/calib.yaml` 에 **TEMPORARY** 로 기록.
  LiDAR 위치(front 카메라 좌표 x 오른쪽, y 아래, z 앞) ≈ (0.108, −0.083, −0.038) m.
- 비교: 점 대응 방식 23px → 판 방식(01~04) 7.8px, 1.85°/4.4cm → 전체 6.7px, 1.1°/3.8cm.
- 남은 문제: front 오차가 다른 두 카메라보다 크다. front 판이 모두 화면 맨 위 가장자리에 있었다.

---

## 8. 시도했다가 버린 방법 (다시 하지 말 것)

| 방법 | 결과 | 이유 |
|---|---|---|
| 정지 촬영 + 3D 점 직접 클릭(`pick_correspondences.py`) | 좌·뒤 0점, 공통 시야 부족 | 정지 L2 는 좌우를 거의 못 본다 |
| 걸으며 녹화한 누적 맵(Point-LIO) + 3D 점 클릭 | RMS 23px, 위치 부호까지 틀림 | 맵 표면 두께 2~3cm, 모서리 점이 성기고 오차가 뒷면으로 쏠림 |
| direct_visual_lidar_calibration (targetless, KB4 변환) | 3대 결과가 서로 3~5°, 9~12cm 불일치, 클릭 기준 오차 2배 | L2 반사강도에 실내 무늬가 거의 없음(NID ≈ 0.977). DS→KB4 변환 오차는 0.003px 로 원인 아님. (Docker `koide3/direct_visual_lidar_calibration:humble`, `preprocess_map` 형식 입력, `xvfb-run` 대신 Xvfb 직접 기동해야 멈추지 않음. 입력·결과는 삭제함) |
| 판 외곽을 LiDAR 외곽과 같다고 두기 | 위치 5~10cm 흔들림 | 빔 번짐(+3~6cm)·부분 관측. 단측 조건으로 교체 |
| AprilGrid(4cm 태그)를 판으로 사용 / 태그로 cam-cam 재검증 | 검출 실패 | 2~4m 에서 너무 작고 흐림 |

---

## 부록 A. 노트북 묶음 생성 코드 (2026-12-10 사용)
`board/` 에서 `conda activate calib` 후 실행. `scenes`·`T` 경로만 바꾼다.
```python
import sys, json, glob, os, shutil, numpy as np, cv2
sys.path[:0] = ['../../../calibration/cam_lidar', '../../../calibration/verify']
from chain import transform
from ds_model import load_rig
from solve_board import front_of
rig = load_rig('../calib.yaml', '../orientation.json'); ci = {v: k for k, v in rig.idx_to_name.items()}
T = np.load('result/T_front_lidar.npy'); D = 'laptop'; os.makedirs(D, exist_ok=True)
imgs, frames = [], {}
for sc in [f'scene_{i:02d}' for i in range(1, 11)]:
    fr = sorted(glob.glob(f'{sc}_ext/frame_*')); f = fr[len(fr) // 2]; frames[sc] = os.path.basename(f)
    P = np.load(f'{sc}_cloud.npy')[::2, :3]
    for cam in ['front', 'left', 'right']:
        name = f'{sc}_{cam}.jpg'; shutil.copy(f'{f}/cam{ci[cam]}.jpg', f'{D}/{name}')
        Pc = transform(rig.T_cam_front[cam] @ T, P); u, v, ok = rig.cams_by_name[cam].project(Pc); ok &= front_of(Pc)
        m = ok & (u >= 0) & (u < 1280) & (v >= 0) & (v < 720)
        mask = np.zeros((720, 1280), np.uint8); mask[v[m].astype(int), u[m].astype(int)] = 255
        mask = cv2.dilate(cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8)), np.ones((15, 15), np.uint8))
        cv2.imwrite(f'{D}/{sc}_{cam}_mask.png', mask)
        imgs.append(dict(scene=sc, cam=cam, image=name, mask=f'{sc}_{cam}_mask.png'))
json.dump(imgs, open(f'{D}/images.json', 'w'), indent=1)
json.dump(frames, open('frames.json', 'w'), indent=1)
shutil.copy('../../../calibration/cam_lidar/pick_board_free.py', D)
```
`solve_board.py` 는 `board/frames*.json` 을 모두 읽어 오버레이 프레임으로 쓴다.
(구형 클릭 도구 `pick_board_corners.py` + `inventory.json`/`board_corners.json` 형식도 계속 읽는다.)

## 주의: DS 투영과 카메라 뒤쪽 점
DS 모델은 시야가 넓어 **카메라 뒤쪽 점도 "유효"로 투영**할 수 있다. 점군을 이미지에 투영하는 코드는
반드시 `solve_board.front_of(Pc)`(광축 95° 이내)로 거른다.
