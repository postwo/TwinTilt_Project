# TwinTilt

FAIRINO FR5 매니퓰레이터 2대가 미로판의 왼쪽·오른쪽 손잡이를 하나씩 단단히 잡고 함께 움직여 X축과 Y축 기울기를 만들며, 두 팔이 협동해 공을 출발점에서 출구까지 굴려 보내는 **양팔 협동 강화학습** 프로젝트입니다. 제어 정책은 MuJoCo 시뮬레이션에서 학습한 뒤 실제 로봇에 옮기며(Sim2Real), **단일 정책(PPO)** 과 **멀티에이전트 협동 정책(MAPPO)** 의 성능을 같은 조건에서 비교합니다.

| 항목 | 내용 |
| --- | --- |
| 목표 | 시뮬레이션 성공률 90% 이상, 실제 로봇 성공률 70% 이상 |
| 핵심 결과물 | PPO와 MAPPO 비교 분석, 실제 FR5 두 대 데모 영상, MuJoCo 환경·학습 코드 |
| 장비 | FR5 2대, DH Robotics PGEA-100-40-O 그리퍼 2개, 미로판(왼쪽·오른쪽 변에 손잡이 2개, 3.7×3.7cm·높이 1cm. 받침 없이 두 팔이 손잡이를 단단히 물고 듦), 판 아래 설치한 OpenCR 보드(IMU로 판 기울기 측정), 탁구공(지름 40mm, 2.7g), 천장 뎁스카메라, 측면 웹캠, GPU PC |
| 언어 | **C++17 (주 언어)**. 다른 언어가 더 효율적인 부분(강화학습 학습·분석)은 Python |
| 소프트웨어 | MuJoCo, Gymnasium, PettingZoo, Stable-Baselines3, PyTorch, OpenCV, Eigen, ONNX Runtime, FR5 SDK |
| 기간·인원 | **2026.12.9 \~ 2026.12.31** (23일), 2명 |

![미로판 실물 사진(실측 벽 길이)](maze_board.jpg)

## 결과

MuJoCo에서만 학습한 정책을 실물에서 추가 학습 없이 실행해, **PPO와 MAPPO 모두 100회 중 100회** 출구에 도달했습니다 (2026.12.26, 기준 70%).

| 실물 100회 | PPO (시드 1) | MAPPO (시드 0) |
| --- | --- | --- |
| 성공 | **100/100** | **100/100** |
| 도달 시간 평균 | 10.93초 | 10.46초 |
| 목표 기울기 변화량 | 7.11 °/s | 5.76 °/s |

![실물 100회의 도달 시간 분포, 목표 기울기 변화량, 시작 roll](../analysis/figures/gate3_real.png)

| 시뮬레이션 성공률 (시드 6개 평균, 랜덤화 켬) | PPO | MAPPO |
| --- | --- | --- |
| 실제 미로 | 100% | 100% |
| 처음 보는 무작위 미로 | 97.0% | 96.0% |

읽을 때 주의할 점:

- 실물은 미로 하나, 출발 위치 하나에서 정책마다 시드 하나로 시험했습니다. 알고리즘 일반의 비교가 아닙니다
- MAPPO는 손실을 두 팔로 평균 내서 행동 평균 감점이 PPO의 약 2배로 걸립니다. 판 움직임 차이를 방식의 효과라고만 말할 수 없습니다
- 실물 시험에서 그리퍼 안 판 밀림(roll)이 PPO 묶음에서 더 빨랐습니다
- 시뮬레이션에서 직접 조정한 PID 경로 추종 제어기도 이 과제를 풀었습니다(처음 보는 미로 100%). 강화학습 정책이 나았던 점은 도달 속도입니다. PID 코드는 아직 저장소에 없고, 실물에서는 시험하지 않았습니다

자세한 조건과 값: [관문 3 실물 시험](tests/gate3.md), [비교 분석 노트북](../analysis/analysis.ipynb)

## 작동 흐름

공이 출발 칸에서 출구 구멍(Ø42mm)에 60초 안에 들어가면 성공입니다. 어느 한 팔만으로는 공을 출구까지 보낼 수 없습니다.

| 단계 | 내용 |
| --- | --- |
| 1 준비 | 두 팔이 시작 자세로 이동해 각자 맡은 손잡이 블록을 잡고, 판을 수평으로 맞춤 |
| 2 공 배치 | 사람이 공을 출발 칸에 놓고 시작 신호를 줌 |
| 3 인식 | 천장 뎁스카메라가 공을 추적. ArUco 마커 4개로 영상 좌표를 판 좌표로 바꾸고 칼만 필터로 위치·속도 추정 |
| 4 판단 | 정책이 공 상태, 판 기울기, 출구까지의 경로 거리를 보고 두 팔의 손잡이 높이·손목 회전 변화량(4개 값, 각각 -1\~1)을 정함 |
| 5 실행 | 이 값을 축별 기울기 변화량 Δθ(±1°)로 합치고, IK 제어기가 손잡이 높이·손목 각도로 바꿔 두 팔을 동시에 움직임. 3\~5단계를 20Hz로 반복 |
| 6 종료 | 출구 도달 시 성공, 60초 경과 시 실패로 기록 |
| 7 복귀 | 판을 수평으로 되돌리고 결과를 저장한 뒤 다음 시도 준비 |

**안전**: 기울기는 소프트웨어 ±15° 제한으로 막고, 두 팔이 단단한 판을 함께 잡으므로 손목 힘 한계를 넘으면 멈춥니다. 공을 0.5초 이상 놓치면 판을 수평으로 멈추고, 그리퍼 이탈·통신 끊김 시 두 팔을 즉시 정지합니다. 실제 로봇 실행 중에는 항상 비상정지 버튼을 대기합니다.

## 강화학습 설계

두 방식은 **같은 환경, 같은 관측, 같은 보상**을 쓰고 행동을 나누는 방법만 다릅니다. 그래야 성능 차이를 학습 구조의 차이로 설명할 수 있습니다.

| 항목 | 단일 정책 PPO (팀원 A) | MAPPO (팀원 B) |
| --- | --- | --- |
| 정책 수 | 1개 | 팔마다 1개 (`arm_l`, `arm_r`) |
| 행동 | 4차원 (두 팔의 손잡이 높이·손목 회전 변화량) | 팔마다 2차원 (자기 손잡이 높이·손목 회전 변화량) |
| critic | 정책과 같은 관측 | 두 팔의 관측·행동 전체를 보는 중앙 critic |
| 도구 | Stable-Baselines3 PPO | PettingZoo 환경 + MAPPO 구현 |

- **관측 (11차원)**: 공 위치·속도, 판 기울기·각속도, 다음 경유점 방향, 출구까지 BFS 경로 거리. 순서와 단위는 `docs/obs_spec.md`에 정의합니다.
- **보상**: 경로 거리 감소량 − 시간 감점(0.01) − 기울기 변화 크기 감점 + 성공 시 100, 시간 초과 시 −10.
- **커리큘럼**: 벽 없는 판 → L자 경로 → 실제 미로 → 무작위 미로.
- **도메인 랜덤화**: 공 질량 ±20%, 마찰 0.5\~1.5배, 관측 지연 0\~50ms, 카메라 노이즈 ±2mm, 판 응답 지연.

## 사용 언어

**주 코드 언어는 C++이고, 다른 언어로 하는 것이 더 효율이 좋으면 그 언어로 합니다.** 판단 기준과 기능별 언어 표는 [`CONVENTIONS.md`](../CONVENTIONS.md) 1절에 있습니다.

| 영역 | 언어 | 이유 |
| --- | --- | --- |
| 거리맵·관측 계산 | C++ (+ Python 바인딩 `twintilt_core`) | 학습과 실제 로봇이 같은 코드를 씀 |
| 카메라 보정·공 추적·IK·FR5 통신·안전 기능·정책 실행 | C++ | 20Hz 실시간 루프, 실제 로봇 명령 경로 |
| 학습 환경·보상·PPO·MAPPO·커리큘럼·랜덤화·평가·분석 | Python | Gymnasium, PettingZoo, Stable-Baselines3, PyTorch가 Python 전용 |
| 미로판·FR5 모델 | MJCF (XML) | MuJoCo 모델 형식 |

학습한 정책은 Python에서 ONNX로 내보내고, 실제 로봇 쪽 C++ 실행 파일(`run_real`)이 ONNX Runtime으로 추론합니다. 실제 로봇 실행에는 Python이 필요하지 않습니다.

## 폴더 구조

> 코드가 들어오기 전의 계획 구조입니다. 첫 코드가 들어올 때 확정하며, 규칙은 [`CONVENTIONS.md`](../CONVENTIONS.md) 8절을 따릅니다.

```
TwinTilt/
├── README.md
├── CONVENTIONS.md · COMMIT_RULES.md   # 협업 컨벤션, 커밋 규칙
├── CMakeLists.txt                     # C++ 빌드 (라이브러리·실행 파일·바인딩·시험)
├── pyproject.toml                     # Python 패키지 (scikit-build-core로 C++ 확장 빌드)
│
├── core/                     # C++ (주 언어)
│   ├── include/twintilt/     #   공개 헤더
│   ├── src/
│   │   ├── sim/              #     BFS 거리맵, 다음 경유점 방향
│   │   ├── obs/              #     관측 계산 (학습·실제 공용)
│   │   ├── vision/           #     카메라 보정(호모그래피), 공 추적(색 검출 + 칼만 필터)
│   │   └── control/          #     IK 제어기, 안전 기능
│   ├── apps/                 #   실행 파일: run_real (ONNX 정책 실행), calib
│   ├── bindings/             #   pybind11 → Python 모듈 twintilt_core
│   └── tests/                #   GoogleTest
│
├── twintilt/                 # Python 패키지 (학습 쪽)
│   ├── sim/                  #   미로 생성기
│   ├── envs/                 #   Gymnasium 단일 환경, PettingZoo 멀티 환경, 보상, 랜덤화
│   └── rl/                   #   커리큘럼, 학습 기록, mappo/ (팔별 actor, 중앙 critic)
├── scripts/                  # train_ppo · train_mappo · evaluate · export_onnx · real_maze_layout(실측 → real.yaml 벽 좌표)
├── tests/                    # pytest (C++·Python 결과 일치 시험 포함)
│
├── dashboard/                # 대시보드 (React·TypeScript 화면, Node 서버): 라이브 트윈, 시뮬레이션, 실물 기록, 학습 기록
├── ros/                      # ROS 2: FR5 드라이버 버전 고정(fr5_driver.repos)·설치(setup_fr5_driver.sh·patches/), twintilt_bringup(launch). ws/는 git 제외
├── assets/mjcf/              # MuJoCo 모델: maze_board.xml, fr5_dual.xml
├── configs/                  # 학습·환경·랜덤화·실제 로봇 설정 (yaml)
├── analysis/                 # PPO·MAPPO 비교 분석 노트북, 그래프
├── hardware/                 # 손잡이(그리퍼 홈 포함) 3D 프린팅 부품, ArUco 마커
└── docs/                     # 계획서, 시나리오, 관측 명세, 실험·시험 기록, 트러블슈팅
```

## 문서

| 문서 | 내용 |
| --- | --- |
| [프로젝트 계획서](양팔%20미로판%20공%20굴리기%20프로젝트%20계획서.docx) | 개요, 하드웨어·강화학습 설계, 기능별 분담 20개, 일정, 평가 지표, 리스크 |
| [시나리오](양팔%20미로판%20공%20굴리기%20시나리오.docx) | 작업 환경, 기본 시나리오, 예외 상황과 대응, 확장 시나리오, 평가 방법 |
| [역할 분담](역할%20분담.md) | 팀원 A·B의 학습 방식과 강화학습 세부 기능 분담 |
| [`docs/maze_board.jpg`](maze_board.jpg) | **미로판 실물 사진** (실측 벽 길이, 내부 합계 116.3cm. 빨간 벽은 길이를 바꾼 벽, 노란 끝은 잘라낸 끝). 벽 이름(길이 라벨)의 기준이고, 벽 좌표는 아래 `maze_board_coords.png`의 간격 실측을 따릅니다. 판 크기(외벽 바깥 30.6 × 29.9cm)와 손잡이 위치·크기(왼쪽·오른쪽 변에 2개, 3.7×3.7cm, 높이 1cm)도 표시돼 있습니다(12.10 실측값으로 고침). 좌표축과 출구 지름은 사진에 없고 [`obs_spec.md`](obs_spec.md)를 따름 |
| [`docs/maze_board_coords.png`](maze_board_coords.png) | **미로판 간격 실측 사진** (12.10, 위에서 촬영). 손글씨는 벽 사이 빈 간격(cm)으로 `configs/mazes/real.yaml` 벽 좌표의 기준입니다. 그 위에 판 좌표계(원점·+X·+Y, 5cm 격자)와 `configs/mazes/real.yaml`의 벽 끝점·입구·출구 좌표(cm)를 겹쳐 그린 그림. 판 크기 손글씨는 실측값 30.0·29.3으로 고쳐 적었습니다 |
| [`docs/maze_drawing.png`](maze_drawing.png) | **미로판 실측 도면** (사진 없이 선으로, 1cm = 30px). 외벽·내벽(두께 0.3cm)·손잡이·입구·출구와 벽 사이 간격 실측값을 표시. 파란 치수는 실측 그대로, 빨간 치수는 모델에 넣은 값(괄호 안이 실측값). `scripts/real_maze_layout.py --drawing`으로 그림 |
| [`docs/maze_sim_top.png`](maze_sim_top.png) | MuJoCo 미로판 모델(`assets/mjcf/maze_board.xml` + `configs/mazes/real.yaml`)을 천장 카메라(`top`)로 렌더링한 그림. 주황 공이 입구, 회색 원이 출구, 좌우 사각형이 손잡이(왼쪽 `arm_l`, 오른쪽 `arm_r`) |
| [`docs/maze_sim_tilted.png`](maze_sim_tilted.png) | 같은 모델을 아래쪽(-Y)에서 비스듬히 본 그림. pitch +8°, roll +5°로 기울여 공이 +X, +Y 구석으로 굴러간 상태(obs_spec 1절 부호 확인) |
| [`docs/obs_spec.md`](obs_spec.md) | 관측·행동·미로 데이터 형식 명세 (관문 1에서 확정) |
| [`dashboard/README.md`](../dashboard/README.md) | 대시보드 사용법: 실물 로봇 시작 순서와 안전, 시뮬레이션 실행, 새 학습, 기록 보기 |
| [`CONVENTIONS.md`](../CONVENTIONS.md) · [`COMMIT_RULES.md`](../COMMIT_RULES.md) | 협업 컨벤션과 커밋 규칙 |

## 실행

> 코드가 들어오면 채웁니다. 아래는 계획된 명령 형태입니다.

```bash
# C++ 빌드 의존성 (pybind11은 apt가 아니라 venv에 설치된다)
sudo apt install -y cmake g++ libeigen3-dev libgtest-dev libopencv-dev libopencv-contrib-dev libyaml-cpp-dev

# Python 3.10 venv + 설치 (C++ 확장 twintilt_core, 개발 도구 포함). C++을 고치면 다시 실행
python3.10 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"            # PPO 학습은 ".[dev,sb3]", ONNX 내보내기는 ".[dev,export]"
python -m pytest -q tests

# ONNX 정책 실행(twintilt_policy)용 ONNX Runtime C++ 배포판. 없으면 이 라이브러리만 빼고 빌드한다
# (third_party/onnxruntime-*는 자동으로 찾는다. 다른 곳에 두면 cmake에 -DONNXRUNTIME_DIR=<경로>)
mkdir -p third_party && curl -sSL https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-linux-x64-1.23.2.tgz | tar xz -C third_party

# C++ 빌드·시험 (venv 활성화 상태에서)
cmake -S . -B build
cmake --build build -j
ctest --test-dir build

# 학습 (시드 0, 1, 2)
python scripts/train_ppo.py   --config configs/ppo.yaml   --seed 0
python scripts/train_mappo.py --config configs/mappo.yaml --seed 0
python scripts/train_mappo.py --curriculum --seed 0 --exp-id mappo-curriculum   # PPO도 --curriculum
tensorboard --logdir runs

# 평가 (100회 자동 측정) · 정책 내보내기
python scripts/evaluate.py --exp ppo-curriculum mappo-curriculum   # 1~4단계 × 100회, 시드 묶은 표 (--out 결과.json)
python scripts/export_onnx.py runs/ppo/env-v2/<실험ID>_s0   # best → checkpoints/best.onnx (--checkpoint last, --out 경로)
python scripts/evaluate.py --onnx runs/ppo/env-v2/<실험ID>_s0/checkpoints/best.onnx   # 내보낸 파일을 시뮬레이션에서 평가

# FR5 2대 ROS 2 드라이버 (선택: 상태 확인용. 실물 제어는 run_real·tilt_speed·plate_ctl이 Fairino C++ SDK로 직접 한다)
# ROS 2 Humble, 공유기 네트워크 192.168.57.x
sudo apt install -y ros-humble-hardware-interface
ros/setup_fr5_driver.sh                          # 처음 한 번: 공식 드라이버 받기 → patch → 빌드 (ros/ws/)
source ros/ws/install/setup.bash
ros2 launch twintilt_bringup fr5_dual.launch.py   # /robot1, /robot2 (IP는 configs/real.yaml)
ros2 topic echo --once /robot1/nonrt_state_data fairino_msgs/msg/RobotNonrtState

# 카메라 보정 (D435 컬러 848x480. 장치는 v4l2-ctl --list-devices로 확인, ROS 카메라 노드는 끄고 실행)
./build/core/apps/calib capture --device /dev/video4 --out recordings/charuco   # ChArUco 6x9, DICT_5X5
./build/core/apps/calib solve   --images recordings/charuco --out calib_d435.json
./build/core/apps/calib check   --device /dev/video4 --intrinsics calib_d435.json   # 판 자세·공 좌표 확인

# 실물 공 추적 시험: 판을 쥔 채 기울여 공을 굴리며 공 추적·카메라 기울기·IMU 기울기를 함께 기록 (카메라 설정은 configs/vision.yaml)
./build/core/apps/tilt_speed plan --profile pitch:3:5 --imu /dev/ttyACM0   # 움직이지 않음: IK·IMU 영점 높이 확인
./build/core/apps/tilt_speed go --profile pitch:3:5,roll:3:5 --ball --imu /dev/ttyACM0 --device /dev/video4 --out ball_rows.csv
python scripts/plot_ball_tilt.py ball_rows.csv   # 요약 출력과 ball_rows.png

# 실제 로봇 (비상정지 버튼 대기 필수)
./build/core/apps/run_real plan --policy <경로>.onnx   # 움직이지 않음: 정책·설정·IK 범위 확인
./build/core/apps/run_real go --policy <경로>.onnx --episodes 10   # 공이 출발점에서 멀면 다시 놓을지 묻고, 판 roll이 밀리면 경고한다

# 대시보드 (http://127.0.0.1:8080/). 자세한 사용법은 dashboard/README.md
#   라이브 트윈: 실물의 지금 상태를 보고, "실물 실행" 버튼으로 판 잡기 → 미로 풀기 → 내려놓기를 한다 (실제 로봇이 움직인다. 비상정지 버튼 대기 필수)
#   시뮬레이션: PPO·MAPPO 정책을 실행하고, 설정을 바꿔 새로 학습한다 (로봇을 움직이지 않음)
cd dashboard && npm ci && npm run dev

# 라이브 트윈: 두 팔의 지금 상태를 읽어 대시보드에 그대로 보여 준다 (로봇을 움직이지 않음. 저장소 루트에서 실행)
./build/core/apps/live_reader   # 로봇은 연결을 하나만 받는다: 켜져 있으면 plate_ctl·run_real이 멈추므로 먼저 끈다. plate_ctl과 run_real go는 같은 신호를 직접 보낸다
./build/core/apps/plate_ctl session   # 연결을 유지한 채 grip·move·release를 한 줄씩 입력한다. 명령 사이에도 라이브 트윈이 끊기지 않는다. 카메라 화면도 보내므로(live_camera를 함께 켠다) run_real을 켜기 전에 quit으로 끝낸다

# Python 시험
python -m pytest -q tests
```

## 일정과 관문

프로젝트 기간은 **2026.12.9 \~ 2026.12.31**입니다. 12.23까지 시뮬레이션을 끝내고 12.24부터 실제 로봇으로 넘어갑니다. 관문을 통과해야 다음 단계로 넘어가며, 관문마다 `dev` → `main` 릴리스와 태그를 붙입니다 ([`COMMIT_RULES.md`](../COMMIT_RULES.md) 4절).

| 기간 | 작업 |
| --- | --- |
| 12.9 \~ 12.12 | 공통 MuJoCo 환경 구축 |
| 12.11 \~ 12.18 | 미로판·손잡이 제작 (학습과 병행) |
| 12.13 \~ 12.20 | A: 단일 정책 PPO 학습 · B: MAPPO 학습 |
| 12.19 \~ 12.23 | 카메라 추적·IK 연동, 커리큘럼·랜덤화 튜닝 |
| 12.24 \~ 12.27 | 실제 로봇 이식·실험 |
| 12.28 \~ 12.31 | 비교 분석·데모 영상·발표 준비 |

| 관문 | 날짜 | 기준 | 태그 |
| --- | --- | --- | --- |
| 관문 1 | 12.16 (수) | 벽 없는 판에서 성공 | `v0.1.0` |
| 관문 2 | 12.23 (수) | 시뮬레이션 성공률 90% | `v0.2.0` |
| 관문 3 | 12.27 (일) | 실제 로봇 성공률 70% | `v0.3.0` |
| 최종 | 12.31 (목) | 제출본 | `v1.0.0` |

## 평가 지표

각 지표는 시드 3개, 에피소드 100회 평균으로 잽니다.

| 지표 | 정의 | 목표 |
| --- | --- | --- |
| 성공률 | 100회 중 출구 도달 비율 | 시뮬레이션 90%↑, 실제 70%↑ |
| 평균 도달 시간 | 성공한 에피소드의 평균 시간 | 30초 이하 |
| 학습 효율 | 성공률 80% 도달까지 학습 스텝 수 | 두 방식 비교 |
| 움직임 부드러움 | 스텝당 평균 기울기 변화량 | 두 방식 비교 |
| 강건성 | 마찰·질량 변경 시 성공률 하락 | 10%p 이하 |
| Sim2Real 격차 | 시뮬레이션과 실제 성공률 차이 | 20%p 이하 |

## 팀원 역할

두 사람 모두 보상 설계부터 학습·튜닝까지 강화학습 전 과정을 맡고, 학습 방식 단위로 나눕니다. 세부 기능 20개의 분담은 계획서의 기능별 분담표를 따릅니다.

| 작업 | 팀원 A (도희정) | 팀원 B (최치언) |
| --- | --- | --- |
| MuJoCo 환경 | 미로판·공 모델(판 기울기 가상 관절 포함), 미로 생성기, 단일 환경, 보상 함수 | FR5 두 팔 모델, 거리맵, 멀티 환경 |
| 하드웨어 | - | 미로판·손잡이 제작 |
| 강화학습 | 단일 정책 PPO, 커리큘럼 스케줄러 | MAPPO, 도메인 랜덤화, 학습 기록 |
| 개선 실험 | 보상 계수, 커리큘럼 단계 | critic 입력, 파라미터 공유 여부 |
| 실제 로봇 | 카메라 보정·공 추적, 정책 실행 노드, FR5 통신(드라이버 설치·연결) | IK 제어기, 안전 기능, FR5 통신(ServoJ 시험) |
| 평가·결과 | 자동 평가 스크립트, PPO 결과·데모 영상 | 비교 분석·그래프, MAPPO 결과 |

## 협업 규칙

- 브랜치는 `dev`에서 따서 작업하고, 커밋 메시지는 [`COMMIT_RULES.md`](../COMMIT_RULES.md)를 따릅니다. 커밋 메시지에 AI 도구 서명(`Co-Authored-By: Claude` 등)을 넣지 않습니다.
- 모든 PR은 상대의 검토를 받고 머지합니다. 환경(`sim`·`env`)을 바꾸면 `ENV_VERSION`을 올리고 두 사람이 함께 확인합니다.
- 사용 언어, 코드 스타일, 단위·좌표계, 실험 기록, 제외 대상 파일은 [`CONVENTIONS.md`](../CONVENTIONS.md)를 따릅니다.
