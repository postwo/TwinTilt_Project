# 협업 컨벤션 (Language · Naming · Code · Git 작업 흐름)

> 이 문서는 팀이 합의한 사용 언어·네이밍·구조·협업 규칙이다. 프로젝트 설계는 「양팔 미로판 공 굴리기 프로젝트 계획서」와 「양팔 미로판 공 굴리기 시나리오」(`docs/`)를 따르고, 이 문서는 그 설계를 코드와 리포에 옮길 때의 규칙을 정한다.
> 커밋 메시지·Git 규칙은 [`COMMIT_RULES.md`](./COMMIT_RULES.md)를 본다. 규칙을 바꾸려면 [`COMMIT_RULES.md`](./COMMIT_RULES.md) 6절 절차를 따른다.
> 리포: [`DTRos2/TwinTilt`](https://github.com/DTRos2/TwinTilt)
> 기간: **2026.12.9 ~ 2026.12.31** (관문 일정은 [`COMMIT_RULES.md`](./COMMIT_RULES.md) 4절)
> 개발 환경: **C++17 (주 언어)** · CMake · Python (학습 생태계) · MuJoCo · Gymnasium · PettingZoo · Stable-Baselines3 · OpenCV · FAIRINO FR5 SDK · ROS 2 Humble (FR5 상태 확인·표시용) · GitHub (버전은 `CMakeLists.txt`·`pyproject.toml`에 고정한다)

---

## 0. 항목 표기

| 표기 | 의미 |
|---|---|
| `[확정]` | 이미 리포에 반영돼 있거나 팀(또는 계획서)이 결정한 규칙 |
| `[제안]` | 아직 코드에 반영되지 않은 초안. 해당 부분 구현 착수 전에 합의해 `[확정]`으로 올린다 |

---

## 1. 사용 언어

### 1.1 원칙 [확정]

**프로젝트의 주 코드 언어는 C++이다. 다른 언어로 하는 것이 더 효율이 좋으면 그 언어로 한다.**

- 새 기능은 C++로 작성하는 것이 기본이다. C++ 이외의 언어를 쓰려면 아래 1.2절의 사유 중 하나에 해당해야 한다.
- 언어를 정하는 단위는 **기능(모듈)** 이다. 한 기능 안에서 언어를 섞지 않는다. 두 언어가 같은 계산을 써야 하면 C++로 한 번만 구현하고 Python 바인딩(`twintilt_core`, 1.4절)으로 불러 쓴다.
- 기능별 언어는 1.3절 표에 기록한다. 표에 없는 기능을 새로 만들거나 언어를 바꾸면 같은 PR에서 표를 고치고, PR 본문에 사유를 한 줄 적는다.

### 1.2 다른 언어를 쓸 수 있는 사유 [확정]

| 사유 | 설명 | 예 |
|---|---|---|
| 라이브러리 | 꼭 필요한 라이브러리가 그 언어로만 제공되거나, C++ 쪽이 공식 지원되지 않는다 | Stable-Baselines3, PettingZoo, Gymnasium |
| 개발 효율 | 성능이 중요하지 않은 학습·분석·일회성 도구에서, 같은 일을 훨씬 적은 코드와 시간으로 할 수 있다 | 학습 스크립트, 그래프 분석, URDF 변환 |
| 형식 | 언어가 아니라 데이터 형식으로 정해진 산출물이다 | MJCF(XML), 설정(YAML), 노트북 |

"익숙해서", "빨리 짜 보려고"만으로는 사유가 되지 않는다. 실시간 제어 루프(20Hz)에 들어가는 코드와 실제 로봇에 명령을 보내는 경로는 **예외 없이 C++** 로 한다.

### 1.3 기능별 언어 [제안]

계획서 기능별 분담표 20개 기능에 1.1·1.2절을 적용한 초안이다. 계획서 산출물 이름의 `.py`는 이 표의 언어에 맞춰 바뀐다 (예: `ik_controller.py` → `ik_controller.cpp`).

| 번호 | 기능 | 언어 | 위치 | 사유 (C++이 아닌 경우) |
|---|---|---|---|---|
| 1 | 미로판 모델 | MJCF | `assets/mjcf/maze_board.xml` | 형식 |
| 1 | 미로 모델 조립 (yaml → 벽 붙이기) | Python | `twintilt/sim/maze_model.py` | 개발 효율: 미로판 모델(`maze_board.xml`)에 yaml의 벽을 MuJoCo `MjSpec` Python API로 붙인다 |
| 1 | 실제 미로 좌표 계산·도면 | Python | `scripts/real_maze_layout.py` | 일회성 도구: 판을 다시 잴 때만 실측 간격 → `real.yaml` 벽 좌표와 도면을 만든다 |
| 2 | FR5 두 팔 모델 | MJCF (변환 도구는 Python) | `assets/mjcf/fr5_dual.xml` | 형식. 변환 도구는 일회성 |
| 3 | 미로 생성기 | Python | `twintilt/sim/maze_gen.py` | 개발 효율: 학습에서만 쓰고, MuJoCo `MjSpec` Python API로 벽을 만드는 편이 훨씬 짧다 |
| 4 | 거리맵 계산 | **C++** + 바인딩 | `core/src/sim/distance_map.cpp` | - (학습과 실제 루프가 같은 코드를 쓴다) |
| - | 관측 계산 | **C++** + 바인딩 | `core/src/obs/obs_builder.cpp` | - (학습과 실제 루프가 같은 코드를 쓴다, 7.3절) |
| 5 | 단일 에이전트 환경 | Python | `twintilt/envs/env_single.py` | 라이브러리: Gymnasium |
| 6 | 멀티에이전트 환경 | Python | `twintilt/envs/env_multi.py` | 라이브러리: PettingZoo |
| 7 | 보상 함수 | Python | `twintilt/envs/reward.py` | 개발 효율: 학습 전용, 환경 안에서 자주 바꾼다 |
| 8 | 단일 정책 학습 | Python | `scripts/train_ppo.py` | 라이브러리: Stable-Baselines3 |
| 9 | MAPPO 학습 | Python | `twintilt/rl/mappo/`, `scripts/train_mappo.py` | 라이브러리: PyTorch |
| 10 | 커리큘럼 스케줄러 | Python | `twintilt/rl/curriculum.py` | 학습 루프 안에서 동작 |
| 11 | 도메인 랜덤화 | Python | `twintilt/envs/randomize.py` | 학습 전용, 환경의 `MjModel` 값을 직접 바꾼다 |
| 12 | 학습 기록 | Python | `twintilt/rl/logger.py` | 라이브러리: TensorBoard |
| 13 | 카메라 보정 | **C++** | `core/src/vision/board_pose.cpp` (ArUco → 판 자세, B). 판 자세 → 투영은 `pinhole_board_projection.cpp` (A) | - |
| 14 | 공 추적 | **C++** | `core/src/vision/ball_tracker.cpp` | - (실시간 루프) |
| 15 | IK 제어기 | **C++** | `core/src/control/ik_controller.cpp` | - (실시간 루프) |
| 16 | FR5 통신 | **C++** (Fairino C++ SDK) | `core/apps/` (`run_real`, `tilt_speed`, `plate_ctl`) | - (SDK로 두 팔을 직접 제어한다: ServoJ 8 ms, 전송은 기본값 XML-RPC. 12.21 변경: 8 ms 주기를 놓친 비율이 SDK 0.04%, ROS 2 서비스 0.82%. 공식 ROS 2 드라이버(`ros/`)는 제어에 쓰지 않고 디지털 트윈 표시용으로만 검토한다) |
| 17 | 안전 기능 | **C++** | `core/src/control/safety.cpp` | - (실제 로봇 명령 경로) |
| 18 | 정책 실행 노드 | **C++** | `core/src/policy/onnx_policy.cpp` (`OnnxPolicy`, 라이브러리 `twintilt_policy`), `core/apps/run_real.cpp` | - (학습한 정책은 ONNX로 내보내 ONNX Runtime으로 추론. ENV_VERSION이 다르면 거부) |
| - | 정책 내보내기 | Python | `scripts/export_onnx.py`, `twintilt/rl/export.py` | 라이브러리: PyTorch·SB3 정책을 ONNX로 변환. 입력 obs (B, 11), 출력 action (B, 4) |
| 19 | 자동 평가 | Python | `scripts/evaluate.py` | 시뮬레이션 평가는 학습 환경(Python)을 그대로 쓴다 |
| 20 | 비교 분석 | Python (노트북) | `analysis/analysis.ipynb` | 개발 효율: pandas·matplotlib |
| - | 대시보드 | TypeScript·JavaScript (화면·서버), Python (MuJoCo 화면, 학습 실행) | `dashboard/`, `scripts/mujoco_bridge.py`, `scripts/train_job.py`, `scripts/sync_dashboard_history.py` | 라이브러리: 화면은 React. 개발 효율: 학습 환경과 학습 스크립트(Python)를 그대로 불러 쓴다. 실제 로봇은 C++ `plate_ctl`과 `run_real`을 띄워 시작·정지만 하고, 로봇 명령을 직접 보내지 않는다 |

### 1.4 C++ ↔ Python 연결 [제안]

- C++ 코드는 `core/`에 하나의 CMake 프로젝트로 두고, 학습 쪽에서 써야 하는 부분(거리맵, 관측 계산)만 pybind11로 묶어 Python 모듈 `twintilt_core`로 내보낸다.
- 바인딩 코드는 `core/bindings/`에만 둔다. C++ 본체 코드에 pybind11 헤더를 넣지 않는다.
- `pip install -e .`가 C++ 확장까지 빌드하도록 `pyproject.toml`의 빌드 백엔드를 scikit-build-core로 둔다.
- 학습한 정책은 Python에서 ONNX로 내보내고(`scripts/export_onnx.py`), 실제 로봇 쪽 C++(`run_real`)은 ONNX 파일만 읽는다. 실제 로봇 실행에 Python 런타임이 필요하지 않게 한다.
- 같은 입력에 대해 C++ 결과와 Python 쪽 결과가 같은지 확인하는 시험을 둔다 (거리맵, 관측 벡터, ONNX 정책 출력 vs PyTorch 정책 출력).

---

## 2. 최초 1회 설정 (clone 직후) [확정]

```bash
git clone git@github.com:DTRos2/TwinTilt.git
cd TwinTilt
git config user.name "<GitHub 아이디>"
git config user.email "<GitHub 계정에 등록된 이메일>"   # 등록 안 된 이메일이면 커밋이 계정과 연결되지 않는다
git checkout dev
```

- **Python은 3.10**으로 한다. Ubuntu 22.04의 시스템 Python이고, ROS 2 Humble(`rclpy`)이 이 버전으로만 동작한다. `pyproject.toml`의 `requires-python = "==3.10.*"`로 다른 버전 설치를 막는다. 3.10은 2026.10에 공식 지원이 끝나 라이브러리 새 버전이 3.10을 빼는 경우가 있으므로 라이브러리 버전 고정이 중요하다. (12.11 결정)
- C++ 빌드 의존성은 apt로 설치한다: `sudo apt install -y cmake g++ libeigen3-dev libgtest-dev libopencv-dev libopencv-contrib-dev libyaml-cpp-dev`. pybind11은 apt가 아니라 venv에 설치된 것을 쓴다(`.[dev]`, 버전 고정). `[제안]`
- C++ 빌드는 venv를 활성화한 뒤 리포 루트에서 `cmake -S . -B build && cmake --build build && ctest --test-dir build`로 한다. 빌드 폴더(`build/`)는 커밋하지 않는다. `[제안]`
- Python 가상환경은 각자 리포 루트에 `python3.10 -m venv .venv`로 만들고 `pip install -e ".[dev]"`로 설치한다 (C++ 확장 `twintilt_core`, 개발 도구 pytest·ruff·clang-format 포함). C++ 코드를 고치면 다시 실행해야 확장이 새로 빌드된다. `[제안]`
- FAIRINO SDK, ONNX Runtime처럼 리포에 넣지 않는 외부 라이브러리는 각자 설치하고, 경로는 CMake 변수(`-DFAIRINO_SDK_DIR=...`, `-DONNXRUNTIME_DIR=...`)로 넘긴다. `CMakeLists.txt`에 절대 경로를 쓰지 않는다. ONNX Runtime은 공식 C++ 배포판(지금 1.23.2, Python `onnxruntime`과 같은 버전)을 리포의 `third_party/`에 풀면 CMake가 자동으로 찾는다(`.gitignore`). `[제안]`
- 커밋 규칙 자동 검사(`git config core.hooksPath .githooks`)는 `.githooks/`가 리포에 추가되면 켠다. `[제안]`
- 컴파일러, MuJoCo, Stable-Baselines3, PyTorch 버전은 **두 사람이 동일하게** 맞춘다. 버전이 다르면 같은 시드로도 결과가 달라져 비교 실험이 성립하지 않는다.

---

## 3. 공통 표기 원칙 [확정]

C++과 Python 양쪽에서 **같은 대상은 같은 이름**을 쓰도록 표기를 맞춘다. 바인딩으로 넘어가도 이름이 바뀌지 않게 하기 위해서다.

| 대상 | 표기 | 예시 |
|---|---|---|
| 파일명 (C++·Python) | `snake_case` | `distance_map.cpp`, `distance_map.hpp`, `env_multi.py` |
| 클래스·구조체 (C++·Python) | `PascalCase` | `DistanceMap`, `BallTracker`, `Fr5Driver`, `MazeTiltEnv` |
| 함수·변수 (C++·Python) | `snake_case` | `next_waypoint_dir()`, `ball_pos_m` |
| C++ 멤버 변수 | `snake_case` + 끝에 `_` | `tilt_limit_rad_`, `driver_` |
| 상수 (C++ `constexpr`·Python) | `UPPER_SNAKE_CASE` | `MAX_TILT_DEG`, `CONTROL_HZ`, `ENV_VERSION` |
| C++ 네임스페이스 | 소문자 | `twintilt`, `twintilt::vision` |
| 설정 키(yaml) | `snake_case`, 단위 포함 | `max_tilt_deg`, `episode_timeout_sec` |
| MJCF 파일·body·joint 이름 | `snake_case` | `maze_board.xml`, `gimbal_pitch`, `ball` |
| 브랜치명 | 소문자·숫자·하이픈 | `feature/cce-distance-map` (4절 참고) |

**한글 금지**: 파일명, 클래스·함수·변수, 설정 키, 브랜치명, 커밋 제목(`type`/`scope`)에 한글을 쓰지 않는다. 한글은 주석, docstring, 문서에만 쓴다. (단, 커밋 `subject`는 한글 — [`COMMIT_RULES.md`](./COMMIT_RULES.md) 참고)

---

## 4. 브랜치 구조 [확정]

| 브랜치 | 역할 | 직접 커밋 |
|---|---|---|
| `main` | 관문(계획서 진행 일정 관문 1~3)을 통과한 배포본 | ❌ 금지 — `dev`에서 PR로만 머지 |
| `dev` | 팀 통합 브랜치, 매일 작업의 기준 (리포 기본 브랜치) | ❌ 금지 — PR로만 머지 |
| `feature/<이름>-<기능>` | 1인 1기능 작업 공간 | ✅ |
| `fix/`, `docs/`, `chore/`, `exp/` + `<이름>-<내용>` | 버그 수정·문서·설정·학습 실험 ([`COMMIT_RULES.md`](./COMMIT_RULES.md) 1절) | ✅ |

### 4.1 작업 브랜치 이름 규칙

```
<feature|fix|docs|chore|exp>/<이름>-<기능>
```

- 영문 소문자, 숫자, 하이픈(`-`)만 사용한다.
- `<이름>`은 GitHub 아이디를 쓴다.
- 이름만 쓰지 않고 **기능까지** 적는다. 한 사람이 여러 기능을 작업할 수 있기 때문이다.
- **두 사람이 함께 작업하는 브랜치**(공용 뼈대처럼 둘의 작업이 함께 올라가는 것)는 `<이름>-`을 빼고 `<접두어>/<기능>`으로 쓴다 (예: `feature/core`). 이런 브랜치는 push 전에 항상 pull하고 강제 push(`--force`)를 하지 않는다. (12.11 추가)
- 기능 이름은 가능하면 1.3절 표의 산출물 이름을 따른다 (`distance-map`, `env-multi`, `ik-controller`).

| ✅ 좋은 예 | ❌ 나쁜 예 |
|---|---|
| `feature/cce-distance-map` | `feature/cce` (기능 없음) |
| `feature/cce-mappo-central-critic` | `feature/CCE_MAPPO` (대문자·언더스코어) |
| `exp/cce-e05-critic-input` | `cce-test` (접두어 없음) |

---

## 5. 작업 흐름 [확정]

```bash
# 1. dev 최신화 후 브랜치 생성
git checkout dev
git pull origin dev
git checkout -b feature/cce-distance-map

# 2. 작업 · 짧게 끊어서 자주 커밋
git add <파일>
git commit -m "feat(sim): BFS 거리맵 계산 추가"

# 3. PR 올리기 전 dev 최신 변경 반영
git pull origin dev
#   (충돌 시 해결 → C++ 빌드·ctest·pytest 통과 확인 → 커밋)

# 4. 푸시 후 GitHub에서 dev 대상으로 PR 생성
git push -u origin feature/cce-distance-map
```

5. PR의 base가 **`dev`**인지 확인한다. (`main`으로 PR을 올리지 않는다)
6. 상대 1명이 검토·승인한 뒤 머지한다. ([`COMMIT_RULES.md`](./COMMIT_RULES.md) 3절)
7. 머지된 작업 브랜치는 삭제한다. 기록은 `dev` 히스토리에 남는다.

```bash
git checkout dev
git pull origin dev
git branch -d feature/cce-distance-map
```

### 5.1 dev → main 릴리스

- 관문의 확인 기준을 **실제로 통과한 것을 확인한 뒤** `dev` → `main` PR을 올린다. 관문 목록과 태그는 [`COMMIT_RULES.md`](./COMMIT_RULES.md) 4절을 따른다.
- 릴리스 시점에 태그를 단다: `git tag v0.1.0 && git push origin v0.1.0`
- 관문 확인에 쓴 정책 체크포인트와 ONNX 파일은 리포에 커밋하지 않고 해당 태그의 GitHub Release에 첨부한다. `[제안]`

### 5.2 학습 곡선 정기 검토

- 계획서는 "매주 한 번"이지만 기간이 23일(2026.12.9 ~ 12.31)로 줄었으므로 **2일마다** 두 정책의 학습 곡선을 같이 본다. 이때 각자의 최신 실험 ID와 `ENV_VERSION`을 함께 확인해 비교 조건이 같은지 본다.
- 환경이나 보상을 바꾸기로 하면 그 자리에서 담당자와 새 `ENV_VERSION`을 정하고, PR은 7.4절 규칙을 따른다.

---

## 6. 파일 관리 [확정]

### 6.1 커밋 대상과 제외 대상

| 구분 | 대상 | 이유 |
|---|---|---|
| 커밋 | C++·Python 소스, `CMakeLists.txt`, `pyproject.toml` | 빌드·실행 재현의 근거 |
| 커밋 | MJCF 모델(`assets/mjcf/`), 설정 파일(`configs/*.yaml`) | 학습·실행 재현의 근거 |
| 커밋 | 관측·행동 명세(`docs/obs_spec.md`), 실험·시험 문서 | 비교 조건과 수치의 근거 |
| 커밋 | 평가 결과 요약(JSON/CSV, 수 MB 이하), 비교 그래프 이미지 | 결과 재현의 근거 |
| 커밋 | 3D 프린팅 부품(STL·STEP), 마커 이미지(`hardware/`) | 시뮬레이션과 같은 치수를 유지 |
| 제외 | C++ 빌드 산출물(`build/`, `cmake-build-*/`, `CMakeCache.txt`, `CMakeFiles/`, `compile_commands.json`, `*.o`, `*.a`, `*.so`) | 빌드로 재생성된다 |
| 제외 | 외부 SDK(FAIRINO SDK, ONNX Runtime 바이너리) | 각자 설치하고 CMake 변수로 경로를 넘긴다 (2절) |
| 제외 | `.venv/`, `__pycache__/`, `*.pyc`, `*.egg-info/`, `dist/`, `_skbuild/` | 설치·빌드로 재생성된다 |
| 제외 | 학습 실행 폴더(`runs/`), TensorBoard 로그(`events.out.tfevents.*`), `wandb/` | 용량이 크고 PC마다 다르다 |
| 제외 | 체크포인트(`*.zip`(SB3), `*.pt`, `*.pth`, `*.ckpt`, `*.onnx`), VecNormalize 통계(`*.pkl`), `checkpoints/` | 용량이 크다. 관문·최종 정책은 Release에 첨부 |
| 제외 | 녹화 영상(`*.mp4`, `*.avi`, `*.mkv`), `recordings/` | 측면 웹캠·시뮬레이션 녹화. 용량이 크다. 공유 드라이브에 보관 |
| 제외 | 장비별 설정(`configs/local/`, `*.local.yaml`), 카메라 보정 결과(`calib_*.json`) | 카메라 위치·조명·PC마다 다시 잡는다. `calib` 도구로 만든다 |
| 제외 | FR5 ROS 2 드라이버 작업공간(`ros/ws/`) | `ros/setup_fr5_driver.sh`가 공식 드라이버를 받아 patch하고 빌드한다 |
| 제외 | `MUJOCO_LOG.TXT`, `.ipynb_checkpoints/` | 실행 중 생기는 로컬 산출물 |
| 제외 | `.vscode/`, `.idea/`, `.cache/`(clangd), `.env` | 개인 환경 설정·비밀정보 |

(위 표는 리포 루트 `.gitignore`와 동일하게 유지한다. 항목을 바꾸면 두 곳을 같이 고친다.)

- 노트북(`analysis/*.ipynb`)은 **출력을 지우고** 커밋한다. 그래프가 필요하면 이미지로 따로 저장해 커밋한다. 출력이 들어간 노트북은 diff를 읽을 수 없고 충돌이 잦다.

### 6.2 비밀정보와 장비 설정

| 항목 | 규칙 |
|---|---|
| FR5 IP·네트워크 | 두 FR5는 공유기 1대에 연결하고 IP를 `192.168.57.2`, `192.168.57.3`으로 나눈다(12.11 변경). 제어는 Fairino C++ SDK로 직접 한다(12.21 변경). ROS 2 드라이버를 띄울 때는 한 도메인에서 namespace(`/robot1`, `/robot2`)로 구분한다. IP와 namespace는 소스에 쓰지 않고 `configs/real.yaml`(장비별 값은 `configs/local/real.yaml`)에 둔다. 한 로봇은 한 PC에서만 제어한다. 평소 시험은 사람마다 다른 `ROS_DOMAIN_ID`를 쓰고, 실제 로봇을 함께 쓸 때만 맞춘다 |
| 카메라 장치 | 장치 번호(`/dev/video0`)를 하드코딩하지 않고 설정 파일이나 인자로 받는다 |
| 경로 | 모델·체크포인트·로그 출력 경로, 외부 SDK 경로는 인자·설정·CMake 변수로 받는다. 계정 경로(`/home/<이름>/...`)를 소스에 쓰지 않는다 |
| 새 설정 추가 시 | `configs/*.example.yaml`을 함께 갱신하고 README 실행 절차에 반영한다 |

---

## 7. 강화학습·로봇 규칙 [제안]

> 코드가 아직 없으므로 이 절은 전체 `[제안]`이다. 해당 모듈을 실제로 만들 때 이 규칙을 따르고, 필요하면 그 시점에 팀 합의로 고쳐 `[확정]`으로 올린다. 계획서에서 이미 정한 값은 `(계획서)`로 표시했다.

### 7.1 단위와 좌표계

| 대상 | 규칙 |
|---|---|
| 내부 계산 단위 | SI 단위(m, rad, s)로 계산한다. 계획서·설정에서 쓰는 deg·mm는 경계(설정 로드, 로그 출력)에서만 변환한다. C++·Python 모두 같다 |
| 이름에 단위 표기 | 단위가 있는 변수·설정 키는 접미로 단위를 붙인다: `_m`, `_mm`, `_rad`, `_deg`, `_sec`, `_hz`, `_mps` (예: `tilt_rad`, `max_tilt_deg`, `control_hz`) |
| 판 좌표계 | 원점은 판 중심, +X는 오른쪽 손잡이 방향, +Y는 판 위쪽 변 방향, +Z는 위 |
| 기울기 이름 | X축 기울기 = `pitch` (두 손잡이 높이 차), Y축 기울기 = `roll` (두 손목 같은 방향 회전) |
| 순서 | 2차원 값은 항상 `(x, y)` / `(pitch, roll)` 순서로 쓴다 |

### 7.2 에이전트와 팔 이름

| 대상 | 이름 | 비고 |
|---|---|---|
| 왼쪽 손잡이를 잡는 팔 | `arm_l` | PettingZoo 에이전트 이름, C++ 설정·로그, 설정 키에 공통으로 쓴다 |
| 오른쪽 손잡이를 잡는 팔 | `arm_r` | 〃 |

"팔1/팔2", "arm_x/arm_y" 같은 다른 이름을 코드에 섞어 쓰지 않는다. 팔은 두 축에 함께 관여하므로 축이 아니라 잡는 손잡이(왼쪽·오른쪽, 위에서 본 판 기준)로 이름 짓는다.

### 7.3 관측·행동 형식

- 관측 벡터의 순서와 단위는 `docs/obs_spec.md` 한 곳에만 정의한다. (계획서)
- 관측은 계획서 표 순서를 따른다: 공 위치(2) · 공 속도(2) · 판 기울기(2) · 판 각속도(2) · 다음 경유점 방향(2) · 출구까지 경로 거리(1) = 11차원.
- 행동은 팔마다 (손잡이 높이 변화, 손목 회전 변화) 2차원, 모두 [-1, 1]로 정규화하고 단일 정책은 4차원을 한꺼번에 낸다. 이 값이 축마다 한 스텝 최대 ±1° 기울기 변화로 바뀌며, 제어 주기 20Hz, 누적 기울기 ±15° 제한. (`docs/obs_spec.md` 4절)
- 관측 계산은 C++ `obs_builder`(1.3절) 하나로 구현하고, Python 학습 환경은 `twintilt_core` 바인딩으로, `run_real`은 직접 호출한다. 같은 계산을 두 언어로 따로 쓰지 않는다.

### 7.4 환경 버전 (`ENV_VERSION`)

계획서의 "기능 1~7을 고치면 두 사람의 학습 조건이 함께 바뀌므로, 고치기 전에 서로 확인하고 버전을 기록한다"를 코드로 옮긴 규칙이다.

- `twintilt/envs/__init__.py`에 정수 `ENV_VERSION`을 둔다.
- 다음을 바꾸면 `ENV_VERSION`을 1 올린다: MJCF 모델(치수·질량·마찰·관절), 미로 생성기, 거리맵, 관측 계산(C++ `obs_builder` 포함), 행동 범위, 보상 식·계수, 종료 조건.
- **도메인 랜덤화는 버전을 올리지 않는다.** 랜덤화는 기본이 꺼짐이고, 끈 상태의 관측·보상·종료가 도입 전과 비트 단위로 같다는 시험(`tests/test_randomize.py`의 `test_off_matches_saved_baseline`, 기준은 `tests/data/core_baseline.npz`)이 있으면 범위를 바꾸거나 항목을 추가·삭제해도 올리지 않는다. 그 시험이 깨지면 끈 환경이 바뀐 것이므로 위 규칙대로 올린다. 대신 켠 실행은 랜덤화 설정을 아래처럼 기록하고 켬/끔을 나눠 비교한다.
- 버전을 올리는 PR은 상대 승인 필수이고, 커밋 본문에 `ENV_VERSION: n → n+1`과 바뀐 내용을 적는다.
- 학습 실행 폴더, 체크포인트·ONNX 메타데이터에 `ENV_VERSION`을 기록한다. 랜덤화로 학습했으면 켠 설정(범위 포함)을 `config.yaml`의 `randomize`와 체크포인트 메타데이터의 `randomize`에도 기록한다 (끈 실행은 없거나 `null`). ONNX를 내보낼 때는 체크포인트의 값을 그대로 옮긴다. 이어 학습할 때 `randomize`가 다르면 거절한다.
- 비교는 `(ENV_VERSION, 랜덤화 켬/끔)`이 같은 결과끼리만 한다. 비교 도구(`compare_curriculum.py`)와 실행 히스토리(`update_run_history.py`의 `랜덤화` 열과 요약 표)가 이 둘로 묶는다. 버전이 다른 결과끼리는 비교 그래프에 함께 넣지 않는다. `run_real`은 ONNX의 `ENV_VERSION`이 현재 코드와 다르면 실행을 거부한다.

### 7.5 학습 실행 이름과 시드

| 대상 | 규칙 | 예시 |
|---|---|---|
| 실행 폴더 | `runs/<algo>/env-v<ENV_VERSION>/<실험ID>_s<seed>/` | `runs/mappo/env-v3/E-05_s1/` |
| `algo` | `ppo` 또는 `mappo` | |
| 시드 | 비교 실험은 시드 `0, 1, 2` 세 개 고정 (계획서: 시드 3개) | |
| 학습 스텝 | 비교 실험은 두 방식 동일 (계획서 예: 500만 스텝) | |
| 랜덤화를 켠 실행 | 실험 ID 끝에 `-dr`을 붙인다. 폴더는 같은 `env-v<ENV_VERSION>` 아래에 둔다 | `E-06-dr` |
| 설정 저장 | 실행 폴더에 그 실행에 쓴 설정 yaml 사본과 git 커밋 해시를 남긴다 | `config.yaml`, `git_rev.txt` |
| TensorBoard 태그 | `<영역>/<지표>` 형식, 두 방식이 같은 태그명을 쓴다 | `eval/success_rate`, `train/episode_reward` |

### 7.6 실제 로봇 안전

- 기울기 ±15° 제한, 끝점 속도 제한, 통신 시간 초과 시 정지는 C++ `safety` 모듈 한 곳에서 처리한다. 정책이나 IK 제어기 안에 제한을 따로 두지 않는다. (계획서 기능 17)
- `fr5_driver`의 명령 전송 함수는 `safety`를 통해서만 호출되게 만든다. 안전 기능을 거치지 않고 FR5에 명령을 보내는 코드 경로를 만들지 않는다.
- 실제 로봇에 명령을 보내는 코드는 Python으로 작성하지 않는다 (1.2절).
- 실제 로봇 실행은 항상 비상정지 버튼을 누를 수 있는 사람이 있을 때만 한다. (시나리오 예외 상황 표)

---

## 8. 리포 구조 [제안]

1.3절 기능별 언어 표를 기준으로 잡은 구조다. 첫 코드가 들어올 때 확정한다. 상세는 [`README.md`](./README.md) 참고.

| 경로 | 내용 | 언어 |
|---|---|---|
| `CMakeLists.txt` | 루트 CMake (C++ 라이브러리·실행 파일·바인딩·시험) | CMake |
| `core/include/twintilt/` | C++ 공개 헤더 (`sim/`, `obs/`, `vision/`, `control/`) | C++ |
| `core/src/` | C++ 구현: 거리맵, 관측 계산, 카메라 보정, 공 추적, IK, FR5 통신, 안전 기능 | C++ |
| `core/apps/` | C++ 실행 파일: `run_real`, `calib` | C++ |
| `core/bindings/` | pybind11 바인딩 → Python 모듈 `twintilt_core` | C++ |
| `core/tests/` | GoogleTest 단위 시험 | C++ |
| `twintilt/` | Python 패키지: `sim/`(미로 생성기), `envs/`(Gymnasium·PettingZoo 환경, 보상, 랜덤화), `rl/`(커리큘럼, 학습 기록, MAPPO) | Python |
| `scripts/` | Python 실행 진입점: `train_ppo.py`, `train_mappo.py`, `evaluate.py`, `export_onnx.py` | Python |
| `tests/` | pytest 시험 (바인딩 결과 일치 시험 포함) | Python |
| `dashboard/` | 대시보드: 화면(`src/`), 서버(`server/`), 시험(`tests/`) | TypeScript, JavaScript |
| `ros/` | ROS 2: FR5 드라이버 버전 고정(`fr5_driver.repos`, vcstool 형식)·설치 스크립트·patch(`setup_fr5_driver.sh`, `patches/`), 실행 패키지 `twintilt_bringup`(launch). 작업공간 `ros/ws/`는 git 제외 | Bash, Python(launch) |
| `assets/` | MuJoCo 모델(`mjcf/maze_board.xml`, `mjcf/fr5_dual.xml`, 메시) | MJCF |
| `configs/` | 학습·환경·랜덤화·실제 로봇 설정 | YAML |
| `analysis/` | 비교 분석 노트북, 그래프 | Python |
| `hardware/` | 손잡이(그리퍼 홈 포함) 3D 프린팅 부품, ArUco 마커 | CAD |
| `docs/` | 계획서, 시나리오, 관측 명세, 실험·시험 기록, 트러블슈팅 | - |

**최상위 신설 금지**: 새 산출물이 생기면 위 폴더 중 가장 맞는 폴더 하위에 넣는다. 최상위를 늘리면 이 표가 실제 리포와 어긋난다. (예외: `README.md`, `CONVENTIONS.md`, `COMMIT_RULES.md`, `CMakeLists.txt`, `pyproject.toml`, `.gitignore`, `.clang-format` 같은 루트 파일)

---

## 9. 코드 스타일 [제안]

### 9.1 C++

- 표준은 C++17, 빌드는 CMake로 한다. 컴파일 경고는 `-Wall -Wextra`로 켜고 경고 없이 빌드되게 한다.
- 포맷은 루트 `.clang-format`(Google 스타일 기반, 들여쓰기 2칸)으로 `clang-format`을 돌린다. 버전마다 결과가 달라 `pyproject.toml`의 dev 의존성으로 버전을 고정한다(`.venv/bin/clang-format`).
- 줄 길이 제한은 두지 않는다 (12.20 변경, 이전 100자). clang-format은 줄을 자르거나 합치지 않으므로 줄바꿈은 읽기 좋게 직접 정한다.
  - 문장 하나, 식 하나는 되도록 한 줄에 쓴다. 너무 길면 기계적으로 자르지 말고 표현을 줄이거나 지역 변수로 나눈다.
  - 주석은 문장 단위로 줄을 바꾼다. 문장 중간에서 자르지 않는다.
  - 원소가 많은 중괄호 목록은 한 줄에 하나씩 쓰고 마지막 원소 뒤에 쉼표를 붙인다 (clang-format이 한 줄로 합치지 않는다).
- 헤더는 `.hpp`, 구현은 `.cpp`. 헤더 가드는 `#pragma once`.
- 모든 코드는 `twintilt` 네임스페이스 안에 둔다. 헤더에 `using namespace`를 쓰지 않는다.
- `new`/`delete`를 직접 쓰지 않고 `std::unique_ptr`·`std::shared_ptr`·값 타입을 쓴다.
- 벡터·행렬 계산은 Eigen을 쓴다 (IK, 호모그래피, 칼만 필터).
- 실시간 루프(20Hz) 안에서는 메모리 할당과 예외 던지기를 피하고, 실패는 반환값(상태 코드 또는 `std::optional`)으로 알린다. 루프 밖(초기화, 설정 로드)에서는 예외를 써도 된다.
- 공개 함수에는 단위가 드러나는 이름과 짧은 주석(한글 가능)을 단다.

### 9.2 Python

- `ruff format`으로 포맷하고 `ruff check`를 통과시킨다. 설정은 `pyproject.toml`에 둔다.
- 공개 함수·클래스에는 타입 힌트를 단다. 배열 인자는 docstring에 shape과 단위를 적는다 (예: `ball_pos_m: (2,) 판 좌표계 공 위치`).
- 난수는 `numpy.random.Generator`를 인자로 받아 쓴다. 전역 `np.random.seed()`에 기대지 않는다. 시드 재현이 비교 실험의 전제다.
- `twintilt/` 패키지는 스크립트에서 `import`만 되고 실행 코드를 갖지 않는다. 실행 진입점은 `scripts/`에 둔다.

### 9.3 공통

- 하이퍼파라미터·보상 계수·임계값·안전 한계를 코드에 하드코딩하지 않고 `configs/` yaml로 뺀다. 코드 안 기본값은 yaml 기본값과 같게 둔다.
- 같은 계산을 C++과 Python에 따로 구현하지 않는다 (1.1절).

---

## 10. 기록 규칙 [제안]

### 10.1 시험·실험 ID 체계

| 접두 | 대상 | 예시 |
|---|---|---|
| `S-` + 두 자리 | 시나리오 시험 (「시나리오」 문서). `S-01` 기본, `S-02` 새 미로, `S-03` 외란, `S-04` 다른 공, `S-05` 두 정책 비교 시연 | `S-01` |
| `T-` + 두 자리 | 단위 시험 (공 추적 오차, IK 정확도, 통신 지연, 안전 기능 동작, C++·Python 결과 일치 등) | `T-03` |
| `E-` + 두 자리 | 학습 실험 (보상 계수, 커리큘럼 단계, critic 입력, 파라미터 공유, 랜덤화 범위 등) | `E-05` |

- 한 번 부여한 번호는 재사용하지 않는다.
- 시험·실험 문서와 측정 원본은 파일명을 ID로 시작한다. 예: `docs/tests/S-01_basic.md` + `docs/tests/data/S-01_result.json`, `docs/experiments/E-05_critic_input.md`.
- 실험 문서에는 목적, 바꾼 변수, 고정한 조건(`ENV_VERSION`, 스텝 수, 시드), 결과, 결론을 적는다.
- 문서·데이터·실행 폴더·커밋 scope([`COMMIT_RULES.md`](./COMMIT_RULES.md) 2절)가 같은 ID로 묶여야 수치의 출처를 되짚을 수 있다.
- 시나리오 시험은 100회 시도, 평가 지표는 시드 3개 × 에피소드 100회 평균으로 잰다. (계획서)

### 10.2 트러블슈팅 기록

- 이슈는 `docs/troubleshooting/<영역>.md`에 영역별로 나눠 기록한다. 영역은 `SIM · ENV · RL · VISION · CONTROL · HW · BUILD · INFRA`로 고정한다.
- 이슈 ID는 `TS-<영역>-` + 두 자리 일련번호로 붙이고, 종결되어도 번호를 재사용하지 않는다. 예: `TS-VISION-01`.
- 심각도는 `BLOCKER / MAJOR / MINOR`, 상태는 `OPEN / INVESTIGATING / RESOLVED / WORKAROUND / WONTFIX`로만 쓴다.
- 종결하려면 원인란에 "확인됨" 또는 "미확인"을 명시하고, 무엇을 관측해 해결로 판단했는지 적는다. "정상 동작 확인"만으로는 종결하지 않는다.
- `BLOCKER`/`MAJOR`가 미해결로 남아 있으면 관문 확인을 진행하지 않는다. 진행해야 한다면 사유를 시험 기록에 남긴다.

### 10.3 README 규칙

- 위치: 리포 루트 `README.md`가 전체 안내를 맡는다. 최상위 폴더(8절)마다 실행 방법이 다르면 그 폴더에 README를 하나 둘 수 있다 (예: `core/README.md`, `hardware/README.md`).
- 필수 내용 (루트): 프로젝트 소개, 시나리오 흐름, 사용 언어, 리포 구조, 장비 구성, 빌드·설치·학습·평가·실제 로봇 실행 방법, 관측·행동 형식 링크, 시험 결과, 알려진 문제, 팀원 역할.
- 갱신 시점: 관문마다 갱신한다. 실행 절차가 바뀌는 변경은 같은 PR에서 README도 함께 고친다.

---

## 11. 체크리스트

작업 시작 전, 커밋 전에 한 번씩 확인한다.

- [ ] `main` / `dev`에 직접 커밋·푸시하지 않았는가?
- [ ] `dev`에서 작업 브랜치(`feature/fix/docs/chore/exp` + `<이름>-<내용>`)를 새로 따서 작업했는가?
- [ ] PR의 base가 `dev`인가? 상대 검토를 요청했는가?
- [ ] 새 기능을 C++로 작성했는가? 다른 언어라면 1.2절 사유에 해당하고, 1.3절 표와 PR 본문에 사유를 적었는가?
- [ ] 같은 계산을 C++과 Python에 따로 구현하지 않았는가?
- [ ] 파일명·변수·설정 키·브랜치명에 한글이나 대문자를 쓰지 않았는가?
- [ ] 단위가 있는 이름에 단위 접미(`_deg`, `_m`, `_sec` …)를 붙였는가?
- [ ] 팔 이름을 `arm_l` / `arm_r`로만 썼는가?
- [ ] 경로·IP·하이퍼파라미터·임계값을 하드코딩하지 않고 설정·CMake 변수로 뺐는가?
- [ ] (sim·env) 학습 조건이 바뀌는 변경이면 `ENV_VERSION`을 올리고 상대와 확인했는가?
- [ ] (관측·행동) `docs/obs_spec.md`와 `obs_builder`가 같은 형식인가?
- [ ] `build/`, `runs/`, 체크포인트(`*.zip`, `*.pt`, `*.onnx`), TensorBoard 로그, 녹화 영상, `.venv/`가 커밋에 섞이지 않았는가?
- [ ] 노트북 출력을 지우고 커밋했는가?
- [ ] C++이 경고 없이 빌드되고 `ctest`, `python -m pytest -q tests`가 통과하는가? `clang-format`·`ruff`를 돌렸는가?
- [ ] (실제 로봇) 안전 기능(`safety`)을 거치는 경로로만 명령을 보내는가?
- [ ] 작업을 짧게 끊어서 커밋했는가?
- [ ] PR 올리기 전 `git pull origin dev`로 최신 변경을 받아왔는가?
