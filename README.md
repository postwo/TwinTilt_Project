<div align="center">

# TwinTilt · 양팔 협동 강화학습 미로판 로봇

</div>

**프로젝트 기간 · 2026년 12월 9일 ~ 2026년 12월 31일** (2명)

> **두 로봇팔이 미로판을 함께 들고 기울여, 공을 출구까지 굴려 보냅니다.**

FAIRINO FR5 매니퓰레이터 2대가 미로판의 왼쪽 · 오른쪽 손잡이를 하나씩 잡고, 함께 움직여 X축과 Y축 기울기를 만듭니다. 제어 정책은 MuJoCo 시뮬레이션에서 학습한 뒤 추가 학습 없이 실제 로봇에서 실행하며(Sim2Real), **단일 정책(PPO)** 과 **멀티에이전트 협동 정책(MAPPO)** 을 같은 조건에서 비교합니다.

<table>
<thead>
<tr><th align="center">PPO · 단일 정책</th><th align="center">MAPPO · 멀티에이전트</th></tr>
</thead>
<tbody><tr><td align="center"><a href="https://youtu.be/iGNdJm7RfVk"><img src="https://img.youtube.com/vi/iGNdJm7RfVk/maxresdefault.jpg" alt="PPO 실물 시연 영상" width="100%" /></a></td><td align="center"><a href="https://youtu.be/vB1hF7dSvxk"><img src="https://img.youtube.com/vi/vB1hF7dSvxk/maxresdefault.jpg" alt="MAPPO 실물 시연 영상" width="100%" /></a></td></tr></tbody>
<tbody><tr><td align="center"><a href="https://youtu.be/iGNdJm7RfVk">▶ PPO 시연 영상</a></td><td align="center"><a href="https://youtu.be/vB1hF7dSvxk">▶ MAPPO 시연 영상</a></td></tr></tbody>
</table>

<table>
<thead>
<tr><th align="center">미로판 실물</th><th align="center">MuJoCo 모델</th><th align="center">학습한 정책 (관문 1)</th></tr>
</thead>
<tbody><tr><td align="center"><img src="docs/maze_board.jpg" alt="미로판 실물" width="100%" /></td><td align="center"><img src="docs/maze_sim_tilted.png" alt="기울인 MuJoCo 미로판" width="100%" /></td><td align="center"><img src="analysis/figures/gate1_episode.gif" alt="시뮬레이션 주행" width="100%" /></td></tr></tbody>
</table>

---

<details>
<summary><strong>프로젝트 목차</strong></summary>

- [1. 프로젝트 개요](#1-프로젝트-개요)
- [2. 팀 구성 및 역할](#2-팀-구성-및-역할)
- [3. 운영 시나리오](#3-운영-시나리오)
- [4. 목표와 평가 지표](#4-목표와-평가-지표)
- [5. 시스템 아키텍처](#5-시스템-아키텍처)
- [6. 하드웨어 구성](#6-하드웨어-구성)
- [7. 강화학습 설계](#7-강화학습-설계)
- [8. 핵심 기술과 문제 해결](#8-핵심-기술과-문제-해결)
- [9. 관제 대시보드](#9-관제-대시보드)
- [10. 측정 결과](#10-측정-결과)
- [11. 현재 한계와 확장 목표](#11-현재-한계와-확장-목표)
- [12. 타임라인](#12-타임라인)
- [13. 소스 구성](#13-소스-구성)
- [14. 프로젝트 기술 스택](#14-프로젝트-기술-스택)
- [15. 설치와 실행](#15-설치와-실행)
- [16. 문서](#16-문서)

</details>

## 1. 프로젝트 개요

### 기획 배경

크거나 긴 물체는 팔 하나로 다루기 어렵고, 두 팔이 하나의 물체를 함께 잡으면 한쪽의 움직임이 곧바로 다른 쪽에 영향을 줍니다. TwinTilt는 이 협동 제어 문제를 **미로판 위의 공 굴리기**로 좁혀, 결과가 성공과 실패로 분명하게 드러나도록 만든 프로젝트입니다.

### 문제 정의

- **한 팔로는 풀 수 없다** : 판의 두 축 기울기를 두 팔이 나누어 만들어야 합니다.
- **하나의 단단한 판을 함께 잡는다** : 두 팔의 움직임이 어긋나면 손목에 힘이 걸립니다.
- **공은 직접 잡을 수 없다** : 판의 기울기로만 움직이며, 벽에 부딪히고 미끄러집니다.
- **시뮬레이션과 실물이 다르다** : 마찰, 관측 지연, 카메라 노이즈, 그리퍼 안의 판 밀림이 있습니다.

### 개발 목표

- **시뮬레이션 학습** : 성공률 90% 이상
- **실물 이식** : 추가 학습 없이 성공률 70% 이상
- **방식 비교** : 같은 환경 · 관측 · 보상에서 PPO와 MAPPO 비교
- **공용 코드** : 관측 계산은 학습과 실물이 같은 C++ 코드를 사용

### 운영 환경

<table>
<thead>
<tr><th align="left">항목</th><th align="left">내용</th></tr>
</thead>
<tbody><tr><td>작업 공간</td><td>FR5 2대가 마주 보고 미로판을 드는 실내 작업 셀, 천장 뎁스 카메라</td></tr></tbody>
<tbody><tr><td>과제</td><td>공을 출발 칸에 놓으면 60초 안에 출구 구멍(Ø42mm)에 넣기</td></tr></tbody>
<tbody><tr><td>제어 주기</td><td>정책 20Hz (50ms), 로봇 명령 125Hz (8ms)</td></tr></tbody>
<tbody><tr><td>안전</td><td>기울기 최대 ±15° 제한 (실물 실행 기본값 ±10°), 관절 토크 감시, 비상정지 버튼 대기</td></tr></tbody>
</table>

## 2. 팀 구성 및 역할

두 사람 모두 보상 설계부터 학습 · 튜닝까지 강화학습 전 과정을 맡고, 학습 방식 단위로 나눴습니다.

<table>
<thead>
<tr><th align="center">담당자</th><th align="center">담당 파트</th><th align="left">주요 기여</th></tr>
</thead>
<tbody><tr><td align="center"><a href="https://github.com/postwo">최치언</a></td><td align="center">MAPPO · 제어 ·<br>하드웨어</td><td align="left">• <strong>강화학습</strong> : MAPPO, 멀티 환경, 도메인 랜덤화, 학습 기록<br>• <strong>제어</strong> : FR5 두 팔 모델, 거리맵, IK 제어기, 안전 기능<br>• <strong>하드웨어</strong> : 미로판 · 손잡이 제작, 카메라의 판 자세 인식<br>• <strong>평가</strong> : PPO · MAPPO 비교 분석</td></tr></tbody>
<tbody><tr><td align="center"><a href="https://github.com/dev-learning1">도희정</a></td><td align="center">PPO · 인식 ·<br>실행</td><td align="left">• <strong>강화학습</strong> : 단일 정책 PPO, 단일 환경, 보상 함수, 커리큘럼<br>• <strong>시뮬레이션</strong> : 미로판 모델, 미로 생성기, 관측 계산<br>• <strong>인식 · 실행</strong> : 공 추적, ONNX 정책 실행(<code>run_real</code>), FR5 드라이버<br>• <strong>평가</strong> : 자동 평가 스크립트</td></tr></tbody>
</table>

## 3. 운영 시나리오

<table>
<thead>
<tr><th align="left">단계</th><th align="left">내용</th></tr>
</thead>
<tbody><tr><td>1. 준비</td><td>두 팔이 시작 자세로 이동해 손잡이를 잡고, 판을 들어 수평을 맞춘다.</td></tr></tbody>
<tbody><tr><td>2. 공 배치</td><td>사람이 공을 출발 칸에 놓고 시작 신호를 준다.</td></tr></tbody>
<tbody><tr><td>3. 인식</td><td>천장 카메라가 공을 추적한다. ArUco 마커 4개로 판 좌표를 구하고 칼만 필터로 위치 · 속도를 추정한다.</td></tr></tbody>
<tbody><tr><td>4. 판단</td><td>정책이 공 상태, 판 기울기, 출구까지의 경로 거리를 보고 두 팔의 움직임을 정한다.</td></tr></tbody>
<tbody><tr><td>5. 실행</td><td>IK 제어기가 손잡이 높이와 손목 각도로 바꿔 두 팔을 동시에 움직인다.</td></tr></tbody>
<tbody><tr><td>6. 종료</td><td>출구에 들어가면 성공, 60초가 지나면 실패로 기록한다.</td></tr></tbody>
<tbody><tr><td>7. 복귀</td><td>판을 수평으로 되돌리고 결과를 저장한 뒤 다음 시도를 준비한다.</td></tr></tbody>
</table>

**이상 상황** : 공을 0.5초 이상 놓치면 판을 수평으로 되돌리고, 로봇 오류 · 파지 풀림 · 센서 끊김 · 토크 한계 초과 시에는 두 팔을 그 자리에서 정지합니다.

## 4. 목표와 평가 지표

<table>
<thead>
<tr><th align="left">지표</th><th align="left">정의</th><th align="left">목표</th></tr>
</thead>
<tbody><tr><td>성공률</td><td>100회 중 출구 도달 비율</td><td>시뮬레이션 90% 이상, 실물 70% 이상</td></tr></tbody>
<tbody><tr><td>평균 도달 시간</td><td>성공한 시도의 평균</td><td>30초 이하</td></tr></tbody>
<tbody><tr><td>학습 효율</td><td>성공률 80%까지의 학습 스텝 수</td><td>두 방식 비교</td></tr></tbody>
<tbody><tr><td>움직임 부드러움</td><td>스텝당 평균 기울기 변화량</td><td>두 방식 비교</td></tr></tbody>
<tbody><tr><td>강건성</td><td>마찰 · 질량 변경 시 성공률 하락</td><td>10%p 이하</td></tr></tbody>
<tbody><tr><td>Sim2Real 격차</td><td>시뮬레이션과 실물 성공률 차이</td><td>20%p 이하</td></tr></tbody>
</table>

## 5. 시스템 아키텍처

<p align="center">
  <img src="docs/images/architecture.svg" alt="학습과 실물 실행의 시스템 아키텍처" width="100%" />
</p>

학습한 정책은 ONNX로 내보내고, 실물 쪽 C++ 실행 파일 `run_real`이 ONNX Runtime으로 추론합니다. 거리맵, 관측 계산, 행동 변환은 학습과 실물이 **같은 C++ 코드**를 씁니다. `run_real` 자체에는 Python이 필요하지 않고, 대시보드의 MuJoCo 화면에만 Python을 씁니다.

### 제어 주기

정책은 20Hz로 목표 기울기를 정하고, 로봇 명령은 125Hz로 보냅니다. 두 주기는 `run_real` 안에서 함께 돌아갑니다.

```mermaid
sequenceDiagram
    participant C as 카메라
    participant I as IMU
    participant R as run_real
    participant P as 정책 (ONNX)
    participant A as FR5 두 대
    loop 50ms마다 (20Hz)
        C->>R: 공 위치
        I->>R: 판 기울기
        R->>P: 관측 11차원
        P-->>R: 행동 4개 (-1 ~ 1)
        R->>R: 목표 기울기 갱신
    end
    loop 8ms마다 (125Hz)
        A-->>R: 관절 상태 · 토크
        R->>R: 안전 확인 · IK
        R->>A: ServoJ 명령
    end
```

## 6. 하드웨어 구성

<table>
<thead>
<tr><th align="left">구분</th><th align="left">구성</th></tr>
</thead>
<tbody><tr><td>매니퓰레이터</td><td>FAIRINO FR5 2대</td></tr></tbody>
<tbody><tr><td>그리퍼</td><td>DH-Robotics PGEA-100-40-O 2개</td></tr></tbody>
<tbody><tr><td>카메라</td><td>Intel RealSense D435 (천장, 공 추적), 측면 웹캠 (녹화)</td></tr></tbody>
<tbody><tr><td>미로판</td><td>좌우 손잡이 2개 (3.7×3.7cm, 높이 1cm), ArUco 마커 4개</td></tr></tbody>
<tbody><tr><td>센서</td><td>OpenCR 보드 IMU (판 아래, 기울기 측정)</td></tr></tbody>
<tbody><tr><td>공</td><td>탁구공 (지름 40mm, 2.7g)</td></tr></tbody>
<tbody><tr><td>PC</td><td>GPU PC</td></tr></tbody>
</table>

## 7. 강화학습 설계

두 방식은 **같은 환경, 같은 관측, 같은 보상**을 쓰고, 정책을 나누는 방법과 critic 입력이 다릅니다.

<table>
<thead>
<tr><th align="left">항목</th><th align="left">단일 정책 PPO</th><th align="left">MAPPO</th></tr>
</thead>
<tbody><tr><td>정책 수</td><td>1개</td><td>팔마다 1개 (<code>arm_l</code>, <code>arm_r</code>)</td></tr></tbody>
<tbody><tr><td>행동</td><td>4차원 (두 팔의 손잡이 높이 · 손목 회전 변화량)</td><td>팔마다 2차원</td></tr></tbody>
<tbody><tr><td>critic</td><td>정책과 같은 관측</td><td>관측 11차원에 두 팔의 직전 행동 4차원을 더한 중앙 critic</td></tr></tbody>
<tbody><tr><td>도구</td><td>Stable-Baselines3</td><td>PettingZoo + 직접 구현</td></tr></tbody>
</table>

- **관측 (11차원)** : 공 위치 · 속도, 판 기울기 · 각속도, 다음 경유점 방향, 출구까지의 최단 경로 거리(거리맵) ([`docs/obs_spec.md`](docs/obs_spec.md))
- **보상** : 경로 거리 감소량 − 시간 감점 − 기울기 변화 감점, 성공 +100, 시간 초과 −10
- **커리큘럼** : 벽 없는 판 → L자 경로 → 실제 미로 → 무작위 미로
- **도메인 랜덤화** : 공 질량 ±20%, 마찰 0.5\~1.5배, 관측 지연 0\~50ms, 카메라 노이즈 ±2mm, 판 응답 지연 0\~100ms

## 8. 핵심 기술과 문제 해결

<table>
<thead>
<tr><th align="left">문제</th><th align="left">원인</th><th align="left">해결</th></tr>
</thead>
<tbody><tr><td>MAPPO 4단계 성공률이 학습 시드에 따라 52\~97%로 갈림</td><td>일부 시드의 학습이 4단계에서 멈춤</td><td>엔트로피 계수 0.0 → 0.005. 시드 6개 평균 75.3% → 98.0% (시뮬레이션)</td></tr></tbody>
<tbody><tr><td>일부 설정에서 정책이 판을 거의 움직이지 않고 4단계 0%</td><td>행동이 [-1, 1]을 벗어나 잘림 (두 팔이 상쇄한 것으로 추정)</td><td>MAPPO 손실에 범위 초과 감점 추가</td></tr></tbody>
<tbody><tr><td>best 체크포인트의 성공률이 실제보다 높게 보임</td><td>적은 평가 횟수에서 최댓값을 고름</td><td>선택 평가를 50회로 늘리고, 선택용과 보고용 미로를 분리</td></tr></tbody>
<tbody><tr><td>실물 시험을 반복하면 판이 roll 방향으로 밀림</td><td>공을 꺼낼 때 판을 누르는 힘</td><td>판을 누르지 않고, 정한 횟수마다 다시 잡기 (우회)</td></tr></tbody>
<tbody><tr><td>IMU 영점이 판을 든 높이에 따라 바뀜</td><td>원인 일부 미확인</td><td>판을 20mm 이상 든 상태에서만 영점을 잡도록 코드로 강제 (우회)</td></tr></tbody>
<tbody><tr><td>IMU로는 판의 중력 기준 수평을 알 수 없음</td><td>센서가 판에 약 2° 기울어 붙어 있음</td><td>수평계를 180° 돌려 두 번 재서 보정값 결정</td></tr></tbody>
</table>

전체 기록 : [`docs/troubleshooting/`](docs/troubleshooting)

## 9. 관제 대시보드

React · TypeScript 화면과 Node 서버로 만들었습니다.

<table>
<thead>
<tr><th align="left">화면</th><th align="left">내용</th></tr>
</thead>
<tbody><tr><td>라이브 트윈</td><td>실물의 두 팔 · 판 · 공 상태를 MuJoCo로 표시하고, 실물 실행을 시작</td></tr></tbody>
<tbody><tr><td>시뮬레이션</td><td>PPO · MAPPO 정책 실행, 설정을 바꿔 새로 학습</td></tr></tbody>
<tbody><tr><td>실물 기록</td><td><code>run_real</code>이 남긴 기록을 다시 재생</td></tr></tbody>
<tbody><tr><td>학습 기록</td><td>TensorBoard 기록 조회</td></tr></tbody>
</table>

> 화면의 **정지 버튼은 비상정지가 아닙니다.** 자세한 사용법은 [`dashboard/README.md`](dashboard/README.md)를 보세요.

## 10. 측정 결과

### 실물 (추가 학습 없음, 정책마다 100회)

<table>
<thead>
<tr><th align="left">지표</th><th align="center">PPO (시드 1)</th><th align="center">MAPPO (시드 0)</th></tr>
</thead>
<tbody><tr><td>성공</td><td align="center"><strong>100/100</strong></td><td align="center"><strong>100/100</strong></td></tr></tbody>
<tbody><tr><td>도달 시간 평균</td><td align="center">10.93초</td><td align="center">10.46초</td></tr></tbody>
<tbody><tr><td>목표 기울기 변화량</td><td align="center">7.11 °/s</td><td align="center">5.76 °/s</td></tr></tbody>
</table>

<p align="center"><img src="analysis/figures/gate3_real.png" alt="실물 100회 결과" width="100%" /></p>

### 시뮬레이션 (시드 6개 평균, 랜덤화 켬, 행동 크기 1.0)

<table>
<thead>
<tr><th align="left">미로</th><th align="center">PPO</th><th align="center">MAPPO</th></tr>
</thead>
<tbody><tr><td>실제 미로</td><td align="center">100%</td><td align="center">100%</td></tr></tbody>
<tbody><tr><td>처음 보는 무작위 미로</td><td align="center">97.0%</td><td align="center">96.0%</td></tr></tbody>
</table>

### 추가 검증

- **다른 출발점 (재학습 없음, 실물)** : 두 지점에서 80회 중 79회 성공 (손이나 도구가 공에 닿은 묶음은 빼고 다시 시험)
- **PID 경로 추종 제어기 (실물, 원래 입구)** : 20회 중 19회 성공, 성공 평균 13.9초

<p align="center"><img src="analysis/figures/extra_start_trajectories.png" alt="다른 출발점의 실물 공 이동 경로" width="100%" /></p>

### 읽을 때 주의할 점

- 실물 100회 시험은 미로 하나, 출발 위치 하나에서 정책마다 시드 하나로 했습니다. 알고리즘 일반의 비교가 아닙니다.
- 위 시뮬레이션 값은 행동 크기 1.0 기준입니다. 실물과 같은 0.45에서는 처음 보는 미로 성공률이 PPO 75.0%, MAPPO 71.5%였습니다.
- 두 방식의 감점 계수는 같지만 MAPPO에는 실제로 약 2배의 감점이 적용됐습니다. 따라서 판 움직임의 차이를 학습 방식의 효과로만 볼 수 없습니다.
- 실물 시험에서 그리퍼 안의 판 밀림(roll)은 PPO 묶음에서 더 빨랐습니다.
- PID 제어기도 이 과제를 풀 수 있었습니다. 실물에서 강화학습 정책이 앞선 점은 도달 시간(3.0\~3.4초 단축)과 성공 횟수입니다.

자세한 조건 : [관문 3 실물 시험](docs/tests/gate3.md) · [추가 검증](docs/tests/extra_verification.md) · [비교 분석 노트북](analysis/analysis.ipynb)

## 11. 현재 한계와 확장 목표

<table>
<thead>
<tr><th align="left">현재 한계</th><th align="left">다음 목표</th></tr>
</thead>
<tbody><tr><td>실물 시험이 미로 하나에 한정됨</td><td>다른 미로판에서 시험</td></tr></tbody>
<tbody><tr><td>실물은 정책마다 시드 하나</td><td>여러 시드의 실물 비교</td></tr></tbody>
<tbody><tr><td>그리퍼 안에서 판이 밀림</td><td>손잡이 마찰 패드 등 구조 대책</td></tr></tbody>
<tbody><tr><td>수평 보정값은 장비마다 다시 재야 함</td><td>보정 절차 자동화</td></tr></tbody>
<tbody><tr><td>로봇 통신 지연이 간헐적으로 발생</td><td>원인 확인</td></tr></tbody>
</table>

## 12. 타임라인

```mermaid
gantt
    dateFormat YYYY-MM-DD
    axisFormat %m.%d
    section 시뮬레이션
    공통 MuJoCo 환경          :2026-12-09, 2026-12-13
    PPO · MAPPO 학습          :2026-12-13, 2026-12-21
    커리큘럼 · 랜덤화 튜닝     :2026-12-19, 2026-12-24
    section 실물
    미로판 · 손잡이 제작       :2026-12-11, 2026-12-19
    실제 로봇 이식 · 실험      :2026-12-24, 2026-12-28
    section 마무리
    비교 분석 · 데모 · 발표    :2026-12-28, 2027-01-01
```

<table>
<thead>
<tr><th align="left">관문</th><th align="left">기준</th><th align="left">릴리즈</th></tr>
</thead>
<tbody><tr><td>관문 1</td><td>벽 없는 판에서 성공</td><td><a href="https://github.com/postwo/TwinTilt_Project/releases/tag/v0.1.0">v0.1.0</a></td></tr></tbody>
<tbody><tr><td>관문 2</td><td>시뮬레이션 성공률 90%</td><td><a href="https://github.com/postwo/TwinTilt_Project/releases/tag/v0.2.0">v0.2.0</a></td></tr></tbody>
<tbody><tr><td>관문 3</td><td>실물 성공률 70%</td><td><a href="https://github.com/postwo/TwinTilt_Project/releases/tag/v0.3.0">v0.3.0</a></td></tr></tbody>
<tbody><tr><td>최종</td><td>제출본 (12.31 예정)</td><td>v1.0.0 예정</td></tr></tbody>
</table>

## 13. 소스 구성

```
TwinTilt/
├── core/          # C++: 거리맵, 관측, 인식, IK · 안전, 실행 파일(run_real, calib, plate_ctl)
├── twintilt/      # Python: 환경, 보상, 랜덤화, PPO · MAPPO
├── scripts/       # 학습, 평가, ONNX 내보내기, 그래프
├── configs/       # 학습 · 환경 · 실물 설정 (yaml)
├── assets/        # MuJoCo 모델 (MJCF)
├── dashboard/     # React · TypeScript 화면, Node 서버
├── ros/           # FR5 ROS 2 드라이버 설치 · launch (상태 확인용)
├── firmware/      # OpenCR IMU 펌웨어
├── hardware/      # ArUco 마커
├── analysis/      # 비교 분석 노트북, 그래프
├── tests/         # pytest
└── docs/          # 계획서, 명세, 실험 · 시험 기록, 트러블슈팅
```

## 14. 프로젝트 기술 스택

### Robot & Hardware

<p>
  <img alt="FAIRINO FR5" src="https://img.shields.io/badge/FAIRINO%20FR5-0085CA?style=for-the-badge" />
  <img alt="Fairino C++ SDK" src="https://img.shields.io/badge/Fairino%20C%2B%2B%20SDK-555555?style=for-the-badge" />
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white" />
  <img alt="RealSense D435" src="https://img.shields.io/badge/RealSense%20D435-0071C5?style=for-the-badge&logo=intel&logoColor=white" />
  <img alt="OpenCR" src="https://img.shields.io/badge/OpenCR%20IMU-555555?style=for-the-badge" />
</p>

### Reinforcement Learning & Simulation

<p>
  <img alt="MuJoCo" src="https://img.shields.io/badge/MuJoCo-000000?style=for-the-badge" />
  <img alt="Gymnasium" src="https://img.shields.io/badge/Gymnasium-0081A5?style=for-the-badge" />
  <img alt="PettingZoo" src="https://img.shields.io/badge/PettingZoo-555555?style=for-the-badge" />
  <img alt="Stable-Baselines3" src="https://img.shields.io/badge/Stable--Baselines3-4B8BBE?style=for-the-badge" />
  <img alt="PyTorch" src="https://img.shields.io/badge/PyTorch-EE4C2C?style=for-the-badge&logo=pytorch&logoColor=white" />
  <img alt="ONNX Runtime" src="https://img.shields.io/badge/ONNX%20Runtime-005CED?style=for-the-badge&logo=onnx&logoColor=white" />
</p>

### Application

<p>
  <img alt="C++17" src="https://img.shields.io/badge/C%2B%2B17-00599C?style=for-the-badge&logo=cplusplus&logoColor=white" />
  <img alt="Python 3.10" src="https://img.shields.io/badge/Python%203.10-3776AB?style=for-the-badge&logo=python&logoColor=white" />
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV%20·%20ArUco-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white" />
  <img alt="React" src="https://img.shields.io/badge/React-20232A?style=for-the-badge&logo=react&logoColor=61DAFB" />
  <img alt="TypeScript" src="https://img.shields.io/badge/TypeScript-3178C6?style=for-the-badge&logo=typescript&logoColor=white" />
  <img alt="Node.js" src="https://img.shields.io/badge/Node.js-5FA04E?style=for-the-badge&logo=nodedotjs&logoColor=white" />
</p>

## 15. 설치와 실행

```bash
# C++ 빌드 의존성
sudo apt install -y cmake g++ libeigen3-dev libgtest-dev libopencv-dev libopencv-contrib-dev libyaml-cpp-dev

# Python 3.10 venv + 설치 (C++ 확장 포함)
python3.10 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev,sb3,export]"   # sb3: PPO 학습, export: ONNX 내보내기

# ONNX Runtime C++ 배포판
mkdir -p third_party && curl -sSL https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-linux-x64-1.23.2.tgz | tar xz -C third_party

# 빌드와 시험
cmake -S . -B build && cmake --build build -j
ctest --test-dir build
python -m pytest -q tests

# 학습 · 평가
python scripts/train_ppo.py   --curriculum --randomize --seed 0 --exp-id ppo-curriculum
python scripts/train_mappo.py --curriculum --randomize --seed 0 --exp-id mappo-curriculum
python scripts/evaluate.py --exp ppo-curriculum mappo-curriculum

# 대시보드 (http://127.0.0.1:8080/)
cd dashboard && npm ci && npm run dev
```

### 실물 실행

> ⚠️ 실제 로봇이 움직입니다. **비상정지 버튼을 반드시 대기**하세요.

`run_real`과 `plate_ctl`은 Fairino C++ SDK가 있어야 빌드됩니다. SDK는 저장소에 없으므로 따로 받아 경로를 지정합니다.

```bash
cmake -S . -B build -DFAIRINO_SDK_DIR=<SDK 폴더> && cmake --build build -j

# 1. 판 잡고 50mm 들기 (두 팔은 초기 자세, 판은 받침 위. move는 한 번에 40mm까지라 두 번 나눔)
./build/core/apps/plate_ctl grip
./build/core/apps/plate_ctl move --dz-mm 25
./build/core/apps/plate_ctl move --dz-mm 25

# 2. 움직이지 않고 정책 · 설정 · IK 확인
./build/core/apps/run_real plan --policy <경로>.onnx

# 3. 실행 (관문 3 조건. 수평 보정값은 장비마다 다시 재야 합니다)
./build/core/apps/run_real go --policy <경로>.onnx --episodes 10 \
    --action-scale 0.45 --level-pitch-deg 1.2 --level-roll-deg 1.6

# 4. 판 내려놓기
./build/core/apps/plate_ctl move --dz-mm -25
./build/core/apps/plate_ctl move --dz-mm -25
./build/core/apps/plate_ctl release
```

학습한 정책 파일은 [릴리즈](https://github.com/postwo/TwinTilt_Project/releases)에 있습니다. 카메라 보정, ROS 2 드라이버 등 나머지 명령은 [이전 README](docs/README.md#실행)를 보세요.

## 16. 문서

<table>
<thead>
<tr><th align="left">문서</th><th align="left">내용</th></tr>
</thead>
<tbody><tr><td><a href="docs/README.md">이전 README</a></td><td>개발 중에 쓰던 README</td></tr></tbody>
<tbody><tr><td><a href="docs/obs_spec.md">관측 명세</a></td><td>좌표계, 관측 · 행동 · 미로 데이터 형식</td></tr></tbody>
<tbody><tr><td><a href="docs/experiments">실험 기록</a></td><td>커리큘럼, 도메인 랜덤화, 환경 v3 실험</td></tr></tbody>
<tbody><tr><td><a href="docs/tests">시험 기록</a></td><td>관문 1\~3, 추가 검증</td></tr></tbody>
<tbody><tr><td><a href="docs/troubleshooting">트러블슈팅</a></td><td>문제, 원인, 해결 기록</td></tr></tbody>
<tbody><tr><td><a href="CONVENTIONS.md">협업 컨벤션</a> · <a href="COMMIT_RULES.md">커밋 규칙</a></td><td>코드 · 커밋 · 브랜치 규칙</td></tr></tbody>
</table>
