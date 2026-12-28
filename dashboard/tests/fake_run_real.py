#!/usr/bin/env python3
"""시험용 가짜 run_real. 로봇에 연결하지 않고 같은 글자를 쓰고 같은 키를 받는다.

출발점 확인은 첫 Enter에서 한 번 "멀다"고 답한다. FAKE_STEP_SEC로 단계마다 걸리는 시간을 정한다.
"""

import os
import signal
import sys
import time

STEP = float(os.environ.get("FAKE_STEP_SEC", "0.15"))
episodes = int(sys.argv[sys.argv.index("--episodes") + 1])
interrupted = False


def on_sigint(*_):
    global interrupted
    interrupted = True


def say(text, end="\n"):
    print(text, end=end, flush=True)


say(f"인자 {' '.join(sys.argv[1:])}")
time.sleep(STEP)  # 이때 SIGINT를 받으면 진짜처럼 바로 죽는다
if os.environ.get("FAKE_FAIL") == "run_real":
    say("오류: 토크 한계 초과")
    sys.exit(1)
signal.signal(signal.SIGINT, on_sigint)
far = True
for episode in range(1, episodes + 1):
    if interrupted:
        break
    say(
        f"\n[에피소드 {episode}/{episodes}] 공을 출발점(120.8, 110.0 mm)에 놓고 Enter (끝내려면 q): ",
        end="",
    )
    line = sys.stdin.readline()
    if line and line != "q\n" and not interrupted and far:
        far = False
        time.sleep(STEP)
        say(
            "공 (0.0, 0.0) mm, 출발점에서 163.4 mm\n공이 출발점에서 30 mm 넘게 떨어져 있습니다"
        )
        say(
            "출발점에 다시 놓고 Enter, 그대로 시작하려면 g + Enter, 끝내려면 q: ",
            end="",
        )
        line = sys.stdin.readline()
    if not line or line == "q\n" or interrupted:
        break
    end = time.monotonic() + 3 * STEP
    while time.monotonic() < end and not interrupted:
        time.sleep(0.01)
    say(
        f"에피소드 {episode}: {'interrupted' if interrupted else 'success'} (8.1초, 정책 160스텝)"
    )
say("명령 0° 자세로 되돌림")
time.sleep(STEP)
say("\n결과: 성공 1 / 1 (100%) | 기록 captures/run_real/x/episodes.csv")
