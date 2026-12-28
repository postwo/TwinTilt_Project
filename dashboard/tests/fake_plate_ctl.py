#!/usr/bin/env python3
"""시험용 가짜 plate_ctl session. 로봇에 연결하지 않고 같은 명령을 받아 같은 글자를 쓴다.

높이와 그리퍼 상태는 FAKE_STATE 파일에 남겨 다음 실행이 이어받는다. FAKE_FAIL로 준 명령은 실패한다.
"""

import json
import os
import sys
import time
from pathlib import Path

STEP = float(os.environ.get("FAKE_STEP_SEC", "0.05"))
STATE = Path(os.environ["FAKE_STATE"])
SEAT = {"arm_l": -25.04, "arm_r": -16.89}
state = {"lift": 0.0, "held": False, "home": [], "calls": []}
if STATE.exists():
    state = json.loads(STATE.read_text())


def say(text):
    print(text, flush=True)


def run(words):
    mode = words[0]
    options = dict(zip(words[1::2], words[2::2], strict=True))
    state["calls"].append(" ".join(words))
    time.sleep(STEP)
    if mode == os.environ.get("FAKE_FAIL"):
        say("오류: 가짜 고장")
        return 2
    if mode == "status":
        for arm, seat in SEAT.items():
            say(
                f"{arm} 10.0.0.1 tool 1 TCP [1.00 -2.00 {seat + state['lift']:.2f}] 그리퍼 활성 1"
            )
    elif mode == "start":
        if state["held"]:
            say("오류: 판을 쥐고 있습니다")
            return 2
        assert options["--go"] == "1"
    elif mode == "grip":
        state["held"] = True
    elif mode == "move":
        dz = float(options["--dz-mm"])
        if not state["held"] or not 0.5 <= abs(dz) <= 40:
            return 2
        state["lift"] += dz
        say("중단 사유: None | 늦은 주기 0")
    elif mode == "release":
        if abs(state["lift"]) > 1:
            say("열지 않습니다: 높이가 받침 높이에서 떨어져 있습니다")
            return 2
        state["held"] = False
    return 0


time.sleep(STEP)
say("연결됨. 명령: status, start, grip, move, release, quit")
for line in sys.stdin:
    if line.strip() == "quit":
        break
    code = run(line.split())
    STATE.write_text(json.dumps(state))
    say(f"[{line.split()[0]} 종료 코드 {code}]")
say("연결을 끊습니다")
