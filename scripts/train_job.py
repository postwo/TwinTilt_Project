"""대시보드의 "새 학습" 패널이 부르는 학습 실행 관리 (dashboard/server/trainApi.js).

    python scripts/train_job.py status
    echo '{"algo": "ppo", "name": "test", "scope": "1"}' | python scripts/train_job.py start
    python scripts/train_job.py stop
    python scripts/train_job.py resume

결과를 JSON 한 줄로 쓴다. 실패하면 {"error": 까닭}을 쓰고 1로 끝난다.

- 학습은 scripts/train_ppo.py, train_mappo.py가 한다. 여기서는 설정 파일을 만들고 띄우고 멈추기만 한다.
  대시보드를 꺼도 학습은 계속된다
- configs/는 고치지 않는다. 바꾼 설정과 로그는 runs/dashboard/<실험ID>_s<seed>/에 둔다.
  실제로 쓴 설정 전체는 다른 실행과 같이 그 실행 폴더의 config.yaml에 남는다
- 실험 ID는 항상 dash-로 시작한다. 설정을 바꾼 실행이 비교 실험의 시드로 섞이지 않게 한다
- 한 번에 하나만 돌린다. 터미널에서 띄운 학습이나 로봇 프로그램이 돌고 있을 때도 시작하지 않는다

status는 화면이 몇 초마다 부르므로 무거운 모듈(torch, mujoco)을 불러오지 않는다.
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import yaml

from twintilt.envs import ENV_VERSION

REPO = Path(__file__).resolve().parents[1]
RUNS = REPO / "runs"
CONFIGS = REPO / "configs"
LAST_CHECKPOINT = {"ppo": "last.zip", "mappo": "last.pt"}
SCOPES = ("curriculum", "1", "2", "3")
# 화면에서 바꿀 수 있는 학습 설정. 보상 계수는 reward.yaml의 모든 키다
ALGO_KEYS = ("lr", "ent_coef", "action_bound_coef")
STEPS_RANGE = (10_000, 10_000_000)
NAME = re.compile(r"[a-z0-9][a-z0-9-]{0,39}")
TRAIN_SCRIPTS = ("train_ppo.py", "train_mappo.py")
ROBOT_PROGRAMS = ("run_real", "plate_ctl", "tilt_speed")
PROGRESS = re.compile(
    r"^step\s+(\d+)\s+(\d+) step/s\s+train 성공률 (\S+)", re.MULTILINE
)
STOP_WAIT_SEC = 10.0
# 업데이트는 1~2초마다 한 줄을 쓴다. 이보다 오래 조용하면 평가하는 중이다
EVAL_SILENCE_SEC = 10.0


class JobError(Exception):
    """사용자에게 그대로 보여 줄 실패."""


def _yaml(name: str) -> dict[str, Any]:
    return yaml.safe_load((CONFIGS / name).read_text(encoding="utf-8"))


def defaults() -> dict[str, Any]:
    """화면의 처음 값 = configs/의 지금 값."""
    algos = {algo: _yaml(f"{algo}.yaml") for algo in LAST_CHECKPOINT}
    return {
        "algos": {
            algo: {key: float(raw[key]) for key in ALGO_KEYS}
            for algo, raw in algos.items()
        },
        "totalSteps": {algo: int(raw["total_steps"]) for algo, raw in algos.items()},
        "reward": {key: float(value) for key, value in _yaml("reward.yaml").items()},
    }


# ── 요청 확인 ──────────────────────────────────────────────────


def _integer(data: dict[str, Any], key: str, low: int, high: int) -> int:
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise JobError(f"{key}는 정수여야 합니다")
    if not low <= value <= high:
        raise JobError(f"{key}는 {low:,}~{high:,}이어야 합니다")
    return value


def _numbers(data: Any, base: dict[str, float], label: str) -> dict[str, float]:
    """base에 있는 키만 받아 덮어쓴다."""
    if not isinstance(data, dict) or set(data) - set(base):
        raise JobError(f"{label}에 모르는 항목이 있습니다")
    for key, value in data.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise JobError(f"{key}는 숫자여야 합니다")
        if not math.isfinite(value) or value < 0:
            raise JobError(f"{key}는 0 이상이어야 합니다")
    return {**base, **{key: float(value) for key, value in data.items()}}


def parse_request(data: Any) -> dict[str, Any]:
    """화면이 보낸 값을 확인하고, 빠진 값은 configs/의 값으로 채운다.

    Raises:
        JobError: 값이 잘못되었을 때.
    """
    if not isinstance(data, dict):
        raise JobError("요청 형식이 잘못되었습니다")
    base = defaults()
    algo = data.get("algo")
    if algo not in LAST_CHECKPOINT:
        raise JobError("algo는 ppo 또는 mappo여야 합니다")
    name = data.get("name")
    if not isinstance(name, str) or not NAME.fullmatch(name):
        raise JobError("이름은 영문 소문자, 숫자, 하이픈으로 40자까지 쓸 수 있습니다")
    if name.endswith("-dr"):
        raise JobError("이름 끝의 -dr은 랜덤화를 켜면 자동으로 붙습니다. 빼고 적으세요")
    scope = data.get("scope", "curriculum")
    if scope not in SCOPES:
        raise JobError(f"학습 범위는 {', '.join(SCOPES)} 중 하나여야 합니다")
    randomize = data.get("randomize", True)
    if not isinstance(randomize, bool):
        raise JobError("randomize는 true/false여야 합니다")
    steps = {"totalSteps": base["totalSteps"][algo], "seed": 0, **data}
    settings = _numbers(data.get("settings", {}), base["algos"][algo], "학습 설정")
    if settings["lr"] == 0:
        raise JobError("lr은 0보다 커야 합니다")
    return {
        "algo": algo,
        "expId": f"dash-{name}{'-dr' if randomize else ''}",
        "seed": _integer(steps, "seed", 0, 9999),
        "totalSteps": _integer(steps, "totalSteps", *STEPS_RANGE),
        "scope": scope,
        "randomize": randomize,
        "settings": settings,
        "reward": _numbers(data.get("reward", {}), base["reward"], "보상 계수"),
    }


def changed_settings(request: dict[str, Any]) -> list[str]:
    """configs/와 다르게 준 학습 설정과 보상 계수."""
    base = defaults()
    pairs = [
        *((key, base["algos"][request["algo"]][key], value) for key, value in request["settings"].items()),
        *((f"reward.{key}", base["reward"][key], value) for key, value in request["reward"].items()),
    ]  # fmt: skip
    return [f"{key} {old:g} → {new:g}" for key, old, new in pairs if old != new]


# ── 프로세스 ───────────────────────────────────────────────────


def _command_line(pid: int | str) -> list[str]:
    """실행 중이 아니면 빈 목록."""
    try:
        raw = Path(f"/proc/{pid}/cmdline").read_bytes()
    except OSError:
        return []
    return raw.decode(errors="replace").split("\0")[:-1]


def busy_program() -> str | None:
    """같이 돌리면 안 되는 프로그램의 이름. 없으면 None."""
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        command = _command_line(entry.name)
        if command and Path(command[0]).name in ROBOT_PROGRAMS:
            return Path(command[0]).name
        # 파이썬이 실행하는 스크립트만 본다 (편집기나 grep의 인자는 아니다)
        if len(command) > 1 and Path(command[0]).name.startswith("python"):
            script = Path(command[1]).name
            if script in TRAIN_SCRIPTS:
                return script
    return None


def _alive(job: dict[str, Any]) -> bool:
    """번호가 다른 프로세스에 다시 쓰였을 수 있어 실험 ID까지 본다."""
    command = _command_line(job["pid"])
    return job["request"]["expId"] in command


# ── 작업 ───────────────────────────────────────────────────────


def _job_file() -> Path:
    return RUNS / "dashboard" / "job.json"


def _read_job() -> dict[str, Any] | None:
    try:
        return json.loads(_job_file().read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None


def _write_job(job: dict[str, Any]) -> None:
    temp = _job_file().with_suffix(".tmp")
    temp.write_text(json.dumps(job, ensure_ascii=False), encoding="utf-8")
    temp.replace(_job_file())


@contextlib.contextmanager
def _locked() -> Iterator[None]:
    """시작 버튼을 두 번 눌러도 하나만 뜨게 한다."""
    folder = _job_file().parent
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def _run_name(request: dict[str, Any]) -> str:
    return f"{request['expId']}_s{request['seed']}"


def _run_id(request: dict[str, Any]) -> str:
    return f"{request['algo']}/env-v{ENV_VERSION}/{_run_name(request)}"


def _work_dir(request: dict[str, Any]) -> Path:
    return RUNS / "dashboard" / f"{request['algo']}-{_run_name(request)}"


def train_command(request: dict[str, Any], resume: bool = False) -> list[str]:
    work = _work_dir(request)
    command = [
        sys.executable,
        str(REPO / "scripts" / f"train_{request['algo']}.py"),
        *("--config", str(work / "algo.yaml")),
        *("--reward", str(work / "reward.yaml")),
        *("--exp-id", request["expId"]),
        *("--seed", str(request["seed"])),
        *("--total-steps", str(request["totalSteps"])),
        *("--root", str(RUNS)),
    ]
    if request["scope"] == "curriculum":
        command.append("--curriculum")
    else:
        command += ["--stage", request["scope"]]
    if request["randomize"]:
        command.append("--randomize")
    if resume:
        command.append("--resume")
    return command


def _launch(request: dict[str, Any], resume: bool) -> None:
    if busy := busy_program():
        raise JobError(f"{busy}이(가) 실행 중입니다. 끝난 뒤에 시작하세요")
    with (_work_dir(request) / "train.log").open("ab" if resume else "wb") as log:
        # 새 세션으로 띄워 대시보드가 꺼져도 학습은 남는다
        process = subprocess.Popen(
            train_command(request, resume),
            cwd=REPO,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    _write_job({"pid": process.pid, "request": request, "startedAt": time.time(), "stopped": False})  # fmt: skip


def start(data: Any) -> None:
    request = parse_request(data)
    with _locked():
        if (RUNS / _run_id(request)).exists() or _work_dir(request).exists():
            raise JobError(f"{_run_id(request)}이(가) 이미 있습니다. 이름이나 시드를 바꾸세요")  # fmt: skip
        if busy := busy_program():
            raise JobError(f"{busy}이(가) 실행 중입니다. 끝난 뒤에 시작하세요")
        work = _work_dir(request)
        work.mkdir(parents=True)
        algo = {**_yaml(f"{request['algo']}.yaml"), **request["settings"]}
        for name, content in (("algo", algo), ("reward", request["reward"])):
            text = yaml.safe_dump(content, sort_keys=False)
            (work / f"{name}.yaml").write_text(text, encoding="utf-8")
        _launch(request, resume=False)


def resume() -> None:
    with _locked():
        job = _read_job()
        if job is None or not _describe(job)["resumable"]:
            raise JobError("이어서 할 학습이 없습니다")
        _launch(job["request"], resume=True)


def stop() -> None:
    with _locked():
        job = _read_job()
        if job is None or not _alive(job):
            raise JobError("실행 중인 학습이 없습니다")
        _write_job({**job, "stopped": True})
        # 업데이트마다 last를 임시 파일로 바꿔 쓰므로 어느 때 멈춰도 이어서 할 수 있다
        os.kill(job["pid"], signal.SIGINT)
        if not _wait_exit(job, STOP_WAIT_SEC):
            os.killpg(job["pid"], signal.SIGTERM)
            if not _wait_exit(job, 3.0):
                raise JobError("학습이 아직 끝나지 않았습니다. 잠시 뒤 다시 누르세요")


def _wait_exit(job: dict[str, Any], seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while _alive(job):
        if time.monotonic() > deadline:
            return False
        time.sleep(0.1)
    return True


def _describe(job: dict[str, Any]) -> dict[str, Any]:
    request = job["request"]
    log = _work_dir(request) / "train.log"
    text = log.read_text(encoding="utf-8", errors="replace") if log.is_file() else ""
    lines = PROGRESS.findall(text)
    step, speed, success = lines[-1] if lines else (0, 0, "nan")
    step, speed, success = int(step), int(speed), float(success)
    if _alive(job):
        status = "run"
    elif step >= request["totalSteps"]:
        status = "done"
    else:
        status = "stop" if job["stopped"] else "fail"
    last = RUNS / _run_id(request) / "checkpoints" / LAST_CHECKPOINT[request["algo"]]
    tail = text.strip().splitlines()
    left = max(request["totalSteps"] - step, 0)
    evaluating = bool(
        status == "run"
        and step
        and time.time() - log.stat().st_mtime > EVAL_SILENCE_SEC
    )
    return {
        "run": _run_id(request),
        "status": status,
        "step": step,
        "totalSteps": request["totalSteps"],
        "success": None if math.isnan(success) else success,
        "evaluating": evaluating,
        "leftSec": left / speed if status == "run" and speed else None,
        "changed": changed_settings(request),
        "resumable": status in ("stop", "fail") and last.is_file(),
        "error": tail[-1] if status == "fail" and tail else None,
    }


def status() -> dict[str, Any]:
    job = _read_job()
    return {"defaults": defaults(), "job": None if job is None else _describe(job)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("action", choices=("status", "start", "stop", "resume"))
    action = parser.parse_args().action
    try:
        if action == "start":
            start(json.load(sys.stdin))
        elif action == "stop":
            stop()
        elif action == "resume":
            resume()
        print(json.dumps(status(), ensure_ascii=False, allow_nan=False))
    except (JobError, OSError, ValueError) as error:
        print(json.dumps({"error": str(error)}, ensure_ascii=False))
        raise SystemExit(1) from error


if __name__ == "__main__":
    main()
