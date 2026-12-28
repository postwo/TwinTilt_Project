"""대시보드에서 띄우는 학습 (scripts/train_job.py)."""

from __future__ import annotations

import importlib.util
import signal
import sys
import time

import pytest
import yaml

from twintilt.envs.reward import load_reward_config
from twintilt.rl.mappo.config import load_mappo_config
from twintilt.rl.ppo.config import load_ppo_config
from twintilt.sim.maze_model import REPO_ROOT

_spec = importlib.util.spec_from_file_location(
    "train_job", REPO_ROOT / "scripts" / "train_job.py"
)
jobs = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(jobs)

# 진행 줄을 쓰고 멈출 때까지 기다리는 가짜 학습. 마지막 인자들은 실제 학습과 같다
FAKE = """
import pathlib, sys, time
args = sys.argv
run = pathlib.Path(args[args.index("--root") + 1]) / "ppo" / "env-v3"
run = run / f"{args[args.index('--exp-id') + 1]}_s{args[args.index('--seed') + 1]}" / "checkpoints"
run.mkdir(parents=True, exist_ok=True)
(run / "last.zip").write_bytes(b"")
step = 20000 if "--resume" in args else 2048
print(f"step {step:>8}    1000 step/s  train 성공률 0.50", flush=True)
while step < 20000:
    time.sleep(0.05)
"""


@pytest.fixture
def fake_training(tmp_path, monkeypatch):
    monkeypatch.setattr(jobs, "RUNS", tmp_path)
    monkeypatch.setattr(jobs, "busy_program", lambda: None)
    script = tmp_path / "fake.py"
    script.write_text(FAKE, encoding="utf-8")
    command = jobs.train_command
    monkeypatch.setattr(
        jobs,
        "train_command",
        lambda *args: [sys.executable, str(script), *command(*args)[2:]],
    )
    yield
    job = jobs._read_job()
    if job and jobs._alive(job):
        jobs.os.killpg(job["pid"], signal.SIGKILL)


def _wait(condition):
    deadline = time.monotonic() + 10
    while not condition(jobs.status()["job"]):
        assert time.monotonic() < deadline, jobs.status()
        time.sleep(0.05)
    return jobs.status()["job"]


def test_start_stop_resume(fake_training):
    request = {"algo": "ppo", "name": "a", "scope": "1", "totalSteps": 20000, "settings": {"lr": 0.001}}  # fmt: skip
    jobs.start(request)
    job = _wait(lambda job: job["step"] == 2048)
    assert (job["run"], job["status"]) == ("ppo/env-v3/dash-a-dr_s0", "run")
    assert (job["success"], job["changed"]) == (0.5, ["lr 0.0003 → 0.001"])
    with pytest.raises(jobs.JobError, match="이미 있습니다"):
        jobs.start(request)
    with pytest.raises(jobs.JobError, match="이어서"):
        jobs.resume()
    jobs.stop()
    job = jobs.status()["job"]
    assert (job["status"], job["resumable"]) == ("stop", True)
    jobs.resume()
    assert _wait(lambda job: job["status"] != "run")["status"] == "done"


def test_written_settings_are_accepted_by_the_trainers(fake_training):
    """바꾼 값만 다르고 나머지는 configs/와 같은 완전한 설정 파일을 만든다."""
    request = {"algo": "ppo", "name": "b", "reward": {"smooth_coef": 0.05}, "settings": {"ent_coef": 0}}  # fmt: skip
    jobs.start(request)
    work = jobs._work_dir(jobs.parse_request(request))
    base = load_ppo_config(REPO_ROOT / "configs" / "ppo.yaml").to_dict()
    written = load_ppo_config(work / "algo.yaml").to_dict()
    assert written == {**base, "ent_coef": 0.0}
    assert load_reward_config(work / "reward.yaml").smooth_coef == 0.05
    mappo = jobs.parse_request({"algo": "mappo", "name": "c"})
    path = work / "mappo.yaml"
    path.write_text(yaml.safe_dump({**jobs._yaml("mappo.yaml"), **mappo["settings"]}))
    assert load_mappo_config(path) == load_mappo_config(
        REPO_ROOT / "configs" / "mappo.yaml"
    )


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"algo": "sac"}, "algo"),
        ({"name": "../x"}, "이름"),
        ({"name": "--resume"}, "이름"),
        ({"name": "a-dr"}, "-dr"),
        ({"scope": "4"}, "학습 범위"),
        ({"seed": None}, "정수"),
        ({"seed": True}, "정수"),
        ({"totalSteps": 1}, "10,000"),
        ({"settings": {"lr": 0}}, "lr"),
        ({"settings": {"lr": None}}, "숫자"),
        ({"settings": {"lr": float("nan")}}, "0 이상"),
        ({"settings": {"n_envs": 500}}, "모르는 항목"),
        ({"reward": {"smooth_coef": -1}}, "0 이상"),
    ],
)
def test_rejects_bad_requests(change, message):
    with pytest.raises(jobs.JobError, match=message):
        jobs.parse_request({"algo": "ppo", "name": "a", **change})


def test_does_not_start_beside_other_programs(tmp_path, monkeypatch):
    monkeypatch.setattr(jobs, "RUNS", tmp_path)
    monkeypatch.setattr(jobs, "busy_program", lambda: "run_real")
    with pytest.raises(jobs.JobError, match="run_real"):
        jobs.start({"algo": "ppo", "name": "a"})
    assert jobs.status()["job"] is None
    assert not list(tmp_path.glob("dashboard/ppo-*"))
