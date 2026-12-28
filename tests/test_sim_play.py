"""대시보드의 정책 시작·정지 (scripts/mujoco_bridge.py의 PolicySource)."""

from __future__ import annotations

import importlib.util
from types import SimpleNamespace

import numpy as np
import pytest

from twintilt.envs.env_single import MazeTiltSingleEnv
from twintilt.sim.maze_gen import curriculum_maze
from twintilt.sim.maze_model import REPO_ROOT

_spec = importlib.util.spec_from_file_location(
    "mujoco_bridge", REPO_ROOT / "scripts" / "mujoco_bridge.py"
)
bridge = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bridge)


class FakePolicy(SimpleNamespace):
    """판을 한쪽으로만 기울이는 정책."""

    def __init__(self, run):
        maze = curriculum_maze(3)
        env = MazeTiltSingleEnv(maze)
        super().__init__(run=run, maze=maze, env=env, stage=3, action_scale=0.45)
        self.period = env.core.control_period_sec
        self.restart()

    def restart(self):
        self.episodes = self.successes = 0
        self.last_episode_sec = None
        self.env.reset(seed=0)

    def step(self):
        self.env.step(np.full(4, 0.3))


def test_waits_for_start_and_freezes_on_stop():
    source = bridge.PolicySource(
        {"ppo": FakePolicy("ppo_s1"), "mappo": FakePolicy("mappo_s0")}
    )
    for _ in range(3):
        state = source.step()
    assert (state["t"], state["pitch"], state["roll"]) == (0.0, 0.0, 0.0)
    assert state["play"]["algo"] is None and not state["play"]["running"]

    source.control({"start": ["mappo"]})
    for _ in range(3):
        state = source.step()
    assert state["run"] == "mappo_s0" and state["play"]["running"]
    assert state["t"] == pytest.approx(0.15)
    assert state["episodeTime"] == pytest.approx(0.15)

    source.control({"stop": ["1"]})
    stopped = source.step()
    assert not stopped["play"]["running"]
    assert source.step() == stopped

    source.control({"start": ["ppo"]})
    state = source.step()
    assert (state["run"], state["t"]) == ("ppo_s1", pytest.approx(0.05))


def test_missing_policy_cannot_start():
    source = bridge.PolicySource({"ppo": FakePolicy("a")}, {"mappo": "파일 없음"})
    assert source.step()["play"]["policies"]["mappo"] == {"error": "파일 없음"}
    with pytest.raises(KeyError):
        source.control({"start": ["mappo"]})
    with pytest.raises(ValueError, match="모르는 조작"):
        source.control({})
    assert not source.running


def test_runs_without_any_policy():
    source = bridge.PolicySource({}, {"ppo": "없음", "mappo": "없음"})
    assert source.step()["run"] == ""


def test_picks_a_trained_run_and_switches_the_maze(monkeypatch):
    source = bridge.PolicySource({"ppo": FakePolicy("ppo_s1")})
    source.step()
    mirror = source.mirror
    easy = FakePolicy("dash-a_s0")
    easy.maze = curriculum_maze(1)
    monkeypatch.setattr(bridge, "find_run_policy", lambda run: run)
    monkeypatch.setattr(bridge, "PolicyEpisodes", lambda file, scale: easy)
    source.control({"run": ["ppo/env-v3/dash-a_s0"]})
    state = source.step()
    assert state["run"] == "dash-a_s0" and state["play"]["running"]
    assert source.mirror is not mirror and source.maze == easy.maze

    def missing(run):
        raise FileNotFoundError("정책이 없습니다")

    monkeypatch.setattr(bridge, "find_run_policy", missing)
    source.control({"run": ["ppo/env-v3/none_s0"]})
    play = source.step()["play"]
    assert not play["running"]
    assert play["policies"] == {
        "ppo": {"run": "ppo_s1"},
        "ppo/env-v3/none_s0": {"error": "정책이 없습니다"},
    }


def test_follow_waits_for_the_first_policy(tmp_path, monkeypatch):
    class FakeTraining(FakePolicy):
        global_step = 2048
        level = SimpleNamespace(label="1단계")

    run, file = "ppo/env-v3/dash-a_s0", tmp_path / "last.zip"
    monkeypatch.setattr(bridge, "TrainingEpisodes", FakeTraining)
    monkeypatch.setattr(bridge, "last_checkpoint", lambda run: file)
    source = bridge.PolicySource({"ppo": FakePolicy("ppo_s1")})
    source.control({"follow": [run]})
    play = source.step()["play"]
    assert play["training"] == {"run": run, "step": None, "level": None}
    assert not play["running"]
    file.write_bytes(b"")
    play = source.step()["play"]
    assert play["training"] == {"run": run, "step": 2048, "level": "1단계"}
    assert play["running"]
    source.control({"start": ["ppo"]})
    assert source.step()["play"]["training"] is None

    file.unlink()
    source.control({"follow": [run]})
    source.control({"stop": ["1"]})
    assert source.step()["play"]["training"] is None  # 기다리기를 그만둔다
