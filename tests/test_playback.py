"""보여 줄 정책과 재생 (twintilt/rl/playback.py)."""

from __future__ import annotations

import json
import os

import numpy as np
import pytest
import torch
import yaml

from twintilt.envs import ENV_VERSION
from twintilt.envs.env_single import MazeTiltSingleEnv
from twintilt.rl.mappo.config import MappoConfig
from twintilt.rl.mappo.policy import MultiAgentPolicy
from twintilt.rl.playback import (
    PolicyEpisodes,
    TrainingEpisodes,
    find_run_policy,
    last_checkpoint,
    load_play_config,
)

BEST = {"ppo": "best.zip", "mappo": "best.pt"}


def _run(runs, algo, name, stage, version=ENV_VERSION):
    path = runs / algo / f"env-v{version}" / f"{name}_s0"
    (path / "checkpoints").mkdir(parents=True)
    config = {"algo": algo, "seed": 0, "stage": stage, "env_version": version}
    (path / "config.yaml").write_text(yaml.safe_dump(config))
    best = path / "checkpoints" / BEST[algo]
    best.write_bytes(b"")
    return best


def _write_policy(path, algo, step=0, level=None):
    if algo == "ppo":
        from stable_baselines3 import PPO

        PPO("MlpPolicy", MazeTiltSingleEnv(), n_steps=8, batch_size=8).save(path)
        curriculum = None if level is None else {"level_index": level}
        progress = {"global_step": step, "curriculum": curriculum}
        path.with_suffix(".json").write_text(json.dumps(progress))
        return
    config = MappoConfig().to_dict()
    policy = MultiAgentPolicy(
        config["share_actor"], config["hidden_sizes"], config["log_std_init"]
    )
    data = {
        "env_version": ENV_VERSION,
        "config": config,
        "policy": policy.state_dict(),
        "global_step": step,
        "curriculum": None if level is None else {"level_index": level},
    }
    torch.save(data, path)


@pytest.mark.parametrize("algo", ["ppo", "mappo"])
def test_plays_curriculum_policy_on_the_real_maze(tmp_path, algo):
    """목표가 4단계인 정책도 실제 미로(3단계)에서 재생하고, 끝나면 쉬었다가 다시 시작한다."""
    best = _run(tmp_path, algo, "curriculum", 4)
    _write_policy(best, algo)
    episodes = PolicyEpisodes(best)
    assert episodes.stage == 3
    assert episodes.run == "curriculum_s0"
    step_env = episodes._step_env
    episodes._step_env = lambda: (step_env(), (True, True))[1]  # 한 스텝에 성공
    episodes.step()
    assert (episodes.episodes, episodes.successes) == (1, 1)
    pause = round(1.0 / episodes.period)
    for _ in range(pause - 1):
        episodes.step()
    assert episodes.env.core.step_count == 1  # 아직 쉬는 중
    episodes.step()
    assert episodes.env.core.step_count == 0  # 다시 시작
    episodes._step_env = step_env
    episodes.step()
    assert episodes.env.core.step_count == 1
    assert episodes.episodes == 1


def test_rejects_policy_of_another_env_version(tmp_path):
    with pytest.raises(ValueError, match="ENV_VERSION"):
        PolicyEpisodes(_run(tmp_path, "ppo", "old", 3, version=ENV_VERSION - 1))


def test_missing_policy_file(tmp_path):
    with pytest.raises(FileNotFoundError, match="정책 파일"):
        PolicyEpisodes(tmp_path / "run" / "checkpoints" / "best.zip")


@pytest.mark.parametrize("algo", ["ppo", "mappo"])
def test_action_scale_is_applied_after_clipping(tmp_path, algo):
    """run_real처럼 [-1, 1]로 자른 행동에 크기를 곱한다."""
    best = _run(tmp_path, algo, "curriculum", 4)
    _write_policy(best, algo)
    episodes = PolicyEpisodes(best, action_scale=0.45)
    np.testing.assert_allclose(episodes._scaled(np.array([3.0, -0.2])), [0.45, -0.09])
    sent = []
    step = episodes.env.core.step
    episodes.env.core.step = lambda action: (sent.append(action), step(action))[1]
    for _ in range(20):
        episodes.step()
    assert np.abs(sent).max() <= 0.45 + 1e-6
    with pytest.raises(ValueError, match="행동 크기"):
        PolicyEpisodes(best, action_scale=0.0)


def test_restart_repeats_the_same_episode(tmp_path):
    best = _run(tmp_path, "mappo", "curriculum", 4)
    _write_policy(best, "mappo")
    episodes = PolicyEpisodes(best)
    first = episodes.env.core.ball_pos_m.copy()
    episodes.step()
    episodes.episodes = 3
    episodes.restart()
    assert (episodes.episodes, episodes.last_episode_sec) == (0, None)
    np.testing.assert_array_equal(episodes.env.core.ball_pos_m, first)


def test_play_config_has_both_algorithms():
    policies, action_scale = load_play_config()
    assert set(policies) == {"ppo", "mappo"}
    assert action_scale == 0.45  # 관문 3 실물 조건


def test_find_run_policy_only_returns_existing_runs(tmp_path):
    best = _run(tmp_path, "mappo", "dash-a", 3)
    run = f"mappo/env-v{ENV_VERSION}/dash-a_s0"
    assert find_run_policy(run, tmp_path) == best
    for bad in ("", "../x", f"{run}/", "ppo/env-v3/dash-a_s0"):
        with pytest.raises(FileNotFoundError):
            find_run_policy(bad, tmp_path)


@pytest.mark.parametrize("algo", ["ppo", "mappo"])
def test_follows_the_newest_policy_and_curriculum_level(tmp_path, algo):
    path = _run(tmp_path, algo, "dash-a", 4).parents[1]
    levels = [{"stage": 1}, {"stage": 3, "start_fraction": 0.3}, {"stage": 4}]
    config = yaml.safe_load((path / "config.yaml").read_text())
    config["curriculum"] = {"levels": levels}
    (path / "config.yaml").write_text(yaml.safe_dump(config))
    last = last_checkpoint(f"{algo}/env-v{ENV_VERSION}/dash-a_s0", tmp_path)
    _write_policy(last, algo, step=2048, level=0)
    os.utime(last, (1, 1))
    episodes = TrainingEpisodes(last)
    assert (episodes.global_step, episodes.level.label) == (2048, "1단계")
    easy, policy = episodes.maze, episodes._policy
    episodes._begin()
    assert episodes._policy is policy  # 새로 저장되지 않았으면 다시 읽지 않는다

    for level, label, stage in ((1, "3단계 f=0.3", 3), (2, "4단계", 3)):
        _write_policy(last, algo, step=9000 + level, level=level)
        os.utime(last, (level + 1, level + 1))
        episodes._begin()
        assert (episodes.level.label, episodes.stage) == (label, stage)
        assert episodes.env.core.maze == episodes.maze != easy
    last.unlink()
    episodes._begin()  # 파일이 없어져도 앞의 정책으로 계속한다
    assert episodes.global_step == 9002


def test_following_moves_on_before_the_time_limit(tmp_path):
    last = _run(tmp_path, "mappo", "dash-a", 1).with_name("last.pt")
    _write_policy(last, "mappo")
    episodes = TrainingEpisodes(last)
    episodes._scaled = np.zeros_like  # 판을 기울이지 않아 절대 풀지 못한다
    for _ in range(round(episodes.max_episode_sec / episodes.period)):
        assert episodes.episodes == 0
        episodes.step()
    assert (episodes.episodes, episodes.successes) == (1, 0)


def test_last_checkpoint_rejects_other_paths(tmp_path):
    for bad in ("", "../x", "ppo/env-v3/..", "ppo/env-v3/a/b", "sac/env-v3/a_s0"):
        with pytest.raises(ValueError, match="실행 경로"):
            last_checkpoint(bad, tmp_path)
