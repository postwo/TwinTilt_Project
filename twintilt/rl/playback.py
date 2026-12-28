"""학습한 정책(PPO, MAPPO)을 불러와 학습 환경에서 에피소드를 이어서 실행한다 (보여 주기용)."""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import yaml

from twintilt.envs import ENV_VERSION
from twintilt.envs.env_multi import AGENTS, MazeTiltMultiEnv
from twintilt.envs.env_single import MazeTiltSingleEnv
from twintilt.rl.curriculum import Level
from twintilt.rl.evaluation import load_mappo_policy
from twintilt.rl.history import load_run
from twintilt.sim.maze_gen import curriculum_maze
from twintilt.sim.maze_model import REPO_ROOT

PLAY_YAML = REPO_ROOT / "configs" / "sim_play.yaml"

PAUSE_AFTER_EPISODE_SEC = 1.0
# 커리큘럼 정책은 목표가 4단계(무작위 미로)로 기록된다. 화면에는 실물과 같은 미로(3단계)를 보여 준다
MAX_STAGE = 3
BEST_CHECKPOINT = {"ppo": "best.zip", "mappo": "best.pt"}
LAST_CHECKPOINT = {"ppo": "last.zip", "mappo": "last.pt"}
RUN_ID = re.compile(r"(ppo|mappo)/env-v\d+/[A-Za-z0-9][A-Za-z0-9._-]*")
# 덜 배운 정책은 제한 시간(60초)을 다 쓴다. 학습을 따라갈 때는 이만큼만 보고 새 정책으로 넘어간다
FOLLOW_EPISODE_SEC = 15.0


def load_play_config(path: Path = PLAY_YAML) -> tuple[dict[str, Path], float]:
    """시작 버튼이 실행할 정책(알고리즘 → 파일)과 행동 크기."""
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    policies = {algo: REPO_ROOT / file for algo, file in raw["policies"].items()}
    return policies, float(raw["action_scale"])


def find_run_policy(run: str, runs: Path = REPO_ROOT / "runs") -> Path:
    """runs/ 아래 실행 경로(<algo>/env-v<N>/<실행>)의 best 정책 파일.

    Raises:
        FileNotFoundError: 그런 실행이 없거나 아직 best가 없을 때.
    """
    # 받은 글자로 경로를 만들지 않고 있는 파일에서 고른다
    for algo, name in BEST_CHECKPOINT.items():
        for path in runs.glob(f"{algo}/env-v*/*/checkpoints/{name}"):
            if path.parents[1].relative_to(runs).as_posix() == run:
                return path
    raise FileNotFoundError(f"저장된 best 정책이 없습니다: {run}")


def last_checkpoint(run: str, runs: Path = REPO_ROOT / "runs") -> Path:
    """학습하는 실행이 업데이트마다 새로 쓰는 정책 파일의 경로. 아직 없을 수 있다.

    Raises:
        ValueError: 실행 경로의 형식이 아닐 때.
    """
    match = RUN_ID.fullmatch(run)
    if match is None:
        raise ValueError(f"실행 경로가 아닙니다: {run}")
    return runs / run / "checkpoints" / LAST_CHECKPOINT[match[1]]


class PolicyEpisodes:
    """정책이 환경을 한 제어 스텝씩 진행한다. 에피소드가 끝나면 잠시 뒤 다시 시작한다.

    도메인 랜덤화는 끈다. 화면의 성공 수는 보여 주기용이며 평가 지표가 아니다.
    """

    # 이만큼 지나면 끝나지 않았어도 다음 판으로 넘어간다. None이면 환경의 제한 시간까지 둔다
    max_episode_sec: float | None = None

    def __init__(self, checkpoint: Path, action_scale: float = 1.0) -> None:
        """
        Args:
            checkpoint: <실행>/checkpoints/ 안의 정책 파일.
            action_scale: 정책 행동에 곱하는 크기 (0, 1]. run_real의 --action-scale과 같다.

        Raises:
            FileNotFoundError: 정책 파일이나 그 실행의 config.yaml이 없을 때.
            ValueError: ENV_VERSION이 지금 코드와 다르거나, 모르는 알고리즘이거나, 행동 크기가 범위 밖일 때.
        """
        checkpoint = Path(checkpoint)
        if not checkpoint.is_file():
            raise FileNotFoundError(f"정책 파일이 없습니다: {checkpoint}")
        if not 0.0 < action_scale <= 1.0:
            raise ValueError(f"행동 크기는 (0, 1]이어야 합니다: {action_scale}")
        self.action_scale = action_scale
        run = load_run(checkpoint.parents[1])
        if run.env_version != ENV_VERSION:
            raise ValueError(
                f"{run.run_id}: ENV_VERSION이 다릅니다 (정책 {run.env_version}, 지금 {ENV_VERSION})"
            )
        self.run = run.path.name
        self.algo = run.algo
        self.stage = min(run.stage or 1, MAX_STAGE)
        self.maze = curriculum_maze(self.stage)
        env_config = run.config.get("env")
        if run.algo == "ppo":
            from stable_baselines3 import PPO

            self.env = MazeTiltSingleEnv(self.maze, env_config)
            self._load = lambda: PPO.load(checkpoint, device="cpu")
            self._step_env = self._step_single
        elif run.algo == "mappo":
            self.env = MazeTiltMultiEnv(self.maze, env_config)
            self._load = lambda: load_mappo_policy(checkpoint)
            self._step_env = self._step_multi
        else:
            raise ValueError(f"모르는 알고리즘입니다: {run.algo}")
        self._policy = self._load()
        self.period = self.env.core.control_period_sec
        self.restart()

    def restart(self) -> None:
        """성공 수를 지우고 처음부터 다시 한다. 공의 출발 위치는 매번 같은 순서로 나온다."""
        self.episodes = self.successes = 0
        self.last_episode_sec: float | None = None
        self._pause = 0  # 0보다 크면 에피소드가 끝나 쉬는 중
        self._begin(seed=0)

    def _begin(self, seed: int | None = None) -> None:
        self._obs, _ = self.env.reset(seed=seed)

    def step(self) -> None:
        if self._pause > 0:
            self._pause -= 1
            if self._pause == 0:
                self._begin()
            return
        done, success = self._step_env()
        episode_sec = self.env.core.step_count * self.period
        if self.max_episode_sec is not None and episode_sec >= self.max_episode_sec:
            done = True
        if done:
            self.episodes += 1
            self.successes += success
            self.last_episode_sec = episode_sec
            self._pause = max(1, round(PAUSE_AFTER_EPISODE_SEC / self.period))

    def _scaled(self, action: np.ndarray) -> np.ndarray:
        """환경과 run_real은 행동을 [-1, 1]로 자른다. 자른 뒤에 크기를 곱해야 run_real과 같다."""
        return np.clip(action, -1.0, 1.0) * self.action_scale

    def _step_single(self) -> tuple[bool, bool]:
        action, _ = self._policy.predict(self._obs, deterministic=True)
        self._obs, _, terminated, truncated, info = self.env.step(self._scaled(action))
        return terminated or truncated, bool(info["is_success"])

    def _step_multi(self) -> tuple[bool, bool]:
        actions, _ = self._policy.act(self._obs, deterministic=True)
        self._obs, _, terminations, truncations, infos = self.env.step(
            {agent: self._scaled(action) for agent, action in actions.items()}
        )
        agent = AGENTS[0]
        return (
            terminations[agent] or truncations[agent],
            bool(infos[agent]["is_success"]),
        )


class TrainingEpisodes(PolicyEpisodes):
    """학습 중인 실행을 따라간다. 판마다 최신 정책과 지금 배우는 단계의 미로로 바꾼다.

    저장된 파일을 읽기만 하므로 학습에는 영향을 주지 않는다. 행동 크기는 학습할 때와 같은 1이다.
    """

    max_episode_sec = FOLLOW_EPISODE_SEC

    def __init__(self, checkpoint: Path) -> None:
        self._checkpoint = Path(checkpoint)
        self._mtime = 0
        self.global_step = 0
        self.level: Level | None = None
        super().__init__(checkpoint)

    def _begin(self, seed: int | None = None) -> None:
        self._refresh()
        self._obs, _ = self.env.reset(seed=seed, options={"maze": self.maze})

    def _refresh(self) -> None:
        """새로 저장된 정책이 있으면 바꾼다. 읽지 못하면 앞의 정책을 그대로 쓴다."""
        try:
            mtime = self._checkpoint.stat().st_mtime_ns
            if mtime == self._mtime:
                return
            policy, progress = self._load(), self._progress()
        except OSError:
            return
        self._mtime, self._policy = mtime, policy
        self.global_step = int(progress["global_step"])
        if progress.get("curriculum") is None:
            self.level = Level(self.stage)
            return
        levels = load_run(self._checkpoint.parents[1]).config["curriculum"]["levels"]
        self.level = Level(**levels[progress["curriculum"]["level_index"]])
        self.stage = min(self.level.stage, MAX_STAGE)
        self.maze = curriculum_maze(
            self.stage, start_fraction=self.level.start_fraction
        )

    def _progress(self) -> dict:
        if self.algo == "ppo":
            text = self._checkpoint.with_suffix(".json").read_text(encoding="utf-8")
            return json.loads(text)
        from twintilt.rl.mappo.trainer import load_checkpoint

        return load_checkpoint(self._checkpoint)
