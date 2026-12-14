#!/usr/bin/env python3
"""관문 1 그림: 1단계(벽 없는 판)에서 정책이 공을 굴리는 MuJoCo 화면과 평가 그래프.

실행 폴더(runs/)의 best 체크포인트를 1단계에서 자동 평가(scripts/evaluate.py)와 같은 조건
(결정적 행동, 같은 seed)으로 다시 돌려 공 위치를 모으고, 아래 그림을 만든다.

- gate1_episode.gif, gate1_mujoco_frames.png: 시드가 가장 작은 실행의 첫 판 (MuJoCo 화면)
- gate1_trajectories.png: 시드별 100판의 공 궤적 (위에서 본 판)
- gate1_entry_speed.png: 출구 원에 처음 들어간 순간 속도
- gate1_learning.png: 학습 중 1단계 성공률과 2단계로 올라간 스텝

PPO 실행만 그린다. 화면 렌더링에는 OpenGL(EGL·GLFW)이 필요하다.

예: python scripts/plot_gate1.py --exp ppo-curriculum
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle
from PIL import Image
from stable_baselines3 import PPO

from twintilt.envs import ENV_VERSION
from twintilt.envs.core import InfoKeys
from twintilt.envs.env_single import MazeTiltSingleEnv
from twintilt.envs.reward import RewardConfig
from twintilt.rl.curriculum import CurriculumConfig, CurriculumEnv
from twintilt.rl.evaluation import EPISODES, SEED, checkpoint_path, stage_config
from twintilt.rl.history import Run, find_runs, load_scalars
from twintilt.rl.logger import Tags
from twintilt.sim.maze_model import REPO_ROOT

STAGE = 1
# 시드별 색: 범주 팔레트 1~3번 (색각 이상 구분 검증, 세 색은 모든 쌍이 통과)
SEED_COLORS = ("#257de0", "#f47230", "#00b894")
TEXT, MUTED, GRID, BOARD = "#191919", "#666666", "#e7e7e7", "#9c9c9c"
FRAME_SIZE = (640, 480)  # MuJoCo 렌더링 (W, H)
GIF_SIZE = (480, 360)
HOLD_FRAMES = 15  # GIF 끝 장면을 0.75 s 유지

KOREAN_FONTS = ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "Malgun Gothic")
_installed = {f.name for f in font_manager.fontManager.ttflist}
plt.rcParams.update(
    {
        "font.family": next(
            (f for f in KOREAN_FONTS if f in _installed), "DejaVu Sans"
        ),
        "font.size": 11,
        "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.titlecolor": TEXT,
        "axes.titlesize": 12,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.unicode_minus": False,
        "savefig.dpi": 160,
    }
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--exp", default="ppo-curriculum", help="PPO 실험 ID")
    parser.add_argument("--root", type=Path, default=REPO_ROOT / "runs")
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "analysis" / "figures")
    parser.add_argument("--episodes", type=int, default=EPISODES)
    parser.add_argument("--seed", type=int, default=SEED)
    return parser.parse_args()


def color(seed: int) -> str:
    return SEED_COLORS[seed % len(SEED_COLORS)]


def make_env(run: Run) -> tuple[CurriculumEnv, PPO]:
    """자동 평가와 같은 1단계 환경과 best 정책."""
    config = run.config
    random_maze = CurriculumConfig.from_dict(config["curriculum"]).random_maze
    env = CurriculumEnv(
        MazeTiltSingleEnv(None, config["env"], RewardConfig(**config["reward"])),
        stage_config(STAGE, random_maze),
        eval=True,
    )
    return env, PPO.load(checkpoint_path(run), device="cpu")


# ── 궤적 모으기 ────────────────────────────────────────────────


def collect(run: Run, episodes: int, seed: int) -> tuple[list[dict], object]:
    """판마다 {path (N, 2) [m], entries [m/s], success}와 미로."""
    env, model = make_env(run)
    result = []
    for i in range(episodes):
        obs, info = env.reset(seed=seed if i == 0 else None)
        path, entries, done = [info[InfoKeys.BALL_POS_M][:2]], [], False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, info = env.step(action)
            path.append(info[InfoKeys.BALL_POS_M][:2])
            if info[InfoKeys.EXIT_ENTRY_SPEED_MPS] is not None:
                entries.append(info[InfoKeys.EXIT_ENTRY_SPEED_MPS])
            done = terminated or truncated
        result.append(
            {
                "path": np.array(path),
                "entries": entries,
                "success": bool(info[InfoKeys.IS_SUCCESS]),
            }
        )
    maze = env.unwrapped.core.maze
    env.close()
    return result, maze


def save(fig, path: Path) -> None:
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    print(path)


# ── 그래프 ────────────────────────────────────────────────────


def plot_trajectories(data: dict[int, list[dict]], maze, out: Path) -> None:
    hx, hy = (v / 2 * 1000 for v in maze.board_size_m)
    ex, ey = (v * 1000 for v in maze.exit_m)
    fig, axs = plt.subplots(1, len(data), figsize=(4.4 * len(data), 4.6), squeeze=False)
    for ax, (seed, episodes) in zip(axs[0], data.items()):
        ax.add_patch(
            Rectangle((-hx, -hy), 2 * hx, 2 * hy, fill=False, ec=BOARD, lw=1.5)
        )
        ax.add_patch(
            Circle((ex, ey), maze.exit_radius_m * 1000, color="#cfcfcf", zorder=1)
        )
        for episode in episodes:
            p = episode["path"] * 1000
            reentry = len(episode["entries"]) > 1  # 지나쳤다가 다시 들어옴
            ax.plot(
                p[:, 0],
                p[:, 1],
                color=color(seed),
                lw=1.6 if reentry else 0.6,
                alpha=1.0 if reentry else 0.35,
                zorder=3 if reentry else 2,
            )
        starts = np.array([e["path"][0] for e in episodes]) * 1000
        ax.scatter(starts[:, 0], starts[:, 1], s=10, color=TEXT, zorder=4)
        wins = sum(e["success"] for e in episodes)
        reentries = sum(len(e["entries"]) > 1 for e in episodes)
        title = f"시드 {seed}: {len(episodes)}회 중 {wins}회 성공"
        if reentries:
            title += f" (굵은 선: 다시 들어온 {reentries}회)"
        ax.set_title(title, loc="left", fontsize=11)
        ax.set_aspect("equal")
        ax.set_xlim(-hx - 8, hx + 8)
        ax.set_ylim(-hy - 8, hy + 8)
        ax.set_xlabel("x [mm]")
        for text, xy, dy in (("출구", (ex, ey), 16), ("출발점", starts.mean(0), -18)):
            ax.annotate(
                text,
                xy,
                xytext=(0, dy),
                textcoords="offset points",
                ha="center",
                color=TEXT,
                fontsize=10,
            )
    axs[0, 0].set_ylabel("y [mm]")
    fig.suptitle(
        "벽 없는 판에서 공이 지나간 길 (위에서 본 판, 점: 출발 위치 ±3 mm 노이즈)",
        x=0.01,
        ha="left",
        color=MUTED,
        fontsize=11,
    )
    fig.tight_layout()
    save(fig, out / "gate1_trajectories.png")


def plot_entry_speed(data: dict[int, list[dict]], cap: float | None, out: Path) -> None:
    """첫 진입 속도. 상한을 넘은 판(지나쳤다가 다시 들어온 판)은 빈 원."""
    fig, ax = plt.subplots(figsize=(8, 4))
    rng = np.random.default_rng(0)  # 점 겹침을 피하는 가로 흩뿌림
    labels = []
    for x, (seed, episodes) in enumerate(data.items()):
        first = np.array([e["entries"][0] for e in episodes if e["entries"]])
        ok = first <= cap if cap is not None else np.ones(len(first), bool)
        jitter = rng.uniform(-0.18, 0.18, len(first))
        ax.scatter(x + jitter[ok], first[ok], s=16, color=color(seed), alpha=0.7, lw=0)
        ax.scatter(
            x + jitter[~ok],
            first[~ok],
            s=40,
            facecolor="white",
            edgecolor=color(seed),
            lw=1.6,
            zorder=3,
        )
        labels.append(f"시드 {seed}\n상한 넘음 {int((~ok).sum())}회")
    if cap is not None:
        ax.axhline(cap, color=TEXT, lw=1.2, ls="--")
        ax.text(
            -0.55,
            cap + 0.004,
            f"성공 상한 {cap:g} m/s",
            va="bottom",
            ha="left",
            color=TEXT,
            fontsize=10,
        )
    ax.set_xticks(range(len(labels)), labels)
    ax.set_ylabel("출구 원에 처음 들어간 순간 속도 [m/s]")
    ax.set_ylim(0, max(0.37, ax.get_ylim()[1]))
    ax.set_xlim(-0.6, len(labels) - 0.4)
    ax.grid(axis="x", visible=False)
    ax.set_title(
        "출구에 처음 들어간 순간 속도 (빈 원: 너무 빨라 지나친 뒤 다시 들어와 성공)",
        loc="left",
    )
    fig.tight_layout()
    save(fig, out / "gate1_entry_speed.png")


# 시드별 라벨 위치 (점 기준 offset [pt], 정렬). 시드 0~2의 곡선이 겹치지 않게 손으로 맞췄다
LEARNING_LABELS = {0: ((10, -30), "left"), 1: ((-8, 8), "right"), 2: ((8, 0), "left")}


def plot_learning(runs: list[Run], out: Path) -> None:
    """학습 중 1단계 최근 100판 성공률. 점: 2단계로 올라간 스텝.

    성공률은 롤아웃마다(2,048스텝) 기록하고 승급은 그 사이에도 일어나서, 승급 순간의
    값은 기록에 없다. 마지막 기록이 기준 아래면(승급 직전에 기준을 넘음) 점을 기준선에 찍고
    마지막 기록과 점선으로 잇는다.
    """
    promote = runs[0].config["curriculum"]["promote_success_rate"] * 100
    # 이 스텝 전에는 시간 초과로 끝난 판이 없어 성공한 판만 집계된다
    no_timeout = max(
        r.config["env"]["episode"]["max_steps"] * r.config["ppo"]["n_envs"]
        for r in runs
    )
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.axvspan(0, no_timeout / 1000, color="#f0f0f0", lw=0, zorder=0)
    for run in runs:
        scalars = load_scalars(run.path)
        level = scalars.get(Tags.CURRICULUM_LEVEL)
        passed = level[level[:, 1] >= 1, 0]
        rate = scalars.get(Tags.CURRICULUM_LEVEL_SUCCESS_RATE)
        if len(passed):
            rate = rate[rate[:, 0] < passed[0]]  # 승급 뒤 값은 2단계의 성공률이다
        if not len(rate):
            continue
        ax.plot(rate[:, 0] / 1000, rate[:, 1] * 100, color=color(run.seed), lw=2)
        if len(passed):
            last = rate[-1, 1] * 100
            point = (passed[0] / 1000, max(last, promote))
            if last < promote:
                ax.plot(
                    [rate[-1, 0] / 1000, point[0]],
                    [last, point[1]],
                    color=color(run.seed),
                    lw=1.2,
                    ls=":",
                )
            ax.scatter(
                *point, s=60, color=color(run.seed), edgecolor="white", lw=2, zorder=3
            )
            offset, ha = LEARNING_LABELS.get(run.seed, ((8, 8), "left"))
            ax.annotate(
                f"시드 {run.seed}: {passed[0] / 1000:.0f}k 스텝에 2단계로",
                point,
                xytext=offset,
                textcoords="offset points",
                color=TEXT,
                fontsize=10,
                ha=ha,
            )
    ax.axhline(promote, color=TEXT, lw=1.2, ls="--", zorder=1)
    ax.text(
        ax.get_xlim()[1] * 0.78,
        promote - 2,
        f"승급 기준 {promote:g}%",
        va="top",
        ha="center",
        color=TEXT,
        fontsize=10,
    )
    ax.text(
        no_timeout / 1000 + 3,
        4,
        f"음영: 처음 {no_timeout / 1000:.1f}k 스텝은 시간 초과로 끝난 판이 아직 없어 "
        "성공한 판만 집계된다 (100%로 보임)\n"
        "점: 승급한 스텝. 성공률은 2,048스텝마다 기록해, 마지막 기록이 기준 아래면 "
        "기준선에 찍는다 (점선)",
        va="bottom",
        ha="left",
        color=MUTED,
        fontsize=9,
    )
    ax.set_xlabel("환경 스텝 [천]")
    ax.set_ylabel("1단계 최근 100판 성공률 [%]")
    ax.set_ylim(0, 105)
    ax.set_xlim(0, None)
    ax.set_title(
        "학습 중 1단계(벽 없는 판) 성공률: 90%를 넘으면 2단계로 올라간다", loc="left"
    )
    fig.tight_layout()
    save(fig, out / "gate1_learning.png")


# ── MuJoCo 화면 ───────────────────────────────────────────────


def render_episode(run: Run, seed: int, out: Path) -> None:
    """첫 판을 비스듬한 시점으로 렌더링해 GIF와 정지 화면 4장으로 저장한다."""
    env, model = make_env(run)
    core = env.unwrapped.core
    obs, info = env.reset(seed=seed)
    renderer = mujoco.Renderer(core.model, FRAME_SIZE[1], FRAME_SIZE[0])
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = (0.0, 0.0, 0.0)
    camera.distance, camera.azimuth, camera.elevation = 0.62, 90, -50

    def frame() -> np.ndarray:
        renderer.update_scene(core.data, camera=camera)
        return renderer.render().copy()

    frames, times, done = [frame()], [0.0], False
    while not done:
        action, _ = model.predict(obs, deterministic=True)
        obs, _, terminated, truncated, info = env.step(action)
        frames.append(frame())
        times.append(len(times) * core.control_period_sec)
        done = terminated or truncated
    renderer.close()
    env.close()

    images = [Image.fromarray(f).resize(GIF_SIZE) for f in frames]
    images += [images[-1]] * HOLD_FRAMES
    gif = out / "gate1_episode.gif"
    images[0].save(
        gif,
        save_all=True,
        append_images=images[1:],
        duration=int(core.control_period_sec * 1000),
        loop=0,
        optimize=True,
    )
    print(gif)

    n = len(times)
    picks = (0, n // 3, 2 * n // 3, n - 1)
    fig, axs = plt.subplots(1, len(picks), figsize=(14, 3.0))
    for ax, i in zip(axs, picks):
        ax.imshow(frames[i])
        last = i == n - 1
        ax.set_title(
            f"{times[i]:.2f} s"
            + (" · 출구 도착" if last and info[InfoKeys.IS_SUCCESS] else ""),
            loc="left",
            fontsize=11,
        )
        ax.axis("off")
    result = "성공" if info[InfoKeys.IS_SUCCESS] else "실패"
    entry = info[InfoKeys.EXIT_ENTRY_SPEED_MPS]
    detail = f", 진입 속도 {entry:.2f} m/s" if entry is not None else ""
    fig.suptitle(
        f"MuJoCo 화면: 시드 {run.seed} 정책, 첫 판 ({times[-1]:.2f} s 만에 {result}{detail})",
        x=0.01,
        ha="left",
        color=MUTED,
        fontsize=11,
    )
    fig.tight_layout()
    save(fig, out / "gate1_mujoco_frames.png")


def main() -> None:
    args = parse_args()
    runs = [
        r
        for r in find_runs(args.root)
        if r.algo == "ppo" and r.exp_id == args.exp and r.env_version == ENV_VERSION
    ]
    if not runs:
        raise SystemExit(
            f"{args.root}에 env-v{ENV_VERSION} ppo/{args.exp} 실행이 없습니다"
        )
    args.out.mkdir(parents=True, exist_ok=True)

    data, maze = {}, None
    for run in runs:
        data[run.seed], maze = collect(run, args.episodes, args.seed)
    cap = runs[0].config["env"]["episode"]["success_max_speed_mps"]
    plot_trajectories(data, maze, args.out)
    plot_entry_speed(data, cap, args.out)
    plot_learning(runs, args.out)
    render_episode(runs[0], args.seed, args.out)


if __name__ == "__main__":
    main()
