#!/usr/bin/env python3
"""MAPPO 학습 실행 진입점.

예: python scripts/train_mappo.py --stage 1 --seed 0 --exp-id G1-mappo --total-steps 300000
커리큘럼: python scripts/train_mappo.py --curriculum --seed 0 --exp-id mappo-curriculum
    (configs/curriculum.yaml의 레벨을 차례로 올린다. --stage 대신. 평가는 마지막 레벨)
이어서: 같은 인자에 --resume (runs/.../checkpoints/last.pt에서 잇는다)
"""

from __future__ import annotations

import argparse
import dataclasses
import time
from functools import partial
from pathlib import Path

from twintilt.envs import ENV_VERSION
from twintilt.envs.core import ENV_YAML, REWARD_YAML
from twintilt.envs.env_multi import MazeTiltMultiEnv
from twintilt.envs.obs import load_env_config
from twintilt.envs.randomize import RANDOMIZE_YAML, load_randomize_config
from twintilt.envs.reward import load_reward_config
from twintilt.rl.curriculum import (
    CURRICULUM_YAML,
    CurriculumScheduler,
    load_curriculum_config,
    selection_config,
)
from twintilt.rl.evaluation import stage_config
from twintilt.rl.logger import RunLogger, Tags, load_logger_config
from twintilt.rl.mappo.config import load_mappo_config
from twintilt.rl.mappo.curriculum_env import CurriculumMultiEnv
from twintilt.rl.mappo.trainer import LAST_CHECKPOINT, MappoTrainer
from twintilt.sim.maze_gen import curriculum_maze
from twintilt.sim.maze_model import REPO_ROOT

# 4단계(무작위 미로)는 에피소드마다 미로를 바꾸므로 --curriculum으로만 학습한다
STAGES = (1, 2, 3)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--config", default=REPO_ROOT / "configs" / "mappo.yaml")
    parser.add_argument("--reward", default=REWARD_YAML, help="보상 계수 yaml")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--exp-id", required=True)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--stage", type=int, choices=STAGES, default=1)
    group.add_argument(
        "--curriculum",
        nargs="?",
        const=CURRICULUM_YAML,
        type=Path,
        help=f"커리큘럼 설정 yaml (값 없이 쓰면 {CURRICULUM_YAML.name})",
    )
    parser.add_argument("--total-steps", type=int, help="yaml의 total_steps 대신")
    parser.add_argument("--device", default="cpu", help="cpu 또는 cuda")
    parser.add_argument("--root", default=REPO_ROOT / "runs")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument(
        "--randomize",
        nargs="?",
        const=RANDOMIZE_YAML,
        default=None,
        type=Path,
        metavar="YAML",
        help="도메인 랜덤화를 켠다 (경로를 안 주면 configs/randomize.yaml). 학습과 평가 환경에 같이 적용하고 "
        "run_config에 저장한다. 안 주면 꺼짐",
    )
    args = parser.parse_args()
    if (args.randomize is not None) != args.exp_id.endswith("-dr"):
        parser.error(
            "랜덤화를 켠 실행의 실험 ID는 -dr로 끝나야 하고, 끈 실행은 그렇지 않아야 합니다 "
            "(CONVENTIONS 7.5절)"
        )
    return args


def main() -> None:
    args = parse_args()
    config = load_mappo_config(args.config)
    if args.total_steps is not None:
        config = dataclasses.replace(config, total_steps=args.total_steps)
    env_config = load_env_config(ENV_YAML)
    reward_config = load_reward_config(args.reward)
    randomize = (
        None if args.randomize is None else load_randomize_config(args.randomize)
    )
    curriculum_config = scheduler = None
    prior_eval_env_fns = None
    if args.curriculum is None:
        maze = curriculum_maze(args.stage)
        stage = args.stage

        def make_env() -> MazeTiltMultiEnv:
            return MazeTiltMultiEnv(
                maze, env_config, reward_config, randomize=randomize
            )

        make_eval_env = make_env
    else:
        curriculum_config = load_curriculum_config(args.curriculum)
        scheduler = CurriculumScheduler(curriculum_config)
        last = len(curriculum_config.levels) - 1
        stage = curriculum_config.target.stage  # 평가 단계 = 마지막 레벨

        def make_env() -> CurriculumMultiEnv:
            return CurriculumMultiEnv(
                MazeTiltMultiEnv(None, env_config, reward_config, randomize=randomize),
                curriculum_config,
            )

        # best 선택용 평가는 보고용 평가(scripts/evaluate.py)와 다른 미로에서 한다
        select_config = selection_config(curriculum_config, config.select_seed_offset)

        def make_eval_env() -> CurriculumMultiEnv:
            return CurriculumMultiEnv(
                MazeTiltMultiEnv(None, env_config, reward_config, randomize=randomize),
                select_config,
                last,
                eval=True,
            )

        def make_prior_eval_env(prior_stage: int) -> CurriculumMultiEnv:
            return CurriculumMultiEnv(
                MazeTiltMultiEnv(None, env_config, reward_config, randomize=randomize),
                stage_config(prior_stage, select_config.random_maze),
                eval=True,
            )

        # 앞 단계(목표 단계보다 낮은 단계)도 평가해 앞 단계를 잊은 체크포인트를 거른다
        prior_eval_env_fns = {
            prior_stage: partial(make_prior_eval_env, prior_stage)
            for prior_stage in sorted(
                {lv.stage for lv in curriculum_config.levels[:-1]} - {stage}
            )
        }

    run_config = {
        "algo": "mappo",
        "exp_id": args.exp_id,
        "seed": args.seed,
        "stage": stage,
        "env_version": ENV_VERSION,
        "mappo": config.to_dict(),
        "env": env_config,
        "reward": dataclasses.asdict(reward_config),
    }
    randomize_dict = None if randomize is None else randomize.to_dict()
    if randomize_dict is not None:
        # 평가(history, evaluate.py)가 같은 조건으로 돈다
        run_config["randomize"] = randomize_dict
    if curriculum_config is not None:
        run_config["curriculum"] = curriculum_config.to_dict()
    logger_config = load_logger_config(REPO_ROOT / "configs" / "logger.yaml")
    with RunLogger(
        "mappo",
        args.exp_id,
        args.seed,
        run_config,
        root=args.root,
        resume=args.resume,
        **logger_config,
    ) as logger:
        trainer = MappoTrainer(
            config,
            make_env,
            logger,
            args.seed,
            args.device,
            eval_env_fn=make_eval_env,
            curriculum=scheduler,
            randomize=randomize_dict,
            prior_eval_env_fns=prior_eval_env_fns,
        )
        if args.resume:
            trainer.load(trainer.checkpoint_dir / LAST_CHECKPOINT)
        if scheduler is None:
            logger.log_scalar(Tags.CURRICULUM_STAGE, stage, trainer.global_step)
        else:
            trainer.log_curriculum(trainer.global_step)
        print(f"실행 폴더: {logger.run_dir.path}", flush=True)
        start_step, start = trainer.global_step, time.perf_counter()

        def progress(step, result) -> None:
            speed = (step - start_step) / (time.perf_counter() - start)
            line = (
                f"step {step:>8}  {speed:6.0f} step/s  "
                f"train 성공률 {logger.success_rate:.2f}"
            )
            if scheduler is not None:
                line += (
                    f"  [레벨 {scheduler.level_index} {scheduler.level.label}"
                    f" 성공률 {scheduler.success_rate:.2f}]"
                )
            if result is not None:
                line += (
                    f"  | eval 성공률 {result.success_rate:.2f}  "
                    f"도달 {result.mean_time_sec:.1f}s  보상 {result.mean_reward:.1f}"
                )
            print(line, flush=True)

        try:
            trainer.train(progress)
        finally:
            trainer.close()


if __name__ == "__main__":
    main()
