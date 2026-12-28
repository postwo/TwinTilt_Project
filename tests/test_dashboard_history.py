"""대시보드 학습 기록 보관 (scripts/sync_dashboard_history.py)."""

from __future__ import annotations

import importlib.util
import json
import shutil

from twintilt.rl.logger import RunLogger, Tags
from twintilt.sim.maze_model import REPO_ROOT

_spec = importlib.util.spec_from_file_location(
    "sync_dashboard_history", REPO_ROOT / "scripts" / "sync_dashboard_history.py"
)
history = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(history)


def _train(root, smooth=0.01, success=1.0):
    config = {
        "algo": "mappo",
        "seed": 0,
        "stage": 1,
        "mappo": {"total_steps": 200},
        "reward": {"smooth_coef": smooth},
        "env": {"control_period_sec": 0.05},
    }
    with RunLogger("mappo", "T", 0, config, root=root) as logger:
        for step in (100, 200):
            logger.log_scalar(Tags.TRAIN_SUCCESS_RATE, success, step)
            logger.log_scalar(Tags.TRAIN_EPISODE_LENGTH, 40.0, step)
        logger.log_scalar(Tags.EVAL_SUCCESS_RATE, success, 200)
    return logger.run_dir.path


def test_summary_and_records_survive_deleted_runs(tmp_path):
    runs, store = tmp_path / "runs", tmp_path / "store"
    _train(runs)
    first = history.sync(runs, store)["runs"][0]
    assert (first["steps"], first["success"], first["status"]) == (200, 1.0, "done")
    assert first["lengthSec"] == 2.0
    assert first["evals"] == [{"step": 200, "success": 1.0, "timeSec": None}]

    shutil.rmtree(runs)
    again = history.sync(runs, store)["runs"]
    assert [r["curve"] for r in again] == [first["curve"]]
    saved = json.loads((store / "history.json").read_text(encoding="utf-8"))
    assert len(saved["runs"]) == 1


def test_retrain_with_same_name_keeps_both(tmp_path):
    runs, store = tmp_path / "runs", tmp_path / "store"
    path = _train(runs)
    history.sync(runs, store)
    shutil.rmtree(path)
    _train(runs, smooth=0.003, success=0.5)
    result = history.sync(runs, store)
    assert sorted(r["success"] for r in result["runs"]) == [0.5, 1.0]
    assert "reward.smooth_coef 0.01 → 0.003" in result["changes"][0]["detail"]


def test_policy_without_training_log_is_not_listed(tmp_path):
    runs, store = tmp_path / "runs", tmp_path / "store"
    path = _train(runs)
    for file in path.glob("events.out.tfevents.*"):
        file.unlink()
    assert history.sync(runs, store)["runs"] == []


def test_only_runs_with_a_best_policy_are_playable(tmp_path):
    runs, store = tmp_path / "runs", tmp_path / "store"
    path = _train(runs)
    assert not history.sync(runs, store)["runs"][0]["playable"]
    (path / "checkpoints").mkdir()
    (path / "checkpoints" / "best.pt").write_bytes(b"")
    assert history.sync(runs, store)["runs"][0]["playable"]
    shutil.rmtree(path)
    assert not history.sync(runs, store)["runs"][0]["playable"]
