"""학습 실행 기록(TensorBoard)을 보관 폴더에 복사하고, 대시보드가 읽는 history.json을 만든다.

    python scripts/sync_dashboard_history.py
    python scripts/sync_dashboard_history.py --runs runs --store ~/TwinTilt-history

- 보관 폴더(기본 ~/TwinTilt-history, 환경 변수 TWINTILT_HISTORY)에서는 아무것도 지우지 않는다.
  runs/를 지워도 기록이 남는다
  - logs/<id>/        원본 이벤트 파일, config*.yaml, git_rev*.txt (체크포인트는 복사하지 않는다)
  - summaries/<id>.json  그래프용 요약 (이벤트 파일이 바뀔 때만 다시 만든다)
  - history.json      대시보드가 읽는 파일
- 같은 폴더 이름으로 새로 학습하면 <id>~2처럼 따로 보관한다
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import time
from pathlib import Path
from typing import Any

import numpy as np

from twintilt.envs import ENV_VERSION
from twintilt.rl.history import load_run, load_scalars, summarize
from twintilt.rl.logger import CONFIG_FILE, Tags
from twintilt.rl.playback import BEST_CHECKPOINT
from twintilt.sim.maze_model import REPO_ROOT

DEFAULT_STORE = Path(
    os.environ.get("TWINTILT_HISTORY", "~/TwinTilt-history")
).expanduser()
LOG_PATTERNS = ("events.out.tfevents.*", "config*.yaml", "git_rev*.txt")
CURVE_POINTS = 200
RUNNING_WITHIN_SEC = 120
SUMMARY_VERSION = 5
# 실행을 비교할 때 설정 변경으로 보지 않는 키
IGNORED_CONFIG_KEYS = {
    "algo",
    "env_version",
    "seed",
    "exp_id",
    "stage",
    "mappo.total_steps",
    "ppo.total_steps",
}


def _event_names(path: Path) -> set[str]:
    return {p.name for p in path.glob("events.out.tfevents.*")}


def _same_run(source: Path, archived: Path) -> bool:
    """보관한 것과 같은 학습 실행인지. 설정이 같고 이벤트 파일이 하나 이상 겹쳐야 한다."""
    if not archived.exists():
        return True
    old = archived / CONFIG_FILE
    if old.is_file() and old.read_bytes() != (source / CONFIG_FILE).read_bytes():
        return False
    kept = _event_names(archived)
    return not kept or bool(kept & _event_names(source))


def archive_runs(runs_root: Path, store: Path) -> dict[str, Path]:
    """runs_root의 로그를 보관 폴더에 복사한다. 반환: 보관 id → 원본 폴더."""
    sources: dict[str, Path] = {}
    for config in sorted(runs_root.rglob(CONFIG_FILE)):
        source = config.parent
        if not _event_names(source):
            continue  # 학습 기록 없이 받은 정책 (configs/sim_play.yaml)
        base = source.relative_to(runs_root).as_posix()
        run_id, n = base, 1
        while not _same_run(source, store / "logs" / run_id):
            n += 1
            run_id = f"{base}~{n}"
        target = store / "logs" / run_id
        target.mkdir(parents=True, exist_ok=True)
        for pattern in LOG_PATTERNS:
            for file in source.glob(pattern):
                copy = target / file.name
                # 더 짧아진 원본으로 보관본을 덮지 않는다
                if not copy.exists() or file.stat().st_size > copy.stat().st_size:
                    shutil.copy2(file, copy)
        sources[run_id] = source
    return sources


def _downsample(series: np.ndarray, count: int = CURVE_POINTS) -> dict[int, float]:
    """[step, 값] 배열에서 step 구간마다 마지막 값을 남긴다. 반환: step → 값."""
    if not len(series):
        return {}
    steps = series[:, 0].astype(int)
    buckets = np.minimum(steps * count // max(steps[-1], 1), count - 1)
    last = np.append(buckets[1:] != buckets[:-1], True)
    return dict(zip(steps[last].tolist(), series[last, 1].tolist(), strict=True))


def _flatten(data: dict[str, Any], prefix: str = "") -> dict[str, Any]:
    flat: dict[str, Any] = {}
    for key, value in data.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            flat.update(_flatten(value, f"{name}."))
        else:
            flat[name] = value
    return flat


def dashboard_summary(run_id: str, run_dir: Path) -> dict[str, Any]:
    """보관한 실행 하나를 그래프에 필요한 값으로 줄인다.

    읽기와 요약 값은 실행 히스토리 엑셀과 같은 twintilt.rl.history를 쓴다.
    """
    run = load_run(run_dir)
    scalars = load_scalars(run_dir)
    totals = summarize(run, scalars)
    step_sec = run.config.get("env", {}).get("control_period_sec", 0.05)
    success = _downsample(scalars.get(Tags.TRAIN_SUCCESS_RATE))
    length = _downsample(scalars.get(Tags.TRAIN_EPISODE_LENGTH))
    eval_time = dict(scalars.get(Tags.EVAL_MEAN_TIME_SEC).tolist())
    start, minutes = totals["start_time"], totals["minutes"]
    group = run_id.split("/")[0]
    return {
        "id": run_id,
        "name": run_dir.name,
        "group": "기본" if group in ("mappo", "ppo") else group,
        "algo": run.algo,
        "seed": run.seed,
        "stage": run.stage,
        "envVersion": run.env_version,
        "randomized": run.randomized,
        "startedAt": start.timestamp() if start else None,
        "durationSec": None if minutes is None else minutes * 60,
        "steps": totals["steps"],
        "totalSteps": run.algo_config.get("total_steps"),
        "success": totals["last_train_success"],
        "lengthSec": length[max(length)] * step_sec if length else None,
        "curve": [
            [s, v, length[s] * step_sec] for s, v in success.items() if s in length
        ],
        "evals": [
            {"step": int(s), "success": v, "timeSec": eval_time.get(s)}
            for s, v in scalars.get(Tags.EVAL_SUCCESS_RATE).tolist()
        ],
        "smoothCoef": run.config.get("reward", {}).get("smooth_coef"),
        "gitRev": run.git_rev or None,
        "config": {
            k: v
            for k, v in _flatten(run.config).items()
            if k not in IGNORED_CONFIG_KEYS
        },
    }


def _cached_summary(run_id: str, store: Path) -> dict[str, Any]:
    run_dir = store / "logs" / run_id
    signature = [SUMMARY_VERSION] + sorted(
        [f.name, f.stat().st_size] for f in run_dir.iterdir()
    )
    cache = store / "summaries" / f"{run_id}.json"
    if cache.is_file():
        saved = json.loads(cache.read_text(encoding="utf-8"))
        if saved["signature"] == signature:
            return saved["summary"]
    summary = dashboard_summary(run_id, run_dir)
    _write_json(cache, {"signature": signature, "summary": summary})
    return summary


def _write_json(path: Path, data: Any) -> None:
    """읽는 쪽이 반쯤 쓴 파일을 보지 않게 임시 파일을 만든 뒤 바꾼다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    temp.write_text(
        json.dumps(data, ensure_ascii=False, allow_nan=False), encoding="utf-8"
    )
    temp.replace(path)


def _status(summary: dict[str, Any], source: Path | None) -> str:
    if source is not None:
        newest = max(
            (f.stat().st_mtime for f in source.glob("events.out.tfevents.*")), default=0
        )
        total = summary["totalSteps"]
        if time.time() - newest < RUNNING_WITHIN_SEC and (
            not total or summary["steps"] < total
        ):
            return "run"
    total = summary["totalSteps"]
    return "done" if total and summary["steps"] >= total else "stop"


def _playable(summary: dict[str, Any], source: Path | None) -> bool:
    """시뮬레이션 화면이 재생할 수 있는 best 정책이 runs/에 남아 있는지."""
    if source is None or summary["envVersion"] != ENV_VERSION:
        return False
    best = BEST_CHECKPOINT.get(summary["algo"])
    return best is not None and (source / "checkpoints" / best).is_file()


def config_changes(runs: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """시작 순서대로, 어떤 설정 값이 처음 쓰인 실행.

    실행마다 config.yaml에 담는 항목이 달라서, 없는 항목은 바뀐 것으로 보지 않는다.
    실험 덮어쓰기(experiment_override.*)는 처음 나타난 것도 남긴다.
    """
    changes: list[dict[str, Any]] = []
    seen: dict[str, list[Any]] = {}
    for i, run in enumerate(runs):
        found = []
        for key, value in sorted(run["config"].items()):
            values = seen.setdefault(key, [])
            if value in values:
                continue
            if values:
                found.append(f"{key} {values[0]} → {value}")
            elif i and key.startswith("experiment_override."):
                found.append(f"{key} = {value}")
            values.append(value)
        if found:
            changes.append(
                {
                    "startedAt": run["startedAt"],
                    "name": run["name"],
                    "detail": ", ".join(found),
                }
            )
    return changes


def sync(runs_root: Path, store: Path) -> dict[str, Any]:
    """보관하고 history.json을 다시 쓴다."""
    sources = archive_runs(runs_root, store) if runs_root.is_dir() else {}
    logs = store / "logs"
    ids = sorted(p.parent.relative_to(logs).as_posix() for p in logs.rglob(CONFIG_FILE))
    runs = []
    for run_id in ids:
        summary = _cached_summary(run_id, store)
        source = sources.get(run_id)
        status = _status(summary, source)
        runs.append(
            {**summary, "status": status, "playable": _playable(summary, source)}
        )
    runs.sort(key=lambda run: run["startedAt"] or 0)
    changes = config_changes(runs)
    history = {
        "generatedAt": time.time(),
        "runs": [{k: v for k, v in run.items() if k != "config"} for run in runs],
        "changes": changes,
    }
    _write_json(store / "history.json", history)
    return history


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=REPO_ROOT / "runs")
    parser.add_argument("--store", type=Path, default=DEFAULT_STORE)
    args = parser.parse_args()
    history = sync(args.runs, args.store.expanduser())
    print(f"실행 {len(history['runs'])}건 → {args.store.expanduser() / 'history.json'}")


if __name__ == "__main__":
    main()
