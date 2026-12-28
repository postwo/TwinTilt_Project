"""MuJoCo 화면과 상태를 HTTP로 보낸다 (대시보드의 라이브 트윈, 실물 기록, 정책 재생).

    python scripts/mujoco_bridge.py                 # 정책 재생, http://127.0.0.1:8765
    python scripts/mujoco_bridge.py --checkpoint runs/ppo/env-v3/<실행>/checkpoints/best.zip
    python scripts/mujoco_bridge.py --replay captures/run_real   # 실물 실행 기록 재생
    python scripts/mujoco_bridge.py --live          # 실물의 지금 상태 (라이브 트윈)

정책 재생: 학습한 정책이 학습 환경에서 미로를 푼다. PPO(.zip)와 MAPPO(.pt)를 모두 읽는다.
기본은 configs/sim_play.yaml의 두 정책을 불러와 /control?start=ppo|mappo를 기다린다.
--checkpoint나 환경 변수 TWINTILT_POLICY로 파일을 주면 그 정책 하나를 바로 시작한다. 물리는 학습 환경(가상 짐벌)이 계산하고, 팔은 IK로 따라간다.

기록 재생: run_real이 남긴 관절각·IMU 기울기·카메라 공 위치를 그대로 그린다. 물리를 계산하지 않는다.

라이브 트윈: 로봇 쪽 프로그램이 보내는 관절각·그리퍼·기울기·공 위치를 그대로 그린다
(메시지 형식은 twintilt/sim/live_twin.py). 신호가 없으면 마지막 모습에서 멈춘다.

- /view.mjpg  FR5 두 팔과 판 (시점은 /camera?tilt=&spin=&zoom=&target=board|grip_l|grip_r)
- /top.mjpg   판을 위에서 본 화면
- /real.mjpg  그때 찍은 실제 카메라 영상 (기록 재생에서 영상이 있는 판만)
- /state      판 기울기, 공 위치, 관절각 (JSON)
- /episodes   기록 목록 (JSON, 기록 재생에서만)
- /control    기록 재생 조작: ?episode=<실행>/<번호>, ?t=<초>, ?paused=0|1
              정책 재생 조작: ?start=ppo|mappo, ?run=<algo>/env-v<N>/<실행>, ?follow=<같은 형식>, ?stop=1

실물 로봇에는 아무것도 보내지 않는다. 화면을 보는 쪽이 없으면 멈춘다.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from collections import deque
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np

from twintilt.envs.env_multi import AGENTS
from twintilt.rl.playback import (
    PolicyEpisodes,
    TrainingEpisodes,
    find_run_policy,
    last_checkpoint,
    load_play_config,
)
from twintilt.sim.fr5_mirror import DualArmMirror, RealArmMirror
from twintilt.sim.fr5_render import CAMERA_TARGETS, MirrorRenderer
from twintilt.sim.live_twin import LIVE_PORT, LiveMirror, LiveReceiver, LiveSample
from twintilt.sim.maze_gen import REAL_MAZE
from twintilt.sim.maze_model import ball_pos_board_m, load_maze
from twintilt.sim.real_replay import ReplayPlayer, find_episodes

HISTORY_SEC = 10.0
IDLE_AFTER_SEC = 3.0


class PolicySource:
    """학습한 정책의 시뮬레이션. state는 MujocoState에 play를 더한 SimState다.

    start를 받을 때까지 판을 수평으로 두고 기다린다. stop을 받으면 그 자리에서 멈춘다.
    """

    def __init__(
        self,
        players: dict[str, PolicyEpisodes],
        errors: dict[str, str] | None = None,
        autostart: bool = False,
    ) -> None:
        """
        Args:
            players: 알고리즘 → 정책.
            errors: 알고리즘 → 정책을 불러오지 못한 까닭.
            autostart: 기다리지 않고 첫 정책을 바로 시작한다.
        """
        self.players, self.errors = players, errors or {}
        self.maze = load_maze(REAL_MAZE)
        # 학습 기록에서 고른 실행 (runs/ 아래 경로). 두 정책에 더해 하나만 둔다
        self.picked: str | None = None
        # 따라갈 학습이 첫 정책을 저장하기를 기다리는 파일
        self._waiting: Path | None = None
        self.name = ", ".join(player.run for player in players.values()) or "정책 없음"
        self.period = next((p.period for p in players.values()), 0.05)
        self.mirror = DualArmMirror(self.maze)
        self.images: dict[str, bytes] = {}
        self.algo: str | None = None
        self.running = False
        # HTTP 스레드의 조작과 시뮬레이션 스레드의 스텝이 겹치지 않게 한다
        self._lock = threading.Lock()
        self._clear()
        if autostart:
            self.start(next(iter(players)))

    def _clear(self) -> None:
        self.t = 0.0
        self.history: deque[dict[str, float]] = deque(
            [{"pitch": 0.0, "roll": 0.0}] * 2,
            maxlen=int(HISTORY_SEC / self.period) + 1,
        )

    def control(self, query: dict[str, list[str]]) -> None:
        """?start=<policies의 키>, ?run=<runs/ 아래 실행 경로>(best를 시작), ?follow=<실행 경로>(학습을 따라감) 또는 ?stop=1.

        Raises:
            KeyError: 불러오지 못한 정책일 때.
            ValueError: 모르는 조작일 때.
        """
        if "start" in query:
            self.start(query["start"][0])
        elif "run" in query:
            self.pick(query["run"][0])
        elif "follow" in query:
            self.follow(query["follow"][0])
        elif "stop" in query:
            with self._lock:
                self.running, self._waiting = False, None
        else:
            raise ValueError(f"모르는 조작입니다: {sorted(query)}")

    def pick(self, run: str) -> None:
        """학습한 실행의 best 정책을 불러와 시작한다. 실패하면 까닭을 errors에 남긴다."""
        with self._lock:
            self._clear_picked(run)
            self._play(
                run,
                lambda: PolicyEpisodes(find_run_policy(run), load_play_config()[1]),
            )

    def follow(self, run: str) -> None:
        """학습 중인 실행을 따라간다. 첫 정책이 저장될 때까지 기다린다.

        Raises:
            ValueError: 실행 경로의 형식이 아닐 때.
        """
        file = last_checkpoint(run)
        with self._lock:
            self._clear_picked(run)
            self._waiting = file

    def _clear_picked(self, run: str) -> None:
        if self.picked is not None:
            self.players.pop(self.picked, None)
            self.errors.pop(self.picked, None)
        self.picked, self._waiting = run, None
        self.algo, self.running = None, False
        self._clear()

    def _play(self, run: str, load: Callable[[], PolicyEpisodes]) -> None:
        try:
            self.players[run] = load()
        except (OSError, ValueError) as error:
            self.errors[run] = str(error)
        else:
            self.algo, self.running = run, True

    def start(self, algo: str) -> None:
        with self._lock:
            self.players[algo].restart()
            self.algo, self.running, self._waiting = algo, True, None
            self._clear()

    def step(self) -> dict:
        with self._lock:
            return self._step()

    def _training(self) -> dict | None:
        """따라가는 학습의 진행. 첫 정책을 기다리는 동안 step은 None이다."""
        if self._waiting is not None:
            return {"run": self.picked, "step": None, "level": None}
        player = self.players.get(self.algo)
        if not isinstance(player, TrainingEpisodes):
            return None
        return {
            "run": self.algo,
            "step": player.global_step,
            "level": player.level.label,
        }

    def _step(self) -> dict:
        if self._waiting is not None and self._waiting.is_file():
            file, self._waiting = self._waiting, None
            self._play(self.picked, lambda: TrainingEpisodes(file))
        player = self.players[self.algo] if self.algo else None
        if player is not None and player.maze != self.maze:
            # 1·2단계만 학습한 정책은 미로가 다르다. simulate가 새 모델로 렌더러를 다시 만든다
            self.maze = player.maze
            self.mirror = DualArmMirror(self.maze)
        if player is None:
            tilt_rad, velocity = np.zeros(2), (0.0, 0.0)
            position = (*self.maze.start_m, self.maze.ball_radius_m)
        else:
            core = player.env.core
            if self.running:
                player.step()
                self.t += self.period
                self.history.append(_tilt(core.tilt_rad()))
            tilt_rad, velocity = core.tilt_rad(), core.ball_vel_mps()
            position = ball_pos_board_m(core.data)
        joints = self.mirror.update(tilt_rad, position)
        ball = {"x": float(position[0]) * 1000, "y": float(position[1]) * 1000}
        return {
            "t": self.t,
            **_tilt(tilt_rad),
            "ball": ball,
            "velocity": {
                "x": float(velocity[0]) * 1000,
                "y": float(velocity[1]) * 1000,
            },
            "simBall": ball,
            "episodeTime": player.env.core.step_count * self.period if player else 0.0,
            "joints": _joints(np.array([joints[arm] for arm in AGENTS])),
            "history": list(self.history),
            "run": player.run if player else "",
            "stage": player.stage if player else 0,
            "episodes": player.episodes if player else 0,
            "successes": player.successes if player else 0,
            "play": {
                "algo": self.algo,
                "running": self.running,
                "training": self._training(),
                "lastSec": player.last_episode_sec if player else None,
                "actionScale": player.action_scale if player else None,
                "policies": {
                    **{algo: {"run": p.run} for algo, p in self.players.items()},
                    **{algo: {"error": text} for algo, text in self.errors.items()},
                },
            },
        }


def load_policies() -> PolicySource:
    """configs/sim_play.yaml의 정책들. 불러오지 못한 정책은 까닭만 남긴다."""
    files, action_scale = load_play_config()
    players, errors = {}, {}
    for algo, file in files.items():
        try:
            players[algo] = PolicyEpisodes(file, action_scale)
        except (OSError, ValueError) as error:
            errors[algo] = str(error)
            print(f"{algo}: {error}", file=sys.stderr, flush=True)
    return PolicySource(players, errors)


class ReplaySource:
    """실물 실행 기록. state는 MujocoState에 replay를 더한 ReplayState다."""

    period = 0.05

    def __init__(self, root: Path) -> None:
        self.player = ReplayPlayer(root, self.period)
        self.name = str(root)
        self.maze = load_maze(REAL_MAZE)
        self.mirror = RealArmMirror(self.maze)
        # 렌더링하지 않고 그대로 보낼 화면. step이 채운다
        self.images: dict[str, bytes] = {}
        # HTTP 스레드의 조작과 재생 스레드의 스텝이 겹치지 않게 한다
        self._lock = threading.Lock()

    def episodes(self) -> list[dict]:
        return [
            {
                "key": item.key,
                "run": item.run,
                "number": item.number,
                "outcome": item.outcome,
                "success": item.success,
                "duration": item.duration_sec,
            }
            for item in find_episodes(self.player.root)
        ]

    def control(self, query: dict[str, list[str]]) -> None:
        """
        Raises:
            KeyError: 없는 판일 때.
            ValueError: 값이 숫자가 아니거나 기록을 읽지 못할 때.
        """
        with self._lock:
            if "episode" in query:
                self.player.select(query["episode"][0])
            if "t" in query:
                t = float(query["t"][0])
                if not math.isfinite(t):
                    raise ValueError(f"시각이 숫자가 아닙니다: {t}")
                self.player.seek(t)
            if "paused" in query:
                if query["paused"][0] == "1":
                    self.player.paused = True
                else:
                    self.player.resume()

    def step(self) -> dict:
        with self._lock:
            player = self.player
            sample = player.step()
            photo = player.camera_jpeg()
            episode, t, paused = player.episode, player.t, player.paused
            end = player.recording.end_sec
            history = player.recording.tilt_history_rad(t, HISTORY_SEC, self.period)
        self.images = {"real": photo} if photo else {}
        x, y = (float(value) for value in sample.ball_mm)
        vx, vy = (float(value) for value in sample.ball_vel_mmps)
        drop, measured = self.mirror.drop, sample.ball_mm / 1000
        drawn = drop.update(t, measured if sample.ball_seen else None)
        self.mirror.show_ball(drawn is not None or not drop.dropped)
        if drawn is None:  # 가려진 공은 마지막 위치에 둔다
            drawn = np.array([*measured, self.maze.ball_radius_m])
        self.mirror.update(sample.joints_rad, sample.tilt_rad, drawn)
        ball = {"x": x, "y": y}
        return {
            "t": t,
            **_tilt(sample.tilt_rad),
            "ball": ball,
            "velocity": {"x": vx, "y": vy},
            "simBall": ball,
            # 판이 끝난 뒤 수평으로 되돌리는 동안에는 멈춘다
            "episodeTime": min(t, episode.duration_sec),
            "joints": _joints(sample.joints_rad),
            "history": [_tilt(row) for row in history],
            "run": episode.run,
            "stage": 3,
            "episodes": 1,
            "successes": int(episode.success),
            "replay": {
                "key": episode.key,
                "number": episode.number,
                "outcome": episode.outcome,
                "success": episode.success,
                "duration": episode.duration_sec,
                "end": end,
                "paused": paused,
                "video": photo is not None,
            },
        }


class LiveSource:
    """실물의 지금 상태. state는 MujocoState에 live를 더한 LiveState다."""

    period = 0.05

    def __init__(self, port: int, allow_from: str | None = None) -> None:
        """
        Raises:
            OSError: 포트를 다른 브리지가 쓰고 있을 때.
            ValueError: allow_from이 IPv4 주소가 아닐 때.
        """
        self.receiver = LiveReceiver(port, allow_from)
        self.name = f"udp:{self.receiver.port}"
        self.mirror = LiveMirror(load_maze(REAL_MAZE))
        self.images: dict[str, bytes] = {}
        self.history: deque[dict[str, float]] = deque(
            [{"pitch": 0.0, "roll": 0.0}] * 2,
            maxlen=int(HISTORY_SEC / self.period) + 1,
        )
        self.t = 0.0

    def step(self) -> dict:
        self.t += self.period
        mirror, sample = self.mirror, self.receiver.latest()
        photo = self.receiver.latest_photo()
        self.images = {"real": photo} if photo else {}
        if sample:
            mirror.apply(sample)
            self.history.append(_tilt(mirror.tilt_rad))
        else:
            mirror.signal_lost()
        seen = sample is not None and sample.ball_mm is not None
        x, y = map(float, sample.ball_mm) if seen else (0.0, 0.0)
        vx, vy = map(float, sample.ball_vel_mmps) if seen else (0.0, 0.0)
        imu = sample is not None and sample.tilt_rad is not None
        return {
            "t": self.t,
            **_tilt(mirror.tilt_rad),
            "ball": {"x": x, "y": y},
            "velocity": {"x": vx, "y": vy},
            "simBall": {"x": x, "y": y},
            "episodeTime": (sample and sample.episode_sec) or 0.0,
            "joints": _joints(mirror.joints_rad),
            "history": list(self.history),
            "run": sample.source if sample else "",
            "stage": 3,
            "episodes": 0,
            "successes": 0,
            "live": {
                "connected": sample is not None,
                "arms": sample is not None and sample.joints_rad is not None,
                "held": mirror.held,
                "grippers": _grippers(sample),
                "ballSeen": seen,
                "camera": photo is not None,
                "tiltFrom": "imu" if imu else "joints",
                "running": sample is not None and sample.episode_sec is not None,
                "error": self.receiver.last_error,
            },
        }


def _grippers(sample: LiveSample | None) -> dict[str, dict] | None:
    """대시보드의 L, R → 열린 정도 [%]와 물었는지."""
    if sample is None or sample.gripper_pct is None:
        return None
    pairs = zip(("L", "R"), sample.gripper_pct, sample.holding, strict=True)
    return {side: {"pct": float(pct), "held": held} for side, pct, held in pairs}


def _tilt(tilt_rad: np.ndarray) -> dict[str, float]:
    pitch, roll = np.degrees(tilt_rad)
    return {"pitch": float(pitch), "roll": float(roll)}


def _joints(joints_rad: np.ndarray) -> dict[str, list[float]]:
    """(2,6) arm_l, arm_r [rad] → 대시보드의 L, R [deg]."""
    return dict(zip(("L", "R"), np.degrees(joints_rad).tolist(), strict=True))


class Frames:
    """시뮬레이션 스레드가 쓰고 HTTP 스레드가 읽는 최신 화면·상태와 시점."""

    def __init__(self) -> None:
        self.changed = threading.Condition()
        self.seq = 0
        self.images: dict[str, bytes] = {}
        self.state: dict = {}
        self.camera = {"tilt": 52.0, "spin": -28.0, "zoom": 0.78}
        self.target = "board"
        self.last_request = time.monotonic()

    def publish(self, images: dict[str, bytes], state: dict) -> None:
        with self.changed:
            self.seq += 1
            self.images, self.state = images, state
            self.changed.notify_all()

    def wait_newer(self, seq: int) -> int:
        """seq보다 새 화면이 나올 때까지 (최대 1초) 기다리고 지금 번호를 돌려준다."""
        self.last_request = time.monotonic()
        with self.changed:
            self.changed.wait_for(lambda: self.seq > seq, timeout=1.0)
            return self.seq


def simulate(source: PolicySource | ReplaySource | LiveSource, frames: Frames) -> None:
    """실시간 속도로 진행하며 화면을 만든다. 렌더러를 쓰므로 한 스레드에서만 부른다."""
    renderer = MirrorRenderer(source.mirror)
    # 브리지를 다시 띄우면 바뀐다. 화면은 이 값으로 영상을 다시 연결한다
    instance = time.time_ns() // 1_000_000
    next_tick = time.monotonic()
    while True:
        if time.monotonic() - frames.last_request > IDLE_AFTER_SEC and frames.seq:
            time.sleep(0.1)
            next_tick = time.monotonic()
            continue
        state = {"instance": instance, **source.step()}
        if source.mirror is not renderer.mirror:
            renderer.close()
            renderer = MirrorRenderer(source.mirror)
        frames.publish(
            renderer.render(frames.camera, frames.target) | source.images, state
        )
        next_tick += source.period
        delay = next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_tick = time.monotonic()


def make_handler(
    frames: Frames, source: PolicySource | ReplaySource | LiveSource
) -> type[BaseHTTPRequestHandler]:
    replay = source if isinstance(source, ReplaySource) else None
    control = None if isinstance(source, LiveSource) else source.control

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            url = urlsplit(self.path)
            name = url.path.strip("/")
            if name == "state":
                frames.wait_newer(0)
                self._send("application/json", json.dumps(frames.state).encode())
            elif name in ("view.mjpg", "top.mjpg", "real.mjpg"):
                self._stream(name.split(".")[0])
            elif name == "camera":
                self._set_camera(parse_qs(url.query))
            elif name == "episodes" and replay:
                self._send("application/json", json.dumps(replay.episodes()).encode())
            elif name == "control" and control:
                self._control(parse_qs(url.query))
            else:
                self.send_error(404)

        def _send(self, content_type: str, body: bytes) -> None:
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _set_camera(self, query: dict[str, list[str]]) -> None:
            try:
                values = {key: float(query[key][0]) for key in frames.camera}
            except (KeyError, ValueError):
                values = None
            target = query.get("target", ["board"])[0]
            finite = values is not None and all(map(math.isfinite, values.values()))
            if not finite or target not in CAMERA_TARGETS:
                self.send_error(400)
                return
            frames.camera, frames.target = values, target
            self._send("text/plain", b"ok")

        def _control(self, query: dict[str, list[str]]) -> None:
            try:
                control(query)
            except (KeyError, ValueError) as error:
                print(f"조작 실패: {error}", file=sys.stderr, flush=True)
                self.send_error(400)
                return
            self._send("text/plain", b"ok")

        def _stream(self, image: str) -> None:
            self.send_response(200)
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seq = 0
            try:
                while True:
                    seq = frames.wait_newer(seq)
                    body = frames.images.get(image)
                    if body:
                        head = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(body)}\r\n\r\n"
                        self.wfile.write(head.encode() + body + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *args: object) -> None:
            pass

    return Handler


def _exit_when_stdin_closes() -> None:
    sys.stdin.buffer.read()
    os._exit(0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--checkpoint",
        type=Path,
        default=os.environ.get("TWINTILT_POLICY") or None,
        help="정책 파일(.zip, .pt). 기본: TWINTILT_POLICY, 없으면 configs/sim_play.yaml",
    )
    parser.add_argument(
        "--live",
        type=int,
        nargs="?",
        const=LIVE_PORT,
        help=f"정책 대신 실물의 지금 상태를 이 UDP 포트에서 받는다 (기본 {LIVE_PORT})",
    )
    parser.add_argument(
        "--live-from",
        default=os.environ.get("TWINTILT_LIVE_FROM") or None,
        help="--live에서 신호를 받을 다른 PC의 IP. 기본: TWINTILT_LIVE_FROM, 없으면 이 PC에서만",
    )
    parser.add_argument(
        "--replay",
        type=Path,
        help="정책 대신 재생할 실물 기록 폴더 (captures/run_real)",
    )
    parser.add_argument("--port", type=int, default=8765, help="0이면 빈 포트")
    parser.add_argument(
        "--exit-with-stdin", action="store_true", help="표준 입력이 닫히면 끝낸다"
    )
    args = parser.parse_args()
    try:
        if args.live is not None:
            source = LiveSource(args.live, args.live_from)
        elif args.replay:
            source = ReplaySource(args.replay)
        elif args.checkpoint:
            player = PolicyEpisodes(args.checkpoint)
            source = PolicySource({player.algo: player}, autostart=True)
        else:
            source = load_policies()
    except (OSError, ValueError) as error:
        raise SystemExit(str(error)) from error
    frames = Frames()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(frames, source))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    if args.exit_with_stdin:
        threading.Thread(target=_exit_when_stdin_closes, daemon=True).start()
    print(f"PORT {server.server_address[1]} {source.name}", flush=True)
    simulate(source, frames)


if __name__ == "__main__":
    main()
