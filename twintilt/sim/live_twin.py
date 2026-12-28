"""실물의 지금 상태를 받아 MuJoCo 모델을 그대로 움직인다 (대시보드의 라이브 트윈).

로봇 쪽 프로그램이 UDP로 JSON 메시지를 보낸다. 기본은 이 PC 안(127.0.0.1)에서만 받는다. 보내는 쪽은 받는 쪽을 기다리지 않는다.

    {"source": "run_real",                        보내는 프로그램 이름
     "joints_deg": [[J1..J6], [J1..J6]],          arm_l, arm_r. 팔을 읽지 못하면 null
     "gripper_pct": [l, r],                       100이 완전히 열림. 팔을 읽지 못하면 null
     "holding": [l, r],                           그리퍼가 물체를 물었는지 (SDK gripper_motiondone == 2)
     "tilt_deg": [pitch, roll],                   IMU 기울기. 없으면 null (관절각으로 계산한다)
     "ball": {"x", "y", "vx", "vy"},              판 좌표 [mm], [mm/s]. 공이 안 보이면 null
     "episode_sec": 3.2}                          정책이 푸는 중이면 지난 시간, 아니면 null

카메라 화면은 같은 포트로 JPEG 그대로 온다 (run_real과 live_camera가 보낸다).
live_camera의 메시지에는 공만 있고, 팔을 보내는 plate_ctl의 메시지와 합쳐 쓴다.
여기서 로봇으로 보내는 것은 없다.
"""

from __future__ import annotations

import ipaddress
import json
import math
import socket
import time
from dataclasses import dataclass, replace

import numpy as np
import twintilt_core

from twintilt.sim.fr5_mirror import (
    REAL_LEVEL_JOINTS_DEG,
    SEAT_JOINTS_DEG,
    RealArmMirror,
)
from twintilt.sim.maze_model import Maze

LIVE_PORT = 8766
STALE_SEC = 1.0
CAMERA_SOURCE = "live_camera"
JPEG_START = b"\xff\xd8"


@dataclass(frozen=True)
class LiveSample:
    """메시지 하나. 없는 값은 None이다."""

    source: str
    joints_rad: np.ndarray | None  # (2,6) arm_l, arm_r
    gripper_pct: np.ndarray | None  # (2,)
    holding: tuple[bool, bool]
    tilt_rad: np.ndarray | None  # (2,) IMU pitch, roll
    ball_mm: np.ndarray | None  # (2,)
    ball_vel_mmps: np.ndarray | None  # (2,)
    episode_sec: float | None


def parse_message(body: bytes) -> LiveSample:
    """
    Raises:
        ValueError: JSON이 아니거나 값의 모양이 다를 때.
    """
    try:
        data = json.loads(body)
        ball = data.get("ball")
        joints = _numbers(data.get("joints_deg"), (2, 6))
        gripper = _numbers(data.get("gripper_pct"), (2,))
        tilt = _numbers(data.get("tilt_deg"), (2,))
        left, right = data.get("holding") or (False, False)
        episode = _numbers(data.get("episode_sec"), ())
        return LiveSample(
            source=str(data["source"]),
            joints_rad=None if joints is None else np.radians(joints),
            gripper_pct=gripper,
            holding=(bool(left), bool(right)),
            tilt_rad=None if tilt is None else np.radians(tilt),
            ball_mm=_numbers(ball and [ball["x"], ball["y"]], (2,)),
            ball_vel_mmps=_numbers(ball and [ball["vx"], ball["vy"]], (2,)),
            episode_sec=None if episode is None else float(episode),
        )
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f"라이브 메시지 형식이 다릅니다: {error!r}") from error


def _numbers(value: object, shape: tuple[int, ...]) -> np.ndarray | None:
    if value is None:
        return None
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"{shape} 모양의 숫자가 아닙니다: {value}")
    return array


class LiveReceiver:
    """가장 새 메시지만 남긴다. 형식이 다른 메시지는 버리고 last_error에 적는다."""

    def __init__(self, port: int = LIVE_PORT, allow_from: str | None = None) -> None:
        """
        Args:
            allow_from: 신호를 보내는 다른 PC의 IPv4 주소. 주면 그 PC와 이 PC의 신호만 받고,
                없으면 이 PC 안에서만 받는다.

        Raises:
            ValueError: allow_from이 IPv4 주소가 아닐 때.
            OSError: 포트를 다른 프로그램이 쓰고 있을 때.
        """
        self._allowed = {"127.0.0.1"}
        if allow_from:
            self._allowed.add(str(ipaddress.IPv4Address(allow_from)))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(("0.0.0.0" if allow_from else "127.0.0.1", port))
        self._socket.setblocking(False)
        self.port: int = self._socket.getsockname()[1]
        self.last_error: str | None = None
        self._sample: LiveSample | None = None
        self._received = -math.inf
        self._camera: LiveSample | None = None
        self._camera_received = -math.inf
        self._photo = b""
        self._photo_received = -math.inf

    def latest(self) -> LiveSample | None:
        """마지막 메시지. 받은 지 STALE_SEC가 지났으면 None."""
        while True:
            try:
                body, (sender, _) = self._socket.recvfrom(65536)
            except BlockingIOError:
                break
            if sender not in self._allowed:
                continue
            if body.startswith(JPEG_START):
                self._photo, self._photo_received = body, time.monotonic()
                continue
            try:
                sample = parse_message(body)
            except ValueError as error:
                self.last_error = str(error)
                continue
            self.last_error = None
            if sample.source == CAMERA_SOURCE:
                self._camera, self._camera_received = sample, time.monotonic()
            else:
                self._sample, self._received = sample, time.monotonic()
        now = time.monotonic()
        if self._sample is None or now - self._received >= STALE_SEC:
            return None
        camera = self._camera
        if self._sample.ball_mm is None and now - self._camera_received < STALE_SEC:
            return replace(
                self._sample, ball_mm=camera.ball_mm, ball_vel_mmps=camera.ball_vel_mmps
            )
        return self._sample

    def latest_photo(self) -> bytes | None:
        """마지막 카메라 화면 (JPEG). 받은 지 STALE_SEC가 지났으면 None. latest가 읽어 둔 것을 준다."""
        fresh = time.monotonic() - self._photo_received < STALE_SEC
        return self._photo if fresh else None

    def close(self) -> None:
        self._socket.close()


class LiveMirror(RealArmMirror):
    """실물처럼 판을 잡으면 손을 따라 움직이고, 놓으면 놓은 자리에 둔다.

    판을 잡지 않은 동안 판의 위치는 재지 않는다. 신호가 새로 들어올 때 판을 잡고 있지 않으면
    기본 위치(seat, SEAT_JOINTS_DEG)에 수평으로 놓여 있다고 본다.
    """

    # 잡기 시작할 때 손이 판의 손잡이에서 이만큼 안에 있으면 그 자리에서 문 것으로 본다
    GRASP_RANGE_M = 0.02
    # 실물 그리퍼가 손잡이(폭 37 mm)를 물었을 때의 열린 정도 (12.16, 12.26 실측 86~87)
    GRIP_PCT = 87.0

    def __init__(self, maze: Maze) -> None:
        super().__init__(maze)
        self._finger_qadr = [
            [
                self.model.joint(f"{arm}_finger_{side}").qposadr[0]
                for side in ("left", "right")
            ]
            for arm in ("arm_l", "arm_r")
        ]
        self._finger_stroke = self.model.joint("arm_l_finger_left").range[1]
        self.held = False
        status, level = self._ik.solve(np.zeros(2), np.radians(REAL_LEVEL_JOINTS_DEG))
        if status != "ok":
            raise ValueError(f"실측 배치의 IK 실패 ({status})")
        self.joints_rad = np.radians(SEAT_JOINTS_DEG)
        self._board = (self.seat, np.eye(3))  # 위치, 회전
        self._nominal = self._hands_to_board(level, np.eye(3))
        self._offsets = self._nominal
        self._board_known = False
        self._set_fingers(np.full(2, self.GRIP_PCT))
        self._draw(None)  # 신호가 오기 전: 판을 문 자리의 두 팔, 공 없음

    @property
    def tilt_rad(self) -> np.ndarray:
        """그린 판의 (pitch, roll). 판 윗면의 법선에서 구한다."""
        x, y, z = self._board[1][:, 2]
        return np.array([math.atan2(x, z), math.asin(np.clip(y, -1.0, 1.0))])

    def apply(self, sample: LiveSample, now: float | None = None) -> None:
        """now는 공이 출구로 빠지는 모습을 그릴 때 쓰는 시각 [s]. 없으면 지금."""
        if sample.joints_rad is not None:
            self.joints_rad = sample.joints_rad
        if sample.gripper_pct is not None:
            self._set_fingers(sample.gripper_pct)
        held = sample.joints_rad is not None and all(sample.holding)
        if held and not self.held:
            self._offsets = self._grasp_offsets()
        self.held = held
        if held:
            if sample.tilt_rad is not None:
                rotation = twintilt_core.board_rotation(sample.tilt_rad)
            else:
                rotation = self._rotation_from_hands()
            center = self.hand_positions(self.joints_rad).mean(axis=0)
            self._board = (center - rotation @ self._grip_center, rotation)
        elif sample.joints_rad is not None and not self._board_known:
            self._board = (self.seat, np.eye(3))
        self._board_known |= sample.joints_rad is not None
        ball = None if sample.ball_mm is None else sample.ball_mm / 1000
        self._draw(self.drop.update(time.monotonic() if now is None else now, ball))

    def signal_lost(self) -> None:
        """신호가 끊겼다. 그동안 판을 옮겼을 수 있으므로, 다시 들어오면 판의 자리를 새로 정한다."""
        self._board_known = False

    def _set_fingers(self, pct: np.ndarray) -> None:
        closed = 1.0 - np.clip(pct, 0.0, 100.0) / 100.0
        self.data.qpos[self._finger_qadr] = (closed * self._finger_stroke)[:, None]

    def _draw(self, ball: np.ndarray | None) -> None:
        self.show_ball(ball is not None)
        self._place(
            self.joints_rad, *self._board, np.zeros(3) if ball is None else ball
        )

    def _hand_rotations(self, joints_rad: np.ndarray) -> list[np.ndarray]:
        return [
            (mount @ self._ik.forward_kinematics(angles))[:3, :3]
            for mount, angles in zip(self._mounts.values(), joints_rad, strict=True)
        ]

    def _hands_to_board(self, joints_rad: np.ndarray, board: np.ndarray) -> list:
        """손마다 손 좌표에서 본 판의 회전."""
        return [hand.T @ board for hand in self._hand_rotations(joints_rad)]

    def _grasp_offsets(self) -> list[np.ndarray]:
        """잡은 순간의 손과 판의 방향 관계. 판에서 먼 곳이면 (이미 든 채로 화면을 켰을 때) 도면 값."""
        position, rotation = self._board
        grip = position + rotation @ self._grip_center
        center = self.hand_positions(self.joints_rad).mean(axis=0)
        if np.linalg.norm(center - grip) > self.GRASP_RANGE_M:
            return self._nominal
        return self._hands_to_board(self.joints_rad, rotation)

    def _rotation_from_hands(self) -> np.ndarray:
        """두 손이 말하는 판 회전의 평균 (합에 가장 가까운 회전)."""
        hands = self._hand_rotations(self.joints_rad)
        total = sum(
            hand @ offset for hand, offset in zip(hands, self._offsets, strict=True)
        )
        u, _, vt = np.linalg.svd(total)
        return u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
