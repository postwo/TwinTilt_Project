"""판 자세와 공 위치를 FR5 두 팔 모델에 그대로 옮긴다 (mj_forward만, 물리 계산 없음).

- DualArmMirror: 학습 환경의 판 기울기를 받고, 팔은 IK로 따라간다. 팔 배치는 모델 제안값이다.
- RealArmMirror: 실물에서 잰 관절각과 판 기울기를 그대로 그린다. 팔 배치는 실측값이다.
"""

from __future__ import annotations

from functools import cache
from pathlib import Path

import mujoco
import numpy as np
import twintilt_core

from twintilt.sim.exit_drop import ExitDrop
from twintilt.sim.fr5_model import ARMS, build_dual_spec
from twintilt.sim.maze_model import BOARD_BODY, REPO_ROOT, Maze
from twintilt.sim.mirror_theme import add_theme_assets, apply_theme

# 실물 배치에서는 판이 베이스 밑면과 거의 같은 높이라, 바닥을 내리고 베이스 아래에 받침을 그린다 (표시용)
REAL_GROUND_DROP_M = 0.15

# 실물은 그리퍼 몸체 아랫면이 손잡이 윗면보다 5 mm 위에 있다 (2026-12-26 사진과 실측).
# 몸체 아랫면은 플랜지에서 122 mm, 로봇의 TCP는 150 mm, 손잡이 두께는 10 mm이므로 TCP는 손잡이 중심보다
# 150 - (122 + 5 + 5) = 18 mm 아래에 있다. 표시용이다: IK 설정(IkControllerConfig.real)은 TCP를 손잡이 중심으로 본다
REAL_TCP_BELOW_GRIP_M = 0.018

# 판을 내려놓는 받침 테이블 (표시용). 높이는 판이 놓이는 자리에서 정해진다. 크기와 모양은 실물에서 재지 않았다.
# 폭(x)은 판보다 좁게 둔다: 손잡이를 무는 손가락이 판 바로 옆에서 판 밑면보다 조금 아래까지 내려온다
TABLE_HALF_SIZE_M = (0.14, 0.18)
TABLE_TOP_THICKNESS_M = 0.015
TABLE_LEG_HALF_M = 0.01

# 그리퍼 몸체 메시에서 이 높이부터 아랫면까지가 은색 금속 블록이다 (메시 좌표의 z)
GRIPPER_BLOCK_Z_M = 0.0895


def build_mirror_model(
    maze: Maze,
    mounts: dict[str, np.ndarray] | None = None,
    seat: np.ndarray | None = None,
) -> mujoco.MjModel:
    """두 팔 모델에 화면용 공(mocap)·출구 표시·대시보드 색을 더한다.

    mounts: 팔 → (4,4) 월드에서 본 베이스. 없으면 모델의 배치를 그대로 쓴다.
    seat: 내려놓은 판의 위치 (3,) [m]. 주면 그 아래에 받침 테이블을 그린다.
    """
    spec = build_dual_spec(maze)
    if mounts is not None:
        _move_arms(spec, mounts)
    if seat is not None:
        _add_table(spec, seat)
    spec.body(BOARD_BODY).add_geom(
        name="exit_marker",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[maze.exit_radius_m, 0.0005, 0],
        pos=[maze.exit_m[0], maze.exit_m[1], 0.0005],
        contype=0,
        conaffinity=0,
    )
    spec.worldbody.add_body(name="ball", mocap=True).add_geom(
        name="ball",
        size=[maze.ball_radius_m, 0, 0],
        contype=0,
        conaffinity=0,
    )
    _split_gripper_block(spec)
    add_theme_assets(spec)
    model = spec.compile()
    apply_theme(model)
    return model


def _split_gripper_block(spec: mujoco.MjSpec) -> None:
    """그리퍼 몸체 메시를 검은 몸체와 은색 블록으로 나눈다. 메시 하나에는 색을 하나만 줄 수 있다."""
    for arm in ARMS:
        body = spec.geom(f"{arm}_g_mesh")
        path = REPO_ROOT / "assets/mjcf/meshes/fr5" / spec.mesh(body.meshname).file
        for name, (vertices, faces) in _gripper_parts(path).items():
            spec.add_mesh(
                name=f"{arm}_gripper_{name}",
                uservert=vertices.ravel(),
                userface=faces.ravel(),
                inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL,  # 닫힌 면이 아니다
            )
        body.meshname = f"{arm}_gripper_body"
        spec.body(f"{arm}_gripper").add_geom(
            name=f"{arm}_g_block",
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=f"{arm}_gripper_block",
            pos=body.pos,
            quat=(0, 0, 0, 1),  # g_mesh와 같은 z축 180도
            group=body.group,
            contype=0,
            conaffinity=0,
            density=0,
        )


@cache
def _gripper_parts(path: Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """그리퍼 몸체의 이진 STL → 부분마다 (꼭짓점 (N,3) [m], 삼각형의 꼭짓점 번호)."""
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("_", "<u2")])
    triangles = np.fromfile(path, dtype=record, offset=84)["vertices"].astype(float)
    block = triangles[:, :, 2].min(axis=1) > GRIPPER_BLOCK_Z_M - 1e-5
    return {
        name: np.unique(part.reshape(-1, 3), axis=0, return_inverse=True)
        for name, part in (("body", triangles[~block]), ("block", triangles[block]))
    }


def _move_arms(spec: mujoco.MjSpec, mounts: dict[str, np.ndarray]) -> None:
    """두 팔을 mounts로 옮기고 바닥과 받침을 맞춘다."""
    ground_z = min(pose[2, 3] for pose in mounts.values()) - REAL_GROUND_DROP_M
    spec.geom("ground").pos = [0, 0, ground_z]
    for arm, pose in mounts.items():
        frame = spec.frame(f"{arm}_mount")
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, pose[:3, :3].reshape(9))
        frame.pos, frame.quat = pose[:3, 3], quat
        frame.alt.type = mujoco.mjtOrientation.mjORIENTATION_QUAT  # xml의 euler를 끈다
        half_height = (pose[2, 3] - ground_z) / 2
        spec.worldbody.add_geom(
            name=f"pedestal_{arm}",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[0.09, half_height, 0],
            pos=[pose[0, 3], pose[1, 3], ground_z + half_height],
            contype=0,
            conaffinity=0,
        )


def _add_table(spec: mujoco.MjSpec, seat: np.ndarray) -> None:
    """윗면이 내려놓은 판의 밑면에 닿는 테이블. 상판과 다리 네 개."""
    floor = spec.geom("board_floor")
    top_z = seat[2] + floor.pos[2] - floor.size[2]
    ground_z = spec.geom("ground").pos[2]
    half_x, half_y = TABLE_HALF_SIZE_M
    half_top = TABLE_TOP_THICKNESS_M / 2
    half_leg = (top_z - TABLE_TOP_THICKNESS_M - ground_z) / 2
    parts = {"top": ((half_x, half_y, half_top), (seat[0], seat[1], top_z - half_top))}
    for x in (-1, 1):
        for y in (-1, 1):
            center = (
                seat[0] + x * (half_x - TABLE_LEG_HALF_M),
                seat[1] + y * (half_y - TABLE_LEG_HALF_M),
                ground_z + half_leg,
            )
            size = (TABLE_LEG_HALF_M, TABLE_LEG_HALF_M, half_leg)
            parts[f"leg_{x}_{y}"] = (size, center)
    for name, (size, center) in parts.items():
        spec.worldbody.add_geom(
            name=f"table_{name}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=size,
            pos=center,
            contype=0,
            conaffinity=0,
        )


def _pose(position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """(4,4) 동차 변환 행렬."""
    pose = np.eye(4)
    pose[:3, :3] = rotation.reshape(3, 3)
    pose[:3, 3] = position
    return pose


def ik_config_from_model(model: mujoco.MjModel) -> twintilt_core.IkControllerConfig:
    """모델의 팔 배치와 손잡이 위치를 C++ IK 설정으로 옮긴다 (손잡이 위치는 판 크기를 따른다)."""
    home = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, home, model.key("home").id)
    mujoco.mj_forward(model, home)
    board = home.body(BOARD_BODY)
    board_pose = _pose(board.xpos, board.xmat)
    config = twintilt_core.IkControllerConfig()
    config.board_pivot_m = board.xpos.copy()
    for index, (arm, side) in enumerate(zip(ARMS, ("l", "r"), strict=True)):
        base = home.body(f"{arm}_base_link")
        grip = home.site(f"grip_{side}")
        config.set_arm(
            index,
            _pose(base.xpos, base.xmat),
            np.linalg.inv(board_pose) @ _pose(grip.xpos, grip.xmat),
        )
    return config


class _Mirror:
    """두 팔·판·공의 자세를 모델에 넣는 공통 부분."""

    # 화면의 시점: 보는 점의 판 위 높이와 카메라 거리 [m]
    view_height_m = 0.05
    view_distance_m = 1.3

    def __init__(self, model: mujoco.MjModel) -> None:
        self.model = model
        self.data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, self.data, model.key("home").id)
        mujoco.mj_forward(model, self.data)
        joint_ids = [
            [model.joint(f"{arm}_j{i}").id for i in range(1, 7)] for arm in ARMS
        ]
        self._joint_qadr = model.jnt_qposadr[joint_ids]
        self._board_qadr = model.joint("board_free").qposadr[0]
        self.pivot = self.data.body(BOARD_BODY).xpos.copy()

    def _place(
        self,
        joints_rad: np.ndarray,
        position: np.ndarray,
        rotation: np.ndarray,
        ball_board_m: tuple[float, float, float],
    ) -> None:
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, rotation.reshape(9))
        adr = self._board_qadr
        self.data.qpos[self._joint_qadr] = joints_rad
        self.data.qpos[adr : adr + 3] = position
        self.data.qpos[adr + 3 : adr + 7] = quat
        self.data.mocap_pos[0] = position + rotation @ np.asarray(ball_board_m)
        mujoco.mj_forward(self.model, self.data)


class DualArmMirror(_Mirror):
    """판 기울기와 공의 판 좌표를 받아 두 팔·판·공의 자세를 만든다."""

    def __init__(self, maze: Maze) -> None:
        super().__init__(build_mirror_model(maze))
        self._ik = twintilt_core.IkController(ik_config_from_model(self.model))

    def update(
        self, tilt_rad: np.ndarray, ball_board_m: tuple[float, float, float]
    ) -> dict[str, np.ndarray]:
        """자세를 갱신한다. 반환: 팔 → 관절각 J1~J6 [rad].

        Raises:
            ValueError: IK가 풀리지 않을 때.
        """
        status, joints = self._ik.solve(tilt_rad, self.data.qpos[self._joint_qadr])
        if status != "ok":
            raise ValueError(f"IK 실패 ({status}): tilt={np.degrees(tilt_rad)}°")
        rotation = twintilt_core.board_rotation(tilt_rad)
        self._place(joints, self.pivot, rotation, ball_board_m)
        return dict(zip(ARMS, joints, strict=True))


# 2026-12-23 기록(start-check)의 수평 자세 [deg]. 실측 배치의 IK를 풀 때 시작값으로만 쓴다
REAL_LEVEL_JOINTS_DEG = (
    (17.3, -101.7, -125.7, -42.3, 90.1, 17.8),
    (-10.9, -75.7, 122.7, -139.6, -87.5, -13.0),
)


# 판이 받침에 놓여 있을 때, 잡으려고 내려온 두 팔의 자세 [deg] (2026-12-26 실측, arm_l, arm_r).
# 들어 올리기 전 판의 기본 위치를 여기서 정한다: 손잡이가 두 손가락 사이에 오는 자리
SEAT_JOINTS_DEG = (
    (16.79, -108.60, -128.78, -31.01, 91.03, 17.27),
    (-10.11, -69.58, 123.87, -146.17, -89.01, -12.22),
)


def real_mounts(maze: Maze) -> dict[str, np.ndarray]:
    """실측 배치(IkControllerConfig.real)의 두 베이스 자세. 팔 → (4,4).

    바인딩에 베이스 값이 없어, 수평일 때의 손 자세와 순기구학에서 거꾸로 구한다.

    Raises:
        ValueError: IK가 풀리지 않을 때.
    """
    model = build_mirror_model(maze)
    home = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, home, model.key("home").id)
    mujoco.mj_forward(model, home)
    ik = twintilt_core.IkController(twintilt_core.IkControllerConfig.real())
    status, joints = ik.solve(np.zeros(2), np.radians(REAL_LEVEL_JOINTS_DEG))
    if status != "ok":
        raise ValueError(f"실측 배치의 IK 실패 ({status})")
    mounts = {}
    for arm, side, angles in zip(ARMS, ("l", "r"), joints, strict=True):
        grip = home.site(f"grip_{side}")
        hand = _pose(grip.xpos - (0, 0, REAL_TCP_BELOW_GRIP_M), grip.xmat)
        mounts[arm] = hand @ np.linalg.inv(ik.forward_kinematics(angles))
    return mounts


def push_ball_off_walls(maze: Maze, ball_m: np.ndarray) -> np.ndarray:
    """벽에 파고든 공을 벽 면에 닿는 가장 가까운 자리로 옮긴다. 판 좌표 (2,) [m].

    카메라로 잰 공 위치는 벽 쪽으로 몇 mm 벗어날 수 있어 (12.20, 12.26 실측 최대 약 4 mm) 그대로 그리면
    벽을 뚫고 보인다. 화면에 그릴 때만 쓴다: 표시하는 좌표와 정책이 받는 값은 잰 그대로다.
    """
    gap = maze.ball_radius_m + maze.wall_thickness_m / 2
    limit = np.array(maze.board_size_m) / 2 - maze.ball_radius_m
    walls = np.array(maze.walls_m).reshape(-1, 2, 2)
    ball = np.array(ball_m, dtype=float)
    for _ in range(20):  # 두 벽 사이의 구석에서는 번갈아 밀어 수렴한다
        before = ball.copy()
        for start, end in walls:
            along = end - start
            t = np.clip((ball - start) @ along / (along @ along), 0.0, 1.0)
            away = ball - (start + t * along)
            distance = np.linalg.norm(away)
            if 1e-9 < distance < gap:
                ball += away * (gap / distance - 1.0)
        ball = np.clip(ball, -limit, limit)
        if np.abs(ball - before).max() < 1e-6:
            break
    return ball


class RealArmMirror(_Mirror):
    """실물에서 잰 관절각·판 기울기·공 위치를 그대로 그린다.

    판의 높이와 위치는 재지 않으므로 두 손의 가운데로 정한다. 기울기는 관절이 아니라 IMU 값을
    받으므로, 판이 손에서 밀리면 화면에서도 손과 어긋난다.
    손의 높이는 실물에서 문 자리에 맞춘다 (REAL_TCP_BELOW_GRIP_M).
    """

    # 실물 배치는 팔꿈치가 높다
    view_height_m = 0.15
    view_distance_m = 1.7

    def __init__(self, maze: Maze) -> None:
        self._maze = maze
        self._mounts = real_mounts(maze)
        self._ik = twintilt_core.IkController(twintilt_core.IkControllerConfig.real())
        grips = [build_dual_spec(maze).site(f"grip_{side}").pos for side in ("l", "r")]
        # 두 손(TCP)의 가운데. 판 좌표
        self._grip_center = np.mean(grips, axis=0) - (0, 0, REAL_TCP_BELOW_GRIP_M)
        hands = self.hand_positions(np.radians(SEAT_JOINTS_DEG))
        # 받침 테이블에 수평으로 내려놓은 판의 위치
        self.seat = hands.mean(axis=0) - self._grip_center
        super().__init__(build_mirror_model(maze, self._mounts, self.seat))
        self.drop = ExitDrop(maze)
        self._ball_rgba = self.model.geom("ball").rgba  # 모델을 가리키는 배열

    def _place(
        self,
        joints_rad: np.ndarray,
        position: np.ndarray,
        rotation: np.ndarray,
        ball_board_m: tuple[float, float, float],
    ) -> None:
        x, y = push_ball_off_walls(self._maze, ball_board_m[:2])
        super()._place(joints_rad, position, rotation, (x, y, ball_board_m[2]))

    def hand_positions(self, joints_rad: np.ndarray) -> np.ndarray:
        """(2,6) 관절각 → (2,3) 월드에서 본 두 손 위치 [m]."""
        return np.array(
            [
                (self._mounts[arm] @ self._ik.forward_kinematics(angles))[:3, 3]
                for arm, angles in zip(ARMS, joints_rad, strict=True)
            ]
        )

    def show_ball(self, visible: bool) -> None:
        self._ball_rgba[3] = 1.0 if visible else 0.0

    def update(
        self,
        joints_rad: np.ndarray,
        tilt_rad: np.ndarray,
        ball_board_m: tuple[float, float, float],
    ) -> None:
        rotation = twintilt_core.board_rotation(tilt_rad)
        center = self.hand_positions(joints_rad).mean(axis=0)
        self._place(
            joints_rad, center - rotation @ self._grip_center, rotation, ball_board_m
        )
