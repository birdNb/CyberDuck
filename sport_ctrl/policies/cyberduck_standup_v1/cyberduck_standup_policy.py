"""Reference deployment runner for the CyberDuck V2 stand-up hybrid policy.

Self-contained: requires only ``numpy`` and ``onnxruntime``. The ONNX graph
contains two deterministic actor MLPs (a fall-recovery policy and the four-roller
stand policy) plus an obs-based gate that switches to the stand policy once the
robot is upright for a few consecutive frames. It reads a raw 59-D observation
plus the two scalar gate states ``mode`` and ``streak`` and returns the raw
14-D action and the updated gate states.

On the board the raw 14-D action is decoded as the official CyberDuck contract,
with one stand-up specific override: the ``head_roll_joint`` position target is
held at HOME (0.0) regardless of ``action[7]``. The raw ``action[7]`` still goes
into ``last_action`` of the next observation exactly as in training.

Usage::

    policy = CyberDuckStandUpPolicy("path/to/cyberduck_standup_v1")
    policy.reset()
    while running:  # 50 Hz
        out = policy.step(
            ang_vel=gyro_body_rad_s,            # (3,)
            projected_gravity=gravity_body,     # (3,) = R_base^T * [0, 0, -1]
            joint_pos=encoder_rad,              # dict or (14,) entity order
            joint_vel=joint_vel_rad_s,          # dict or (14,) entity order
            dt=0.02,
        )
        send_targets(out["joint_position_targets"], out["wheel_velocity_targets"])
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import onnxruntime as ort

ENTITY_JOINT_ORDER = [
    "l_hip_yaw_joint",
    "l_hip_roll_joint",
    "l_hip_pitch_joint",
    "l_calf_joint",
    "l_ankle_joint",
    "neck_pitch_joint",
    "head_pitch_joint",
    "head_yaw_joint",
    "head_roll_joint",
    "r_hip_yaw_joint",
    "r_hip_roll_joint",
    "r_hip_pitch_joint",
    "r_calf_joint",
    "r_ankle_joint",
]

OBS_JOINT_POS_ORDER = [
    "l_hip_yaw_joint",
    "l_hip_roll_joint",
    "l_hip_pitch_joint",
    "l_calf_joint",
    "neck_pitch_joint",
    "head_pitch_joint",
    "head_yaw_joint",
    "head_roll_joint",
    "r_hip_yaw_joint",
    "r_hip_roll_joint",
    "r_hip_pitch_joint",
    "r_calf_joint",
]

# Official 14-D action order: 12 joint positions (l4 + head4 + r4) then 2 wheels
ACTION_JOINT_ORDER = [
    "l_hip_yaw_joint",
    "l_hip_roll_joint",
    "l_hip_pitch_joint",
    "l_calf_joint",
    "neck_pitch_joint",
    "head_pitch_joint",
    "head_yaw_joint",
    "head_roll_joint",
    "r_hip_yaw_joint",
    "r_hip_roll_joint",
    "r_hip_pitch_joint",
    "r_calf_joint",
]

DEFAULT_JOINT_POSITION = {
    "l_hip_yaw_joint": 0.0,
    "l_hip_roll_joint": 0.0,
    "l_hip_pitch_joint": 1.134464,
    "l_calf_joint": -1.151917,
    "l_ankle_joint": 0.0,
    "neck_pitch_joint": -1.521229,
    "head_pitch_joint": 1.451416,
    "head_yaw_joint": 0.0,
    "head_roll_joint": 0.0,
    "r_hip_yaw_joint": 0.0,
    "r_hip_roll_joint": 0.0,
    "r_hip_pitch_joint": 1.134464,
    "r_calf_joint": -1.151917,
    "r_ankle_joint": 0.0,
}
JOINT_POSITION_RANGE = {
    "l_hip_yaw_joint": (-0.436, 0.436),
    "l_hip_roll_joint": (-0.384, 0.384),
    "l_hip_pitch_joint": (-1.571, 1.571),
    "l_calf_joint": (-1.571, 1.571),
    "neck_pitch_joint": (-1.571, 1.877),
    "head_pitch_joint": (-1.571, 1.571),
    "head_yaw_joint": (-2.967, 2.967),
    "head_roll_joint": (-0.208, 0.208),
    "r_hip_yaw_joint": (-0.436, 0.436),
    "r_hip_roll_joint": (-0.384, 0.384),
    "r_hip_pitch_joint": (-1.571, 1.571),
    "r_calf_joint": (-1.571, 1.571),
}

JOINT_POSITION_SCALE = 0.5
WHEEL_VELOCITY_SCALE = 20.0
WHEEL_VELOCITY_LIMIT = 10.0
OBS_DIM = 59
ACTION_DIM = 14
HEAD_ROLL_HOLD_TARGET = 0.0


def projected_gravity_from_quaternion_wxyz(quat_wxyz: Sequence[float]) -> np.ndarray:
    """Return world gravity [0, 0, -1] expressed in the body frame."""
    w, x, y, z = np.asarray(quat_wxyz, dtype=np.float64)
    norm = np.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 0.0:
        raise ValueError("quaternion must be non-zero")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return (rotation.T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)).astype(np.float32)


def _as_mapping(value: Mapping[str, float] | Sequence[float], names: Sequence[str]) -> dict[str, float]:
    if isinstance(value, Mapping):
        return {name: float(value[name]) for name in names}
    array = np.asarray(value, dtype=np.float64).reshape(-1)
    if array.shape[0] != len(names):
        raise ValueError(f"expected {len(names)} joint values, got {array.shape[0]}")
    return {name: float(array[index]) for index, name in enumerate(names)}


class CyberDuckStandUpPolicy:
    """Reference wrapper for the 14-D CyberDuck stand-up hybrid deployment."""

    def __init__(self, package_dir: str | Path | None = None, *, wheel_velocity_limit: float = WHEEL_VELOCITY_LIMIT):
        package = Path(package_dir) if package_dir is not None else Path(__file__).resolve().parent
        self.package_dir = package
        model_path = package / "policy.onnx"
        if not model_path.exists():
            raise FileNotFoundError(f"missing ONNX model: {model_path}")
        self._session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        self._wheel_velocity_limit = float(wheel_velocity_limit)
        self._last_action = np.zeros(ACTION_DIM, dtype=np.float32)
        self.reset()

    def reset(self) -> None:
        """Clear last_action and the gate state (mode=recovery, streak=0)."""
        self._last_action.fill(0.0)
        self._mode = 0.0
        self._streak = 0.0

    def build_observation(
        self,
        *,
        ang_vel: Sequence[float],
        projected_gravity: Sequence[float],
        joint_pos: Mapping[str, float] | Sequence[float],
        joint_vel: Mapping[str, float] | Sequence[float],
    ) -> np.ndarray:
        """Assemble the raw 59-D observation exactly as in training."""
        gyro = np.asarray(ang_vel, dtype=np.float32).reshape(3)
        gravity = np.asarray(projected_gravity, dtype=np.float32).reshape(3)
        positions = _as_mapping(joint_pos, ENTITY_JOINT_ORDER)
        velocities = _as_mapping(joint_vel, ENTITY_JOINT_ORDER)
        obs_joint_pos = np.array(
            [positions[name] - DEFAULT_JOINT_POSITION[name] for name in OBS_JOINT_POS_ORDER],
            dtype=np.float32,
        )
        obs_joint_vel = np.array([velocities[name] for name in ENTITY_JOINT_ORDER], dtype=np.float32)
        obs = np.concatenate(
            (
                gyro,
                gravity,
                obs_joint_pos,
                obs_joint_vel,
                self._last_action,
                np.zeros(3, dtype=np.float32),   # twist command
                np.zeros(4, dtype=np.float32),   # head_pose command
                np.zeros(6, dtype=np.float32),   # body_pose command
            )
        ).astype(np.float32)
        if obs.shape != (OBS_DIM,):
            raise RuntimeError(f"observation shape {obs.shape} != ({OBS_DIM},)")
        return obs

    def decode_action(self, action: Sequence[float]) -> dict[str, Any]:
        """Decode the raw 14-D action; hold head_roll joint target at HOME."""
        raw = np.asarray(action, dtype=np.float32).reshape(ACTION_DIM)
        joint_targets: dict[str, float] = {}
        for index, name in enumerate(ACTION_JOINT_ORDER[:12]):
            if name == "head_roll_joint":
                target = HEAD_ROLL_HOLD_TARGET
            else:
                target = DEFAULT_JOINT_POSITION[name] + JOINT_POSITION_SCALE * float(raw[index])
            lower, upper = JOINT_POSITION_RANGE[name]
            joint_targets[name] = float(np.clip(target, lower, upper))
        wheel_targets = {
            name: float(
                np.clip(
                    WHEEL_VELOCITY_SCALE * float(raw[12 + offset]),
                    -self._wheel_velocity_limit,
                    self._wheel_velocity_limit,
                )
            )
            for offset, name in enumerate(("l_ankle_joint", "r_ankle_joint"))
        }
        return {
            "raw_action": raw.copy(),
            "joint_position_targets": joint_targets,
            "joint_position_targets_array": np.array(
                [joint_targets[name] for name in ACTION_JOINT_ORDER[:12]], dtype=np.float32
            ),
            "wheel_velocity_targets": wheel_targets,
            "wheel_velocity_targets_array": np.array(
                [wheel_targets["l_ankle_joint"], wheel_targets["r_ankle_joint"]], dtype=np.float32
            ),
            "head_roll_target": HEAD_ROLL_HOLD_TARGET,
            "mouth_target": 0.0,
            "mode": float(self._mode),
            "streak": float(self._streak),
        }

    def step(
        self,
        *,
        ang_vel: Sequence[float],
        projected_gravity: Sequence[float],
        joint_pos: Mapping[str, float] | Sequence[float],
        joint_vel: Mapping[str, float] | Sequence[float],
        dt: float = 0.02,
    ) -> dict[str, Any]:
        """Run one 50 Hz control step and return servo targets plus gate state."""
        del dt  # the hybrid gate is frame-counted, no clock needed
        observation = self.build_observation(
            ang_vel=ang_vel,
            projected_gravity=projected_gravity,
            joint_pos=joint_pos,
            joint_vel=joint_vel,
        )
        mode_in = np.array([[self._mode]], dtype=np.float32)
        streak_in = np.array([[self._streak]], dtype=np.float32)
        action, next_mode, next_streak = self._session.run(
            None,
            {"obs": observation.reshape(1, OBS_DIM), "mode": mode_in, "streak": streak_in},
        )
        raw = np.asarray(action, dtype=np.float32).reshape(ACTION_DIM)
        self._last_action = raw.copy()
        self._mode = float(np.asarray(next_mode).reshape(-1)[0])
        self._streak = float(np.asarray(next_streak).reshape(-1)[0])
        decoded = self.decode_action(raw)
        decoded["observation"] = observation
        return decoded


def _selftest() -> None:
    package = Path(__file__).resolve().parent
    contract = json.loads((package / "contract.json").read_text(encoding="utf-8"))
    assert contract["onnx"]["inputs"][0]["shape"] == [1, OBS_DIM]
    assert contract["onnx"]["outputs"][0]["shape"] == [1, ACTION_DIM]
    policy = CyberDuckStandUpPolicy(package)
    posture = np.array([DEFAULT_JOINT_POSITION[name] for name in ENTITY_JOINT_ORDER], dtype=np.float32)
    output = None
    for _ in range(4):
        output = policy.step(
            ang_vel=[0.0, 0.0, 0.0],
            projected_gravity=[0.0, 0.0, -1.0],
            joint_pos=posture,
            joint_vel=np.zeros(14, dtype=np.float32),
        )
    assert output is not None
    assert output["observation"].shape == (OBS_DIM,)
    assert np.all(np.isfinite(output["raw_action"]))
    assert len(output["joint_position_targets"]) == 12
    assert len(output["wheel_velocity_targets"]) == 2
    print("selftest ok")
    print("obs shape:", output["observation"].shape, "raw action shape:", output["raw_action"].shape)
    print("raw action:", np.round(output["raw_action"], 4).tolist())
    print("head_roll target:", output["head_roll_target"], "mode:", output["mode"], "streak:", output["streak"])


if __name__ == "__main__":
    _selftest()
