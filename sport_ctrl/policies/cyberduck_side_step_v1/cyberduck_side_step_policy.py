"""Reference deployment runner for the CyberDuck V2 side-step policy.

Self-contained: requires only ``numpy`` and ``onnxruntime``. The ONNX graph
reads a raw 59-D observation and returns the 10-D deterministic mean action;
observation normalization is baked into the graph.

Usage on a board::

    policy = CyberDuckSideStepPolicy("path/to/cyberduck_side_step_v1")
    policy.reset(phase=0.0)
    while running:  # 50 Hz
        out = policy.step(
            ang_vel=gyro_body_rad_s,            # (3,)
            projected_gravity=gravity_body,     # (3,) = R_base^T * [0, 0, -1]
            joint_pos=encoder_rad,              # dict or (14,) in entity order
            joint_vel=joint_vel_rad_s,          # dict or (14,) in entity order
            vy_cmd=0.05,                        # body-frame lateral command, [-0.08, 0.08]
            dt=0.02,
        )
        send_targets(out["leg_position_targets"], out["wheel_velocity_targets"])
        hold_head_at(out["head_position_targets"])
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import onnxruntime as ort

# Entity order of the 14 joints (used by joint_vel(14) observation and actions)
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

# Order of joint_pos(12) in the policy observation (ankles excluded, head inserted)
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

# Action order: 8 leg position joints then 2 wheel velocity joints
ACTION_JOINT_ORDER = [
    "l_hip_yaw_joint",
    "l_hip_roll_joint",
    "l_hip_pitch_joint",
    "l_calf_joint",
    "r_hip_yaw_joint",
    "r_hip_roll_joint",
    "r_hip_pitch_joint",
    "r_calf_joint",
    "l_ankle_joint",
    "r_ankle_joint",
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
HEAD_TARGETS = {
    "neck_pitch_joint": DEFAULT_JOINT_POSITION["neck_pitch_joint"],
    "head_pitch_joint": DEFAULT_JOINT_POSITION["head_pitch_joint"],
    "head_yaw_joint": DEFAULT_JOINT_POSITION["head_yaw_joint"],
    "head_roll_joint": DEFAULT_JOINT_POSITION["head_roll_joint"],
}
JOINT_POSITION_RANGE = {
    "l_hip_yaw_joint": (-0.436, 0.436),
    "l_hip_roll_joint": (-0.384, 0.384),
    "l_hip_pitch_joint": (-1.571, 1.571),
    "l_calf_joint": (-1.571, 1.571),
    "r_hip_yaw_joint": (-0.436, 0.436),
    "r_hip_roll_joint": (-0.384, 0.384),
    "r_hip_pitch_joint": (-1.571, 1.571),
    "r_calf_joint": (-1.571, 1.571),
}

JOINT_POSITION_SCALE = 0.5
WHEEL_VELOCITY_SCALE = 20.0
WHEEL_VELOCITY_LIMIT = 31.4
CLOCK_FREQUENCY_HZ = 1.0
OBS_DIM = 59
ACTION_DIM = 10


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


class CyberDuckSideStepPolicy:
    """Reference policy wrapper for the 10-D CyberDuck side-step deployment."""

    def __init__(self, package_dir: str | Path | None = None, *, wheel_velocity_limit: float = WHEEL_VELOCITY_LIMIT):
        package = Path(package_dir) if package_dir is not None else Path(__file__).resolve().parent
        self.package_dir = package
        model_path = package / "policy.onnx"
        if not model_path.exists():
            raise FileNotFoundError(f"missing ONNX model: {model_path}")
        self._session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        self._wheel_velocity_limit = float(wheel_velocity_limit)
        self._last_action = np.zeros(14, dtype=np.float32)
        self._phase = 0.0
        self.reset(phase=0.0)

    def reset(self, *, phase: float = 0.0) -> None:
        """Clear the previous-action history and set the gait clock phase (rad)."""
        self._last_action.fill(0.0)
        self._phase = float(phase) % (2.0 * np.pi)

    def build_observation(
        self,
        *,
        ang_vel: Sequence[float],
        projected_gravity: Sequence[float],
        joint_pos: Mapping[str, float] | Sequence[float],
        joint_vel: Mapping[str, float] | Sequence[float],
        vy_cmd: float,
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
        command_twist = np.array([0.0, float(np.clip(vy_cmd, -0.08, 0.08)), 0.0], dtype=np.float32)
        command_head = np.zeros(4, dtype=np.float32)
        command_body = np.array(
            [0.0, 0.0, 0.0, 0.0, np.sin(self._phase), np.cos(self._phase)], dtype=np.float32
        )
        obs = np.concatenate(
            (
                gyro,
                gravity,
                obs_joint_pos,
                obs_joint_vel,
                self._last_action,
                command_twist,
                command_head,
                command_body,
            )
        ).astype(np.float32)
        if obs.shape != (OBS_DIM,):
            raise RuntimeError(f"observation shape {obs.shape} != ({OBS_DIM},)")
        return obs

    def decode_action(self, action: Sequence[float]) -> dict[str, Any]:
        """Decode the 10-D raw action into servo targets."""
        raw = np.asarray(action, dtype=np.float32).reshape(ACTION_DIM)
        leg_targets: dict[str, float] = {}
        for index, name in enumerate(ACTION_JOINT_ORDER[:8]):
            target = DEFAULT_JOINT_POSITION[name] + JOINT_POSITION_SCALE * float(raw[index])
            lower, upper = JOINT_POSITION_RANGE[name]
            leg_targets[name] = float(np.clip(target, lower, upper))
        wheel_targets = {
            name: float(
                np.clip(
                    WHEEL_VELOCITY_SCALE * float(raw[8 + offset]),
                    -self._wheel_velocity_limit,
                    self._wheel_velocity_limit,
                )
            )
            for offset, name in enumerate(("l_ankle_joint", "r_ankle_joint"))
        }
        return {
            "raw_action": raw.copy(),
            "leg_position_targets": leg_targets,
            "leg_position_targets_array": np.array(
                [leg_targets[name] for name in ACTION_JOINT_ORDER[:8]], dtype=np.float32
            ),
            "wheel_velocity_targets": wheel_targets,
            "wheel_velocity_targets_array": np.array(
                [wheel_targets["l_ankle_joint"], wheel_targets["r_ankle_joint"]], dtype=np.float32
            ),
            "head_position_targets": dict(HEAD_TARGETS),
            "mouth_target": 0.0,
        }

    def step(
        self,
        *,
        ang_vel: Sequence[float],
        projected_gravity: Sequence[float],
        joint_pos: Mapping[str, float] | Sequence[float],
        joint_vel: Mapping[str, float] | Sequence[float],
        vy_cmd: float = 0.0,
        dt: float = 0.02,
        advance_clock: bool = True,
    ) -> dict[str, Any]:
        """Run one 50 Hz control step and return targets plus diagnostics."""
        observation = self.build_observation(
            ang_vel=ang_vel,
            projected_gravity=projected_gravity,
            joint_pos=joint_pos,
            joint_vel=joint_vel,
            vy_cmd=vy_cmd,
        )
        output = self._session.run(None, {"obs": observation.reshape(1, OBS_DIM)})[0]
        action = np.asarray(output, dtype=np.float32).reshape(ACTION_DIM)
        decoded = self.decode_action(action)
        self._last_action = np.array(
            [
                action[0], action[1], action[2], action[3],
                0.0, 0.0, 0.0, 0.0,
                action[4], action[5], action[6], action[7],
                action[8], action[9],
            ],
            dtype=np.float32,
        )
        if advance_clock:
            self._phase = float(
                (self._phase + 2.0 * np.pi * CLOCK_FREQUENCY_HZ * float(dt)) % (2.0 * np.pi)
            )
        decoded["observation"] = observation
        return decoded


def _selftest() -> None:
    package = Path(__file__).resolve().parent
    contract = json.loads((package / "contract.json").read_text(encoding="utf-8"))
    assert contract["onnx"]["input"]["shape"] == [1, OBS_DIM]
    assert contract["onnx"]["output"]["shape"] == [1, ACTION_DIM]
    policy = CyberDuckSideStepPolicy(package)
    posture = np.array([DEFAULT_JOINT_POSITION[name] for name in ENTITY_JOINT_ORDER], dtype=np.float32)
    output = None
    for _ in range(4):
        output = policy.step(
            ang_vel=[0.0, 0.0, 0.0],
            projected_gravity=[0.0, 0.0, -1.0],
            joint_pos=posture,
            joint_vel=np.zeros(14, dtype=np.float32),
            vy_cmd=0.05,
            dt=0.02,
        )
    assert output is not None
    assert output["observation"].shape == (OBS_DIM,)
    assert np.all(np.isfinite(output["raw_action"]))
    assert len(output["leg_position_targets"]) == 8
    assert len(output["wheel_velocity_targets"]) == 2
    print("selftest ok")
    print("obs shape:", output["observation"].shape, "raw action shape:", output["raw_action"].shape)
    print("raw action:", np.round(output["raw_action"], 4).tolist())
    print("leg targets:", {k: round(v, 4) for k, v in output["leg_position_targets"].items()})
    print("wheel targets:", {k: round(v, 3) for k, v in output["wheel_velocity_targets"].items()})
    print("head targets:", output["head_position_targets"])


if __name__ == "__main__":
    _selftest()
