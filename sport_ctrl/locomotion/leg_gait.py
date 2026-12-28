#!/usr/bin/env python3
"""CyberDuck_Leg 平地行走：cyberduck_leg_flat_velocity_2999。

上电卸力。长按 Y 约 1 秒，平滑进入仿真 HOME 站姿并保持，方便先微调站姿。
站稳后按 LB 才启动步态。再按 LB 回到站姿。B 卸力。Ctrl+C 卸力退出。

用法：
  sudo env CYBERDUCK_IMU_BUS=iic0 python3 sport_ctrl/locomotion/leg_gait.py
"""
from __future__ import annotations

import argparse
import atexit
import fcntl
import io
import json
import math
import os
import pickle
import signal
import struct
import sys
import time
import zipfile
from collections import OrderedDict
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "motor"))
sys.path.insert(0, str(REPO / "IMU"))
sys.path.insert(0, str(REPO / "servo"))

from ht_can import Motor, MotorBus  # noqa: E402
from lsm6dsv16x import (  # noqa: E402
    ADDRS,
    WHO_AM_I_VAL,
    I2CGpioError,
    LSM6DSV16X,
    load_lib,
    open_bus,
    scan_bus,
)

POLICY_DIR = REPO / "sport_ctrl" / "policies" / "cyberduck_leg_flat_velocity_2999"
MODEL_PT = POLICY_DIR / "model.pt"
OFFSET_PATH = Path(__file__).resolve().parent / "config" / "leg_stand_offset_deg.json"
LOG_PATH = Path("/tmp/cyberduck-leg-gait.log")
IMU_LOCK = "/tmp/microduck-imu-i2c6.lock"

HZ = 50.0
DT = 1.0 / HZ
Y_HOLD_S = 1.0
STAND_S = 8.0
ACTION_SCALE = 0.5
NORM_EPS = 1e-2
DEADZONE = 0.12
MAX_VX = 0.30
MAX_VX_BACK = 0.20
MAX_VY = 0.20
MAX_WZ = 0.60
LEG_TORQUE = 4.0
HEAD_TORQUE = 4.0
STAND_VEL = 2.0
GAIT_VEL = 4.0
FALL_GXY = 0.55
CAN_IDS = list(range(1, 13))

# 策略顺序。sign：motor_rad = sign * sim_rad。来自 play_twin 实机校正。
# 足形态右踝(1) 与仿真反向，符号 -1；左踝(6) 仍为 +1。
JOINTS = (
    # name, can, servo, home, sign, lo, hi, leg
    ("r_hip_yaw", 5, False, 0.0, -1.0, -0.80, 0.80, True),
    ("r_hip_roll", 4, False, 0.0873, 1.0, -0.60, 0.60, True),
    ("r_hip_pitch", 3, False, 0.85, -1.0, -1.80, 1.80, True),
    ("r_calf", 2, False, -1.20, 1.0, -2.20, 0.40, True),
    ("r_ankle", 1, False, 0.35, -1.0, -1.20, 1.20, True),
    ("l_hip_yaw", 10, False, 0.0, -1.0, -0.80, 0.80, True),
    ("l_hip_roll", 9, False, -0.0873, 1.0, -0.60, 0.60, True),
    ("l_hip_pitch", 8, False, 0.85, 1.0, -1.80, 1.80, True),
    ("l_calf", 7, False, -1.20, -1.0, -2.20, 0.40, True),
    ("l_ankle", 6, False, 0.35, 1.0, -1.20, 1.20, True),
    ("neck_pitch", 12, False, -0.18, -1.0, -1.20, 1.20, False),
    ("head_pitch", 11, False, -0.10, 1.0, -1.20, 1.20, False),
    ("head_yaw", 13, True, 0.0, 1.0, -0.80, 0.80, False),
    ("head_roll", 14, True, 0.0, 1.0, -0.45, 0.45, False),
)

g_stop = False


def say(msg: str) -> None:
    line = msg if msg.endswith("\n") else msg + "\n"
    sys.stdout.write(line)
    sys.stdout.flush()
    try:
        LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
        with LOG_PATH.open("a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + line)
    except OSError:
        pass


def on_stop(*_args) -> None:
    global g_stop
    g_stop = True


def smootherstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0)


def deadzone(v: float) -> float:
    return 0.0 if abs(v) < DEADZONE else v


class _Blob(dict):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self.args = args

    def __setstate__(self, state):
        self.state = state


class _Unpickler(pickle.Unpickler):
    def find_class(self, module, name):
        if name == "OrderedDict":
            return OrderedDict
        if name == "dict":
            return dict

        def ctor(*args, **kwargs):
            blob = _Blob(*args, **kwargs)
            blob.module = module
            blob.name = name
            return blob

        return ctor

    def persistent_load(self, pid):
        return pid


def load_actor(path: Path) -> dict[str, np.ndarray]:
    with zipfile.ZipFile(path) as zf:
        root = zf.namelist()[0].split("/")[0]
        obj = _Unpickler(io.BytesIO(zf.read(f"{root}/data.pkl"))).load()
        actor = obj["actor_state_dict"]
        out: dict[str, np.ndarray] = {}
        for key, blob in actor.items():
            storage = blob.args[0]
            shape = tuple(int(n) for n in blob.args[2])
            key_id = storage[2]
            numel = int(storage[4])
            payload = zf.read(f"{root}/data/{key_id}")
            if len(payload) != numel * 4:
                continue
            raw = np.frombuffer(payload, dtype="<f4").copy()
            out[key] = raw.reshape(shape)
        return out


def elu(x: np.ndarray) -> np.ndarray:
    return np.where(x > 0.0, x, np.expm1(x))


class Policy:
    def __init__(self, path: Path) -> None:
        self.w = load_actor(path)
        w0 = self.w["mlp.0.weight"]
        if w0.shape != (512, 61):
            raise RuntimeError(f"actor 输入是 {w0.shape}，这份步态要 (512, 61)")
        self.mean = self.w["obs_normalizer._mean"].reshape(-1)
        self.std = np.maximum(self.w["obs_normalizer._std"].reshape(-1), 1e-6)

    def infer(self, obs: np.ndarray) -> np.ndarray:
        x = (obs - self.mean) / (self.std + NORM_EPS)
        x = elu(x @ self.w["mlp.0.weight"].T + self.w["mlp.0.bias"])
        x = elu(x @ self.w["mlp.2.weight"].T + self.w["mlp.2.bias"])
        x = elu(x @ self.w["mlp.4.weight"].T + self.w["mlp.4.bias"])
        y = x @ self.w["mlp.6.weight"].T + self.w["mlp.6.bias"]
        return np.asarray(y, dtype=np.float64).reshape(-1)[:14]


class Gamepad:
    def __init__(self, path: str = "/dev/input/js0") -> None:
        self.path = path
        self.fd = -1
        self.xbox = False
        self.axis = [0.0] * 8
        self.buttons = [False] * 16
        self._next_open = 0.0
        self._try_open()

    def _is_xbox(self) -> bool:
        name = os.path.basename(self.path)
        try:
            text = open(f"/sys/class/input/{name}/device/name", encoding="utf-8").read()
        except OSError:
            return False
        low = text.lower()
        return "x-box" in low or "xbox" in low

    def _try_open(self) -> None:
        if self.fd >= 0:
            return
        now = time.monotonic()
        if now < self._next_open:
            return
        self._next_open = now + 1.0
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
            self.xbox = self._is_xbox()
            layout = "Xbox" if self.xbox else "北通"
            say(f"手柄已接入 {self.path}（{layout}）。")
        except OSError:
            self.fd = -1

    def poll(self) -> None:
        self._try_open()
        if self.fd < 0:
            return
        try:
            blob = os.read(self.fd, 8 * 64)
        except BlockingIOError:
            return
        except OSError:
            os.close(self.fd)
            self.fd = -1
            return
        for off in range(0, len(blob) - 7, 8):
            _t, value, kind, number = struct.unpack_from("IhBB", blob, off)
            kind &= ~0x80
            if kind == 0x02 and number < 8:
                self.axis[number] = max(-1.0, min(1.0, value / 32767.0))
            elif kind == 0x01 and number < 16:
                self.buttons[number] = bool(value)

    def y_held(self) -> bool:
        idx = 3 if self.xbox else 4
        return self.fd >= 0 and self.buttons[idx]

    def lb_held(self) -> bool:
        idx = 4 if self.xbox else 6
        return self.fd >= 0 and self.buttons[idx]

    def rb_held(self) -> bool:
        # Xbox RB 是 js 5。这只北通 RB 在 js 7。
        idx = 5 if self.xbox else 7
        return self.fd >= 0 and self.buttons[idx]

    def b_held(self) -> bool:
        return self.fd >= 0 and self.buttons[1]

    def command(self) -> tuple[float, float, float]:
        vx_axis = deadzone(-self.axis[1])
        vy_axis = deadzone(-self.axis[0])
        wz_axis = deadzone(-self.axis[2] if not self.xbox else -self.axis[3])
        vx = vx_axis * (MAX_VX if vx_axis >= 0 else MAX_VX_BACK)
        vy = vy_axis * MAX_VY
        wz = wz_axis * MAX_WZ
        return vx, vy, wz

    def vx_stick(self, vmax: float = 0.20) -> float:
        """左摇杆前后映射到 [-vmax, vmax]。死区外重新归一化，满杆到 vmax。"""
        raw = -float(self.axis[1])
        if abs(raw) < DEADZONE:
            return 0.0
        mag = (abs(raw) - DEADZONE) / max(1e-6, 1.0 - DEADZONE)
        mag = max(0.0, min(1.0, mag))
        return math.copysign(mag * float(vmax), raw)


class HeadServos:
    def __init__(self) -> None:
        self.ok = False
        self.bus = None
        self.yaw_raw = 2144
        self.roll_raw = 2048
        self._torque_on = False
        self._cmd_raw: tuple[int, int] | None = None
        self._last_deg = (0.0, 0.0)
        try:
            from bus_servo import FtScsBus

            self.bus = FtScsBus("/dev/ttyMSM0", baudrate=1000000, timeout=0.02, write_timeout=0.02)
            self.bus.ping(13)
            self.bus.ping(14)
            # 热路径读位置：超时压到 6 ms，避免 20 ms 超时把 50 Hz 拖垮。
            self.bus.timeout = 0.006
            self.bus.ser.timeout = 0.006
            self.ok = True
            say("头 yaw/roll 舵机已接通。")
        except Exception as exc:
            say(f"头 yaw/roll 舵机未接通（{exc}），步态仍跑腿和颈。")

    def command(self, yaw_deg: float, roll_deg: float) -> None:
        if not self.ok or self.bus is None:
            return
        yaw = max(0, min(4095, int(round(self.yaw_raw + yaw_deg / 360.0 * 4096.0))))
        roll = max(0, min(4095, int(round(self.roll_raw + roll_deg / 360.0 * 4096.0))))
        try:
            if not self._torque_on:
                self.bus.write_u8(13, 0x28, 1, flush=False)
                self.bus.write_u8(14, 0x28, 1, flush=False)
                self._torque_on = True
                self._cmd_raw = None
            if self._cmd_raw == (yaw, roll):
                return
            # ttyMSM0 上 flush 会抖到十几毫秒；写完不刷，下一拍再读。
            self.bus.write_u16(13, 0x2A, yaw, flush=False)
            self.bus.write_u16(14, 0x2A, roll, flush=False)
            self._cmd_raw = (yaw, roll)
        except Exception:
            self._torque_on = False
            self._cmd_raw = None

    def read(self) -> tuple[float, float]:
        if not self.ok or self.bus is None:
            return self._last_deg
        try:
            yaw_raw = int(self.bus.read_u16(13, 0x38, flush=False))
            roll_raw = int(self.bus.read_u16(14, 0x38, flush=False))
            yaw = (yaw_raw - self.yaw_raw) * 360.0 / 4096.0
            roll = (roll_raw - self.roll_raw) * 360.0 / 4096.0
            self._last_deg = (yaw, roll)
            return yaw, roll
        except Exception:
            return self._last_deg

    def release(self) -> None:
        if not self.ok or self.bus is None:
            return
        try:
            self.bus.write_u8(13, 0x28, 0)
            self.bus.write_u8(14, 0x28, 0)
        except Exception:
            pass
        self._torque_on = False
        self._cmd_raw = None


def load_offsets() -> dict[int, float]:
    if not OFFSET_PATH.is_file():
        return {}
    try:
        raw = json.loads(OFFSET_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    out = {}
    for key, val in (raw.get("offset_deg") or raw).items():
        try:
            out[int(key)] = float(val)
        except (TypeError, ValueError):
            continue
    return out


def home_motor_deg(offsets: dict[int, float]) -> dict[int, float]:
    out: dict[int, float] = {}
    for _name, can, _servo, home, sign, _lo, _hi, _leg in JOINTS:
        out[can] = math.degrees(sign * home) + offsets.get(can, 0.0)
    return out


def sim_from_motor(can: int, motor_rad: float) -> float:
    for _name, cid, _servo, _home, sign, _lo, _hi, _leg in JOINTS:
        if cid == can:
            return sign * motor_rad
    return motor_rad


def open_imu():
    lock_fd = os.open(IMU_LOCK, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(lock_fd)
        raise I2CGpioError("IMU 被占用")
    os.write(lock_fd, f"{os.getpid()}\n".encode())
    lib = load_lib()
    open_bus(lib, pullup=False)
    found = scan_bus(lib)
    addrs = [a for a in found if a in ADDRS] or list(ADDRS)
    last_err = "未找到 LSM6DSV16X"
    for addr in addrs:
        imu = LSM6DSV16X(lib, addr)
        try:
            wid = imu.who_am_i()
        except I2CGpioError as exc:
            last_err = str(exc)
            continue
        if wid == WHO_AM_I_VAL:
            imu.init()
            say(f"IMU LSM6DSV16X @ 0x{addr:02X} 已打开。")
            return imu, lib, lock_fd
        last_err = f"0x{addr:02X} WHO_AM_I=0x{wid:02X}"
    raise I2CGpioError(last_err)


def read_imu(imu: LSM6DSV16X | None) -> tuple[np.ndarray, np.ndarray]:
    gyro = np.zeros(3, dtype=np.float64)
    grav = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    if imu is None:
        return gyro, grav
    try:
        sample = imu.read_raw().to_policy()
        gyro[:] = sample.gyro
        grav[:] = sample.gravity
    except Exception:
        pass
    return gyro, grav


def open_can() -> tuple[MotorBus, list[int]]:
    bus = MotorBus("can0")
    for mid in CAN_IDS:
        bus.add_motor(Motor(mid, "3532_0", f"J{mid}"))
    found = bus.scan(CAN_IDS, timeout_each=0.06)
    missing = [i for i in CAN_IDS if i not in found]
    if missing:
        time.sleep(0.05)
        found = sorted(set(found) | set(bus.scan(missing, timeout_each=0.08)))
    if len(found) < 12:
        raise RuntimeError(f"关节未齐，在线 {found}")
    bus.disable_all(found)
    bus.poll_status(found, timeout=0.12)
    return bus, found


def read_can(
    bus: MotorBus,
    last_pos: dict[int, float],
    last_vel: dict[int, float],
) -> tuple[dict[int, float], dict[int, float]]:
    bus.poll_status(CAN_IDS, timeout=0.02)
    now = time.monotonic()
    missing = []
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if not (st.t_pos > 0 and now - st.t_pos < 0.25):
            missing.append(mid)
    if missing:
        for mid in missing:
            bus.read_status(mid)
            bus.collect(timeout=0.008)
            bus.read_voltage(mid)
            bus.collect(timeout=0.008)
        now = time.monotonic()
    pos = dict(last_pos)
    vel = dict(last_vel)
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if st.t_pos > 0 and now - st.t_pos < 0.3:
            pos[mid] = st.position
            vel[mid] = st.velocity
    return pos, vel


def unload(bus: MotorBus, servos: HeadServos) -> None:
    try:
        bus.disable_all(CAN_IDS, rounds=8)
    except Exception:
        pass
    servos.release()


def send_pose(
    bus: MotorBus,
    servos: HeadServos,
    target_deg: dict[int, float],
    vel: float,
) -> None:
    # 先发位置，再短收包。站立过渡跟 pose.py 同一条 0x1F 通路。
    for mid in CAN_IDS:
        tau = HEAD_TORQUE if mid in (11, 12) else LEG_TORQUE
        bus.set_torque_limit(mid, tau)
        bus.command_pos_vel_tqe(
            bus.motors[mid],
            math.radians(target_deg[mid]),
            vel,
            tau,
            reply=False,
        )
    try:
        bus.pump()
    except OSError:
        pass
    servos.command(target_deg.get(13, 0.0), target_deg.get(14, 0.0))


def joint_obs(
    pos: dict[int, float],
    vel_prev: dict[int, float],
    offsets: dict[int, float],
    servo_yaw: float,
    servo_roll: float,
) -> tuple[np.ndarray, np.ndarray]:
    q = np.zeros(14, dtype=np.float64)
    qd = np.zeros(14, dtype=np.float64)
    servo_pos = {13: math.radians(servo_yaw), 14: math.radians(servo_roll)}
    for i, (_name, can, servo, home, sign, _lo, _hi, _leg) in enumerate(JOINTS):
        if servo:
            motor = servo_pos.get(can, 0.0)
            q[i] = sign * motor - home
            qd[i] = 0.0
        else:
            motor = pos.get(can, 0.0) - math.radians(offsets.get(can, 0.0))
            q[i] = sign * motor - home
            qd[i] = sign * vel_prev.get(can, 0.0)
    return q, qd


def home_outside_limits() -> list[str]:
    bad = []
    for name, _can, _servo, home, _sign, lo, hi, _leg in JOINTS:
        if home < lo or home > hi:
            bad.append(f"{name} HOME {home:.3f} 不在 [{lo:.3f}, {hi:.3f}]")
    return bad


def action_to_deg(action: np.ndarray, offsets: dict[int, float]) -> dict[int, float]:
    out: dict[int, float] = {}
    for i, (_name, can, _servo, home, sign, lo, hi, _leg) in enumerate(JOINTS):
        q_sim = home + ACTION_SCALE * float(action[i])
        q_sim = min(hi, max(lo, q_sim))
        motor = sign * q_sim
        out[can] = math.degrees(motor) + offsets.get(can, 0.0)
    return out


def deg_to_action(target_deg: dict[int, float], offsets: dict[int, float]) -> np.ndarray:
    """把实际下发的电机角还原成动作，供下一拍 last_action 使用。"""
    action = np.zeros(14, dtype=np.float64)
    for i, (_name, can, _servo, home, sign, lo, hi, _leg) in enumerate(JOINTS):
        motor = math.radians(float(target_deg.get(can, 0.0)) - offsets.get(can, 0.0))
        q_sim = min(hi, max(lo, sign * motor))
        action[i] = (q_sim - home) / ACTION_SCALE
    return action


# 零速站立：策略负责前后，左右只做很慢的纠偏。
# 18:09 日志里小腿实测落后指令约 5 拍（100 ms）。上一版 KP 过大，轻微干扰后
# 指令峰峰值到 30°，3.5 Hz 对打，关节跟不上就自激。站立 grav_y 本身约 -0.09。
# 左侧降低时 gy>0，wx>0 为右肩向下。
STAND_GY_TAU = 0.12
STAND_WX_TAU = 0.28
STAND_CALF_KP = 0.28
STAND_CALF_KD = 0.55
STAND_CALF_U = 0.16
STAND_CALF_DU = 0.018
STAND_GY_DEAD = 0.045
STAND_WX_DEAD = 0.22
STAND_YAW_KEEP = 0.20
STAND_REF_N = 20


class StandBalance:
    """零指令站立：保留前后共模，左右相对站立偏置做慢纠偏。"""

    def __init__(self) -> None:
        self.gy = 0.0
        self.wx = 0.0
        self.gy_ref = 0.0
        self.u = 0.0
        self.n = 0
        self.ready = False

    def reset(self) -> None:
        self.gy = 0.0
        self.wx = 0.0
        self.gy_ref = 0.0
        self.u = 0.0
        self.n = 0
        self.ready = False

    def apply(self, action: np.ndarray, gyro: np.ndarray, grav: np.ndarray) -> np.ndarray:
        raw_gy = float(grav[1])
        raw_wx = float(gyro[0])
        if not self.ready:
            if self.n == 0:
                self.gy = raw_gy
                self.wx = raw_wx
                self.gy_ref = raw_gy
            else:
                self.gy_ref = 0.85 * self.gy_ref + 0.15 * raw_gy
            self.n += 1
            if self.n >= STAND_REF_N:
                self.ready = True
        self.gy = (1.0 - STAND_GY_TAU) * self.gy + STAND_GY_TAU * raw_gy
        self.wx = (1.0 - STAND_WX_TAU) * self.wx + STAND_WX_TAU * raw_wx
        err = self.gy - self.gy_ref
        if abs(err) < STAND_GY_DEAD and abs(self.wx) < STAND_WX_DEAD:
            want = 0.0
        else:
            # 相对站立偏置：左侧更低，或正在向左倒，右腿缩短、左腿伸长。
            want = STAND_CALF_KP * err + STAND_CALF_KD * (-self.wx)
            want = max(-STAND_CALF_U, min(STAND_CALF_U, want))
        step = max(-STAND_CALF_DU, min(STAND_CALF_DU, want - self.u))
        self.u += step
        out = np.asarray(action, dtype=np.float64).copy()
        out[0] *= STAND_YAW_KEEP
        out[1] = 0.0
        out[5] *= STAND_YAW_KEEP
        out[6] = 0.0
        hp = 0.5 * (out[2] + out[7])
        out[2] = hp
        out[7] = hp
        calf = 0.5 * (out[3] + out[8])
        out[3] = calf - self.u
        out[8] = calf + self.u
        out[12] = 0.0
        out[13] = 0.0
        return out


# 18:25 日志：髋俯仰实测落后指令约 7 拍（140 ms），训练执行器延迟最多 3 拍。
# 多出来的约 4 拍（80 ms）用俯仰角速度把投影重力向前推。左右超前预测没有降低误差。
IMU_PITCH_LEAD_S = 0.08


def propagate_gravity(grav: np.ndarray, gyro: np.ndarray, tau: float) -> np.ndarray:
    """按 dg/dt = -ω×g 把投影重力推进 tau 秒。"""
    g = np.asarray(grav, dtype=np.float64).reshape(3)
    w = np.asarray(gyro, dtype=np.float64).reshape(3)
    speed = float(np.linalg.norm(w))
    if abs(float(tau)) < 1e-9 or speed < 1e-9:
        out = g.copy()
    else:
        axis = w / speed
        angle = -speed * float(tau)
        c = math.cos(angle)
        s = math.sin(angle)
        out = g * c + np.cross(axis, g) * s + axis * float(np.dot(axis, g)) * (1.0 - c)
    n = float(np.linalg.norm(out))
    if n < 1e-9:
        return np.array([0.0, 0.0, -1.0], dtype=np.float64)
    return out / n


def compensate_imu_delay(
    gyro: np.ndarray,
    grav: np.ndarray,
    lead_s: float = IMU_PITCH_LEAD_S,
) -> tuple[np.ndarray, np.ndarray]:
    """补偿关节执行落后：只用俯仰角速度把重力向前推，角速度本身保持当前值。"""
    gyro_out = np.asarray(gyro, dtype=np.float64).reshape(3).copy()
    pitch_rate = np.array([0.0, float(gyro_out[1]), 0.0], dtype=np.float64)
    return gyro_out, propagate_gravity(grav, pitch_rate, lead_s)


def blend(a: dict[int, float], b: dict[int, float], u: float) -> dict[int, float]:
    s = smootherstep(u)
    keys = set(a) | set(b)
    return {k: (1.0 - s) * a.get(k, 0.0) + s * b.get(k, 0.0) for k in keys}


def fallen(grav: np.ndarray) -> bool:
    return float(grav[0] * grav[0] + grav[1] * grav[1]) > FALL_GXY * FALL_GXY or float(grav[2]) > -0.4


def self_test() -> int:
    policy = Policy(MODEL_PT)
    obs = np.zeros(61, dtype=np.float64)
    obs[5] = -1.0
    act = policy.infer(obs)
    bad_home = home_outside_limits()
    if bad_home:
        for line in bad_home:
            say(line)
        return 1
    home = home_motor_deg({})
    zero = action_to_deg(np.zeros(14, dtype=np.float64), {})
    say("自检：策略已加载，HOME 电机角（度）：")
    for mid in range(1, 15):
        say(f"  {mid:2d}  {home[mid]:+7.2f}")
    say("零观测动作 " + " ".join(f"{v:+.3f}" for v in act))
    clip_err = max(abs(zero[mid] - home[mid]) for mid in range(1, 15))
    say(f"零动作相对 HOME 最大偏差 {clip_err:.2f}°")
    ok = act.shape == (14,) and np.all(np.isfinite(act)) and clip_err < 0.2
    say("自检通过" if ok else "自检失败")
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="CyberDuck_Leg 足形态步态")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        return self_test()

    signal.signal(signal.SIGINT, on_stop)
    signal.signal(signal.SIGTERM, on_stop)

    offsets = load_offsets()
    home = home_motor_deg(offsets)
    policy = Policy(MODEL_PT)
    say("已加载 cyberduck_leg_flat_velocity_2999。动作尺度 0.5，观测先按检查点归一化。")
    say("默认站姿按仿真 HOME：")
    say("  髋 yaw 0/0，髋 roll +5/-5，髋 pitch +48.70/+48.70，小腿 -68.75/-68.75，踝 +20.05/+20.05")
    say("  右踝电机符号 -1，左踝 +1")
    say("  颈 pitch -10.31，头 pitch -5.73，头 yaw/roll/嘴 0")
    say("电机目标角（度，已乘实机符号）：")
    for mid in range(1, 15):
        say(f"  {mid:2d}  {home[mid]:+7.2f}")
    if offsets:
        say("已叠加站姿微调：" + ", ".join(f"{k}:{v:+.1f}°" for k, v in sorted(offsets.items())))

    imu = None
    lib = None
    lock_fd = None
    try:
        imu, lib, lock_fd = open_imu()
        atexit.register(lib.i2c_gpio_close)
    except Exception as exc:
        say(f"IMU 未打开（{exc}）。站姿仍可进入，步态拒绝启动。")

    bus, _found = open_can()
    servos = HeadServos()
    pad = Gamepad()
    say("关节已卸力。保护力矩 4.0 Nm。长按 Y 1 秒进入默认站姿。B 卸力。")

    phase = "wait"
    y_since = 0.0
    lb_prev = False
    b_prev = False
    slew_t0 = 0.0
    slew_from: dict[int, float] = {}
    last_action = np.zeros(14, dtype=np.float64)
    pos: dict[int, float] = {}
    vel: dict[int, float] = {mid: 0.0 for mid in CAN_IDS}
    vel_prev = dict(vel)
    next_print = 0.0
    next_tick = time.monotonic()
    tilt_since = 0.0

    try:
        while not g_stop:
            now = time.monotonic()
            pad.poll()
            gyro, grav = read_imu(imu)
            pos, vel = read_can(bus, pos, vel)
            yaw_deg, roll_deg = servos.read()
            y = pad.y_held()
            lb = pad.lb_held()
            b = pad.b_held()
            lb_rise = lb and not lb_prev
            b_rise = b and not b_prev
            lb_prev = lb
            b_prev = b

            if b_rise:
                unload(bus, servos)
                phase = "wait"
                last_action[:] = 0
                say("B：已强制卸力。再长按 Y 进入站姿。")

            if phase == "wait":
                if y:
                    if y_since <= 0:
                        y_since = now
                    elif now - y_since >= Y_HOLD_S:
                        if len(pos) < 12:
                            say("关节反馈不全，暂不站立。")
                            y_since = 0.0
                        else:
                            slew_from = {mid: math.degrees(pos[mid]) for mid in CAN_IDS}
                            slew_from[13] = yaw_deg
                            slew_from[14] = roll_deg
                            slew_t0 = now
                            phase = "slew"
                            y_since = 0.0
                            say("长按 Y：开始进入仿真 HOME 站姿。")
                else:
                    y_since = 0.0

            elif phase == "slew":
                u = (now - slew_t0) / STAND_S
                target = blend(slew_from, home, u)
                send_pose(bus, servos, target, STAND_VEL)
                if phase == "slew" and u >= 1.0:
                    err = 0.0
                    for mid in CAN_IDS:
                        if mid in pos:
                            err = max(err, abs(math.degrees(pos[mid]) - home[mid]))
                    phase = "stand"
                    if err > 8.0:
                        say(f"过渡结束，最大关节误差 {err:.1f}°，继续追默认站姿。请先看姿态再微调。")
                    else:
                        say("已到默认站姿并保持。请先微调站姿；确认后按 LB 启动步态。再按 LB 回到站姿。")

            elif phase == "stand":
                send_pose(bus, servos, home, STAND_VEL)
                if lb_rise:
                    if imu is None:
                        say("没有 IMU，拒绝启动步态。")
                    else:
                        phase = "gait"
                        last_action[:] = 0
                        say("LB：步态已启动。左摇杆前后左右，右摇杆转向。再按 LB 回到站姿。")

            elif phase == "gait":
                if lb_rise:
                    phase = "stand"
                    last_action[:] = 0
                    say("LB：步态停止，回到站姿保持。")
                    send_pose(bus, servos, home, STAND_VEL)
                elif fallen(grav):
                    unload(bus, servos)
                    phase = "wait"
                    say("步态中倾角过大，已卸力。")
                else:
                    q, qd = joint_obs(pos, vel_prev, offsets, yaw_deg, roll_deg)
                    vx, vy, wz = pad.command()
                    obs = np.zeros(61, dtype=np.float64)
                    obs[0:3] = gyro
                    obs[3:6] = grav
                    obs[6:20] = q
                    obs[20:34] = qd
                    obs[34:48] = last_action
                    obs[48] = vx
                    obs[49] = vy
                    obs[50] = wz
                    try:
                        action = policy.infer(obs)
                    except Exception as exc:
                        say(f"推理失败（{exc}），回到站姿。")
                        phase = "stand"
                        action = np.zeros(14)
                    if not np.all(np.isfinite(action)):
                        phase = "stand"
                        action = np.zeros(14)
                    last_action = action
                    send_pose(bus, servos, action_to_deg(action, offsets), GAIT_VEL)

            vel_prev = vel
            if now >= next_print:
                next_print = now + 0.5
                qerr = []
                labels = (
                    (3, "r_hp"),
                    (2, "r_ca"),
                    (1, "r_an"),
                    (8, "l_hp"),
                    (7, "l_ca"),
                    (6, "l_an"),
                    (12, "neck"),
                    (11, "head"),
                )
                home_now = home_motor_deg(offsets)
                for can, lab in labels:
                    if can in pos:
                        qerr.append(f"{lab} {math.degrees(pos[can]) - home_now[can]:+.1f}")
                say(
                    f"{phase}  n={len(pos)}  grav {grav[0]:+.2f} {grav[1]:+.2f} {grav[2]:+.2f}  "
                    + " ".join(qerr)
                )

            next_tick += DT
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()
    finally:
        unload(bus, servos)
        bus.close()
        if lock_fd is not None:
            os.close(lock_fd)
        say("电机已卸力，步态程序退出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
