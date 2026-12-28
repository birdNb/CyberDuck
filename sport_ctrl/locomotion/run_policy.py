#!/usr/bin/env python3
"""足形态策略启动。手柄操作，50 Hz。

上电卸力等待。长按 Y 1 秒，用 3 秒进入 HOME 并保持。
站稳后按 RB 启动策略；再按 RB 暂停并回到 HOME。
策略运行中左摇杆前后给 vx，范围 -0.20～0.20 m/s。B 卸力。Ctrl+C 退出。

保护力矩 4.0 Nm。1 号右踝、12 号颈俯仰符号为 -1。HOME 含已保存微调。

用法：
  sudo python3 sport_ctrl/locomotion/run_policy.py
"""
from __future__ import annotations

import csv
import ctypes
import fcntl
import math
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "IMU"))

from leg_gait import (  # noqa: E402
    CAN_IDS,
    DT,
    GAIT_VEL,
    JOINTS,
    MODEL_PT,
    STAND_VEL,
    Y_HOLD_S,
    Gamepad,
    HeadServos,
    Policy,
    StandBalance,
    action_to_deg,
    blend,
    compensate_imu_delay,
    deg_to_action,
    home_motor_deg,
    home_outside_limits,
    joint_obs,
    load_offsets,
    open_can,
    propagate_gravity,
    send_pose,
    unload,
)
from lsm6dsv16x import (  # noqa: E402
    ADDRS,
    WHO_AM_I_VAL,
    ImuSample,
    LSM6DSV16X,
    load_lib,
    open_bus,
    scan_bus,
)

LOG_DIR = HERE.parents[0] / "logs"
LOG_PATH = LOG_DIR / "run_policy.log"
STAND_S = 3.0
HOME_TOL_DEG = 2.0
FRESH_S = 0.25
HOLD_S = 0.30
VOLT_ID = 2
VOLT_PERIOD_S = 0.5
STOP_FRAME = bytes([0x01, 0x00])
IMU_LOCK = "/tmp/microduck-imu-i2c6.lock"
I2C_RDWR = 0x0707
VX_MAX = 0.20
VX_STAND = 0.03


class _I2cMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.POINTER(ctypes.c_uint8)),
    ]


class _I2cRdwr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(_I2cMsg)), ("nmsgs", ctypes.c_uint32)]

g_stop = False


def cmd_deg(value: float) -> float:
    return float(f"{float(value):.1f}")


# 日志里髋滚转指令单拍能跳 8–14°，关节只跟上大约一半，随后左右 Roll 以约 3 Hz 发散。
ROLL_STEP_DEG = 2.5
LEG_STEP_DEG = 4.0


def rate_limit_pose(target: dict[int, float], prev: dict[int, float]) -> dict[int, float]:
    out = {}
    for name, can, _servo, _home, _sign, _lo, _hi, _leg in JOINTS:
        want = target.get(can, prev.get(can, 0.0))
        last = prev.get(can, want)
        cap = ROLL_STEP_DEG if "hip_roll" in name else LEG_STEP_DEG
        out[can] = cmd_deg(min(last + cap, max(last - cap, want)))
    return out


def say(msg: str) -> None:
    line = msg if msg.endswith("\n") else msg + "\n"
    sys.stdout.write(line)
    sys.stdout.flush()
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        with LOG_PATH.open("a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + line)
    except OSError:
        pass


def on_stop(*_args) -> None:
    global g_stop
    g_stop = True


def ensure_can0() -> None:
    try:
        text = Path("/sys/class/net/can0/operstate").read_text(encoding="utf-8").strip()
    except OSError:
        text = "down"
    if text == "up":
        return
    setup = REPO / "motor" / "setup_can0.sh"
    say("can0 未启动，正在拉起 1 Mbps。")
    subprocess.run([str(setup), "can0"], check=False)


class Keys:
    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("需要在终端里运行，才能读键盘。")
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        self.buf = b""
        tty.setcbreak(self.fd)

    def poll(self) -> str:
        while select.select([sys.stdin], [], [], 0)[0]:
            chunk = os.read(self.fd, 32)
            if not chunk:
                break
            self.buf += chunk
        if not self.buf:
            return ""
        if self.buf.startswith(b"\x1b"):
            if len(self.buf) < 3:
                if select.select([sys.stdin], [], [], 0.02)[0]:
                    chunk = os.read(self.fd, 32)
                    if chunk:
                        self.buf += chunk
                if len(self.buf) < 3:
                    if self.buf == b"\x1b":
                        self.buf = b""
                    return ""
            self.buf = self.buf[3:]
            return ""
        raw = self.buf[:1]
        self.buf = self.buf[1:]
        if raw in (b"s", b"S"):
            return "stand"
        if raw == b" ":
            return "space"
        if raw in (b"b", b"B"):
            return "unload"
        if raw in (b"q", b"Q"):
            return "quit"
        return ""

    def close(self) -> None:
        if self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None


class HwImu:
    """硬件 I2C 上的 LSM6DSV16X，接口对齐策略用的 read_raw().to_policy()。"""

    def __init__(self, path: str, addr: int) -> None:
        self.path = path
        self.addr = addr
        self.fd = os.open(path, os.O_RDWR)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def _xfer(self, write: bytes, read_n: int = 0) -> bytes:
        wbuf = (ctypes.c_uint8 * len(write))(*write)
        if read_n:
            rbuf = (ctypes.c_uint8 * read_n)()
            msgs = (_I2cMsg * 2)(
                _I2cMsg(self.addr, 0, len(write), wbuf),
                _I2cMsg(self.addr, 1, read_n, rbuf),
            )
            fcntl.ioctl(self.fd, I2C_RDWR, _I2cRdwr(msgs, 2))
            return bytes(rbuf)
        msgs = (_I2cMsg * 1)(_I2cMsg(self.addr, 0, len(write), wbuf))
        fcntl.ioctl(self.fd, I2C_RDWR, _I2cRdwr(msgs, 1))
        return b""

    def write_reg(self, reg: int, val: int) -> None:
        self._xfer(bytes([reg & 0xFF, val & 0xFF]))

    def read_reg(self, reg: int, n: int = 1) -> bytes:
        return self._xfer(bytes([reg & 0xFF]), n)

    def who_am_i(self) -> int:
        return self.read_reg(0x0F)[0]

    def init(self) -> None:
        self.write_reg(0x12, 0x01)
        time.sleep(0.01)
        self.write_reg(0x12, 0x80)
        time.sleep(0.02)
        self.write_reg(0x12, 0x44)
        self.write_reg(0x18, 0x02)
        self.write_reg(0x10, (0x03 << 4) | 0x07)
        self.write_reg(0x11, (0x03 << 4) | 0x07)
        self.write_reg(0x15, 0x04 | 0x01)
        self.write_reg(0x17, 0x02)
        time.sleep(0.02)

    def read_raw(self) -> ImuSample:
        buf = self.read_reg(0x22, 12)

        def s16(lo: int, hi: int) -> int:
            v = lo | (hi << 8)
            return v - 0x10000 if v & 0x8000 else v

        return ImuSample(
            gx=s16(buf[0], buf[1]),
            gy=s16(buf[2], buf[3]),
            gz=s16(buf[4], buf[5]),
            ax=s16(buf[6], buf[7]),
            ay=s16(buf[8], buf[9]),
            az=s16(buf[10], buf[11]),
        )


def _open_hw_imu() -> tuple[HwImu, str] | None:
    for path in ("/dev/i2c-2", "/dev/i2c-0"):
        if not Path(path).exists():
            continue
        for addr in ADDRS:
            imu = None
            try:
                imu = HwImu(path, addr)
                if imu.who_am_i() == WHO_AM_I_VAL:
                    imu.init()
                    return imu, f"{path} @ 0x{addr:02X}"
            except OSError:
                pass
            if imu is not None:
                imu.close()
    return None


def _open_gpio_imu(bus_name: str):
    os.environ["CYBERDUCK_IMU_BUS"] = bus_name
    import lsm6dsv16x as imu_mod

    pins = {"iic6": (24, 25), "iic0": (44, 45)}
    imu_mod.IMU_BUS = bus_name
    imu_mod.SDA_LINE, imu_mod.SCL_LINE = pins[bus_name]
    lib = load_lib()
    open_bus(lib, pullup=False)
    found = scan_bus(lib)
    addrs = [a for a in found if a in ADDRS] or list(ADDRS)
    last_err = "未找到 LSM6DSV16X"
    for addr in addrs:
        imu = LSM6DSV16X(lib, addr)
        try:
            wid = imu.who_am_i()
        except Exception as exc:
            last_err = str(exc)
            continue
        if wid == WHO_AM_I_VAL:
            imu.init()
            return imu, lib, f"GPIO {bus_name} @ 0x{addr:02X}"
        last_err = f"0x{addr:02X} WHO_AM_I=0x{wid:02X}"
    try:
        lib.i2c_gpio_close()
    except Exception:
        pass
    raise RuntimeError(last_err)


def open_imu():
    lock_fd = os.open(IMU_LOCK, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(lock_fd)
        raise RuntimeError("IMU 被占用")
    os.write(lock_fd, f"{os.getpid()}\n".encode())
    hw = _open_hw_imu()
    if hw is not None:
        imu, label = hw
        say(f"IMU LSM6DSV16X 已打开：{label}")
        return imu, None, lock_fd
    last_err = "硬件 I2C 未找到 LSM6DSV16X"
    for bus_name in ("iic0", "iic6"):
        try:
            imu, lib, label = _open_gpio_imu(bus_name)
            say(f"IMU LSM6DSV16X 已打开：{label}")
            return imu, lib, lock_fd
        except Exception as exc:
            last_err = str(exc)
    os.close(lock_fd)
    raise RuntimeError(last_err)


IMU_ACC_MIN_G = 0.40
IMU_ACC_MAX_G = 2.50
IMU_HOLD_S = 0.20
IMU_RETRY = 3
IMU_REINIT_S = 1.00
IMU_REINIT_AFTER_S = 0.25
IMU_CTRL1_XL = 0x10
IMU_CTRL2_G = 0x11


def imu_raw_ok(sample: ImuSample) -> bool:
    ax, ay, az = sample.acc_g
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    return IMU_ACC_MIN_G <= norm <= IMU_ACC_MAX_G


class ImuReader:
    """读 IMU。失败时短时用陀螺推进姿态，不把假直立送给策略。"""

    def __init__(self, imu) -> None:
        self.imu = imu
        self.gyro = np.zeros(3, dtype=np.float64)
        self.grav = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        self.ok = False
        self.live = False
        self.last_ok = 0.0
        self.last_read = 0.0
        self.last_reinit = 0.0
        self.fail_n = 0

    def _powered(self) -> bool:
        if self.imu is None or not hasattr(self.imu, "read_reg"):
            return False
        try:
            xl = self.imu.read_reg(IMU_CTRL1_XL)[0]
            gy = self.imu.read_reg(IMU_CTRL2_G)[0]
            return xl != 0 and gy != 0
        except Exception:
            return False

    def _reinit(self) -> None:
        if self.imu is None or not hasattr(self.imu, "init"):
            return
        now = time.monotonic()
        if now - self.last_reinit < IMU_REINIT_S:
            return
        self.last_reinit = now
        try:
            if hasattr(self.imu, "who_am_i") and self.imu.who_am_i() != WHO_AM_I_VAL:
                return
            self.imu.init()
        except Exception:
            pass

    def _read_once(self) -> ImuSample | None:
        if self.imu is None:
            return None
        try:
            sample = self.imu.read_raw()
        except Exception:
            return None
        if not imu_raw_ok(sample):
            return None
        return sample

    def read(self) -> tuple[np.ndarray, np.ndarray, bool]:
        now = time.monotonic()
        dt = 0.02 if self.last_read <= 0.0 else max(0.0, min(0.05, now - self.last_read))
        self.last_read = now
        self.live = False
        if self.imu is None:
            self.ok = False
            return self.gyro, self.grav, False
        sample = None
        for _ in range(IMU_RETRY):
            sample = self._read_once()
            if sample is not None:
                break
        if sample is not None:
            policy = sample.to_policy()
            self.gyro[:] = policy.gyro
            self.grav[:] = policy.gravity
            self.ok = True
            self.live = True
            self.last_ok = now
            self.fail_n = 0
            return self.gyro, self.grav, True
        self.fail_n += 1
        if (now - self.last_ok) >= IMU_REINIT_AFTER_S or not self._powered():
            self._reinit()
        if self.last_ok > 0.0 and now - self.last_ok <= IMU_HOLD_S:
            self.grav[:] = propagate_gravity(self.grav, self.gyro, dt)
            self.ok = True
            return self.gyro, self.grav, True
        self.ok = False
        return self.gyro, self.grav, False


def fresh_pos(bus) -> dict[int, float]:
    now = time.monotonic()
    pos = {}
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if st.t_pos > 0 and now - st.t_pos < FRESH_S:
            pos[mid] = st.position
    return pos


def fresh_tau(bus) -> dict[int, float]:
    now = time.monotonic()
    tau = {}
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if st.t_pos > 0 and now - st.t_pos < FRESH_S:
            tau[mid] = st.torque
    return tau


def poll_feedback(bus) -> tuple[dict[int, float], dict[int, float], dict[int, float]]:
    bus.poll_status(CAN_IDS, timeout=0.012)
    now = time.monotonic()
    missing = [
        mid
        for mid in CAN_IDS
        if not (bus.motors[mid].state.t_pos > 0 and now - bus.motors[mid].state.t_pos < FRESH_S)
    ]
    for mid in missing:
        bus.read_status(mid)
    if missing:
        try:
            bus.collect(timeout=0.006)
        except OSError:
            pass
    pos = fresh_pos(bus)
    vel = {}
    tau = fresh_tau(bus)
    now = time.monotonic()
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if st.t_pos > 0 and now - st.t_pos < FRESH_S:
            vel[mid] = st.velocity
    return pos, vel, tau


def hold_last(
    pos: dict[int, float],
    vel: dict[int, float],
    tau: dict[int, float],
    last_pos: dict[int, float],
    last_vel: dict[int, float],
    last_tau: dict[int, float],
) -> tuple[dict[int, float], dict[int, float], dict[int, float], list[int], list[int]]:
    held_pos = dict(last_pos)
    held_vel = dict(last_vel)
    held_tau = dict(last_tau)
    held_pos.update(pos)
    held_vel.update(vel)
    held_tau.update(tau)
    stale = [mid for mid in CAN_IDS if mid not in pos]
    unseen = [mid for mid in CAN_IDS if mid not in held_pos]
    return held_pos, held_vel, held_tau, stale, unseen


def follow_error(
    pos: dict[int, float],
    target: dict[int, float],
) -> tuple[float, int]:
    worst = 0.0
    worst_id = 0
    for mid in CAN_IDS:
        if mid not in pos or mid not in target:
            continue
        err = abs(math.degrees(pos[mid]) - target[mid])
        if err >= worst:
            worst = err
            worst_id = mid
    return worst, worst_id


class GaitLog:
    """策略执行期间按控制拍写 CSV，方便事后对振荡。"""

    def __init__(self) -> None:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = LOG_DIR / f"gait_{stamp}.csv"
        self.fp = self.path.open("w", newline="", encoding="utf-8")
        names = [row[0] for row in JOINTS]
        cols = [
            "t_s",
            "dt_s",
            "unix_s",
            "phase",
            "n",
            "stale",
            "volt",
            "cmd_vx",
            "gyro_x",
            "gyro_y",
            "gyro_z",
            "grav_x",
            "grav_y",
            "grav_z",
            "imu_live",
            "gyro_raw_x",
            "gyro_raw_y",
            "gyro_raw_z",
            "grav_raw_x",
            "grav_raw_y",
            "grav_raw_z",
        ]
        cols += [f"obs_q_{n}" for n in names]
        cols += [f"obs_dq_{n}" for n in names]
        cols += [f"action_{n}" for n in names]
        cols += [f"cmd_deg_{n}" for n in names]
        cols += [f"meas_deg_{n}" for n in names]
        cols += [f"err_deg_{n}" for n in names]
        cols += [f"vel_{n}" for n in names]
        cols += [f"tau_{n}" for n in names]
        self.writer = csv.writer(self.fp)
        self.writer.writerow(cols)
        self.fp.flush()
        self.t0 = time.monotonic()
        self.t_prev = self.t0
        self.rows = 0

    def write(
        self,
        phase: str,
        n_fresh: int,
        stale: list[int],
        volts: float | None,
        gyro: np.ndarray,
        grav: np.ndarray,
        obs_q: np.ndarray,
        obs_dq: np.ndarray,
        action: np.ndarray,
        target: dict[int, float],
        pos: dict[int, float],
        vel: dict[int, float],
        tau: dict[int, float],
        yaw: float,
        roll: float,
        imu_live: bool = True,
        gyro_raw: np.ndarray | None = None,
        grav_raw: np.ndarray | None = None,
        cmd_vx: float = 0.0,
    ) -> None:
        meas_deg = {mid: math.degrees(pos[mid]) for mid in CAN_IDS if mid in pos}
        meas_deg[13] = yaw
        meas_deg[14] = roll
        vel_j = {mid: vel.get(mid, 0.0) for mid in CAN_IDS}
        vel_j[13] = 0.0
        vel_j[14] = 0.0
        tau_j = {mid: tau.get(mid, float("nan")) for mid in CAN_IDS}
        tau_j[13] = float("nan")
        tau_j[14] = float("nan")
        cmds, meass, errs, vels, taus = [], [], [], [], []
        for _name, can, _servo, _home, _sign, _lo, _hi, _leg in JOINTS:
            cmd = target.get(can, float("nan"))
            meas = meas_deg.get(can, float("nan"))
            err = meas - cmd if can in meas_deg and can in target else float("nan")
            cmds.append(f"{cmd:.3f}")
            meass.append(f"{meas:.3f}")
            errs.append(f"{err:+.3f}")
            vels.append(f"{vel_j.get(can, 0.0):.4f}")
            taus.append(f"{tau_j.get(can, float('nan')):+.3f}")
        now = time.monotonic()
        dt = now - self.t_prev
        self.t_prev = now
        self.writer.writerow(
            [
                f"{now - self.t0:.4f}",
                f"{dt:.5f}",
                f"{time.time():.3f}",
                phase,
                str(n_fresh),
                " ".join(str(mid) for mid in stale),
                "" if volts is None else f"{volts:.2f}",
                f"{float(cmd_vx):.4f}",
                *[f"{float(v):.5f}" for v in gyro],
                *[f"{float(v):.5f}" for v in grav],
                "1" if imu_live else "0",
                *[f"{float(v):.5f}" for v in (gyro if gyro_raw is None else gyro_raw)],
                *[f"{float(v):.5f}" for v in (grav if grav_raw is None else grav_raw)],
                *[f"{float(v):.5f}" for v in obs_q],
                *[f"{float(v):.5f}" for v in obs_dq],
                *[f"{float(v):.5f}" for v in action],
                *cmds,
                *meass,
                *errs,
                *vels,
                *taus,
            ]
        )
        self.rows += 1
        if self.rows % 25 == 0:
            self.fp.flush()

    def close(self) -> None:
        try:
            self.fp.flush()
            self.fp.close()
        except OSError:
            pass


def query_voltage(bus, motor_id: int) -> float | None:
    try:
        bus.send_cmd(motor_id, bytes([0x00, 0x0F]))
        frames = bus.collect(timeout=0.008)
    except OSError:
        return None
    for frame in frames:
        if frame.error:
            continue
        mid = (frame.arb_id >> 8) & 0xFF
        data = bytes(frame.data)
        if mid != motor_id or len(data) < 3 or data[0] != 0x0F:
            continue
        raw = data[1] | (data[2] << 8)
        if raw >= 0x8000:
            raw -= 0x10000
        volts = raw * 0.1
        if volts > 5.0:
            return volts
    return None


def hold_unloaded(bus, servos: HeadServos) -> None:
    for mid in CAN_IDS:
        try:
            bus.send_cmd(mid, STOP_FRAME, reply=False)
        except OSError:
            pass
    servos.release()


def home_ready(pos: dict[int, float], home: dict[int, float], yaw: float, roll: float, servos_ok: bool) -> tuple[bool, float]:
    if len(pos) < 12:
        return False, float("nan")
    worst = 0.0
    for mid in CAN_IDS:
        worst = max(worst, abs(math.degrees(pos[mid]) - home[mid]))
    if servos_ok:
        worst = max(worst, abs(yaw - home[13]), abs(roll - home[14]))
    return worst <= HOME_TOL_DEG, worst


def measured_deg(pos: dict[int, float], yaw: float, roll: float) -> dict[int, float]:
    out = {mid: math.degrees(pos[mid]) for mid in CAN_IDS if mid in pos}
    out[13] = yaw
    out[14] = roll
    return out


def start_slew(meas: dict[int, float], home: dict[int, float]) -> dict[int, float]:
    return {mid: cmd_deg(meas.get(mid, home[mid])) for mid in home}


def main() -> int:
    signal.signal(signal.SIGINT, on_stop)
    signal.signal(signal.SIGTERM, on_stop)

    offsets = load_offsets()
    bad_home = home_outside_limits()
    if bad_home:
        say("HOME 超出关节限位，拒绝启动：")
        for line in bad_home:
            say("  " + line)
        return 2
    home = {mid: cmd_deg(val) for mid, val in home_motor_deg(offsets).items()}
    policy = Policy(MODEL_PT)
    say("足形态策略启动。保护力矩 4.0 Nm。控制频率 50 Hz。")
    say("零速站立：前后跟策略，左右相对站立偏置慢纠偏，髋滚转保持 HOME。")
    say("IMU 在推理前读取。俯仰按 80 ms 关节滞后做重力超前补偿。")
    say(f"策略速度上限 {GAIT_VEL:.1f} rad/s。髋滚转每拍最多 {ROLL_STEP_DEG:.1f}°，其余腿关节 {LEG_STEP_DEG:.1f}°。")
    say(f"长按 Y {Y_HOLD_S:.0f} 秒进入/回到 HOME。站稳后按 RB 启动策略，再按 RB 暂停。")
    say(f"策略中左摇杆前后给 vx，范围 {-VX_MAX:.2f}～{VX_MAX:.2f} m/s。B 卸力。Ctrl+C 退出。")
    say("HOME 电机目标角（度，已含微调；1 号、12 号已取反）：")
    for mid in (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 11, 13, 14):
        say(f"  {mid:2d}  {home[mid]:+6.1f}")
    if offsets:
        say("已叠加站姿微调：" + ", ".join(f"{k}:{v:+.1f}°" for k, v in sorted(offsets.items())))

    ensure_can0()
    imu = None
    lib = None
    lock_fd = None
    try:
        imu, lib, lock_fd = open_imu()
    except Exception as exc:
        say(f"IMU 未打开（{exc}）。可以进 HOME，但不能启动策略。")
    imu_reader = ImuReader(imu)
    if imu is not None:
        _gyro, _grav, imu_ok = imu_reader.read()
        if imu_ok:
            say(f"IMU 读数正常 grav {_grav[0]:+.2f} {_grav[1]:+.2f} {_grav[2]:+.2f}")
        else:
            say("IMU 已打开但读数无效。可以进 HOME，但不能启动策略。")

    try:
            bus, _found = open_can()
    except Exception as exc:
        say(f"CAN 打开失败（{exc}）。")
        if lock_fd is not None:
            os.close(lock_fd)
        return 1
    servos = HeadServos()
    pad = Gamepad()
    if pad.fd < 0:
        say("手柄未接入。插入后会自动连接 /dev/input/js0。")
    keys = None
    if sys.stdin.isatty():
        try:
            keys = Keys()
        except Exception:
            keys = None
    gait_log = GaitLog()
    say(f"策略步态记录写入 {gait_log.path}")
    say("已卸力。长按 Y 进入 HOME。")

    phase = "wait"
    slew_from: dict[int, float] = {}
    slew_t0 = 0.0
    y_since = 0.0
    y_fired = False
    rb_prev = False
    b_prev = False
    cmd_vx = 0.0
    last_action = np.zeros(14, dtype=np.float64)
    stand_balance = StandBalance()
    pos: dict[int, float] = {}
    vel: dict[int, float] = {mid: 0.0 for mid in CAN_IDS}
    last_pos: dict[int, float] = {}
    last_vel: dict[int, float] = {mid: 0.0 for mid in CAN_IDS}
    tau: dict[int, float] = {mid: 0.0 for mid in CAN_IDS}
    last_tau: dict[int, float] = {mid: 0.0 for mid in CAN_IDS}
    last_target = dict(home)
    vel_prev = dict(vel)
    volts: float | None = None
    miss_since = 0.0
    next_tick = time.monotonic()
    next_print = 0.0
    next_volt = 0.0
    loop_n = 0
    loop_t0 = time.monotonic()

    try:
        pos, vel, tau = poll_feedback(bus)
        last_pos, last_vel, last_tau, stale, unseen = hold_last(
            pos, vel, tau, last_pos, last_vel, last_tau
        )
        pos, vel, tau = last_pos, last_vel, last_tau
        if unseen:
            say(f"关节反馈不全，缺 {unseen}，拒绝启动。")
            return 1

        while not g_stop:
            now = time.monotonic()
            if hasattr(bus, "recover_if_stalled") and bus.recover_if_stalled():
                say("CAN 回包中断，已重连适配器。")
                if phase == "wait":
                    unload(bus, servos)
            fresh, fresh_vel, fresh_tau_now = poll_feedback(bus)
            pos, vel, tau, stale, unseen = hold_last(
                fresh, fresh_vel, fresh_tau_now, last_pos, last_vel, last_tau
            )
            last_pos, last_vel, last_tau = dict(pos), dict(vel), dict(tau)
            if stale:
                if miss_since <= 0.0:
                    miss_since = now
            else:
                miss_since = 0.0
            if (
                phase in ("slew", "settle", "stand", "policy")
                and miss_since > 0.0
                and now - miss_since >= HOLD_S
            ):
                unload(bus, servos)
                phase = "wait"
                last_action[:] = 0
                stand_balance.reset()
                say(f"关节反馈中断，缺 {stale or unseen}，已卸力。请检查电机供电和 CAN 后再长按 Y。")
            yaw, roll = servos.read()
            meas = measured_deg(pos, yaw, roll)
            pad.poll()
            key = keys.poll() if keys is not None else ""
            y = pad.y_held()
            rb = pad.rb_held()
            b = pad.b_held()
            rb_rise = rb and not rb_prev
            b_rise = b and not b_prev
            rb_prev = rb
            b_prev = b
            y_fire = False
            if y:
                if y_since <= 0.0:
                    y_since = now
                elif not y_fired and now - y_since >= Y_HOLD_S:
                    y_fired = True
                    y_fire = True
            else:
                y_since = 0.0
                y_fired = False
            want_stand = y_fire or key == "stand"
            want_toggle = rb_rise or key == "space"
            want_unload = b_rise or key == "unload"

            if now >= next_volt:
                next_volt = now + VOLT_PERIOD_S
                got = query_voltage(bus, VOLT_ID)
                if got is not None:
                    volts = got
            gyro_raw, grav_raw, imu_ok = imu_reader.read()
            gyro, grav = compensate_imu_delay(gyro_raw, grav_raw)

            if key == "quit":
                say("退出。")
                break
            if want_unload:
                unload(bus, servos)
                phase = "wait"
                last_action[:] = 0
                stand_balance.reset()
                cmd_vx = 0.0
                say("B：已卸力。再长按 Y 进入 HOME。")
            elif want_stand:
                if unseen or stale:
                    say(f"关节反馈不全，缺 {stale or unseen}，暂不进入 HOME。")
                else:
                    slew_from = start_slew(meas, home)
                    slew_t0 = now
                    phase = "slew"
                    last_action[:] = 0
                    stand_balance.reset()
                    cmd_vx = 0.0
                    say("长按 Y：开始 3 秒进入 HOME。")
            elif want_toggle:
                if phase == "policy":
                    phase = "stand"
                    last_action[:] = 0
                    stand_balance.reset()
                    cmd_vx = 0.0
                    say("RB：策略已暂停，回到 HOME 保持。")
                elif phase == "stand":
                    ready, worst = home_ready(pos, home, yaw, roll, servos.ok)
                    if imu is None or not imu_ok or not imu_reader.live:
                        say("IMU 无效，拒绝启动策略。请检查 IIC 和 IMU 供电。")
                    elif stale:
                        say(f"关节反馈不全，缺 {stale}，暂不启动策略。")
                    elif not ready:
                        say(f"还没站稳 HOME，最大误差 {worst:.1f}°，暂不启动策略。")
                    else:
                        phase = "policy"
                        last_action[:] = 0
                        stand_balance.reset()
                        cmd_vx = pad.vx_stick(VX_MAX)
                        say("RB：策略已启动。左摇杆前后给速度，再按 RB 暂停，B 卸力。")
                else:
                    say("先长按 Y 进入 HOME，站稳后再按 RB 启动策略。")

            cmd_vx = pad.vx_stick(VX_MAX) if phase == "policy" else 0.0

            if phase == "wait":
                hold_unloaded(bus, servos)
            elif phase == "slew":
                u = (now - slew_t0) / STAND_S
                target = {
                    mid: cmd_deg(val)
                    for mid, val in blend(slew_from, home, u).items()
                }
                send_pose(bus, servos, target, STAND_VEL)
                last_target = dict(target)
                if u >= 1.0:
                    phase = "settle"
                    say("3 秒过渡结束，继续追 HOME。")
            elif phase == "settle":
                send_pose(bus, servos, home, STAND_VEL)
                last_target = dict(home)
                ready, worst = home_ready(pos, home, yaw, roll, servos.ok)
                if ready:
                    phase = "stand"
                    say(f"已进入 HOME，最大误差 {worst:.1f}°。按 RB 启动策略。")
            elif phase == "stand":
                send_pose(bus, servos, home, STAND_VEL)
                last_target = dict(home)
            elif phase == "policy":
                if stale and miss_since > 0.0 and now - miss_since >= HOLD_S:
                    phase = "stand"
                    last_action[:] = 0
                    stand_balance.reset()
                    say(f"关节反馈不全，缺 {stale}，策略暂停，回到 HOME。")
                    send_pose(bus, servos, home, STAND_VEL)
                    last_target = dict(home)
                elif not imu_ok:
                    phase = "stand"
                    last_action[:] = 0
                    stand_balance.reset()
                    say("IMU 读数中断，策略暂停，回到 HOME。前后平衡需要有效 IMU。")
                    send_pose(bus, servos, home, STAND_VEL)
                    last_target = dict(home)
                else:
                    q, qd = joint_obs(pos, vel_prev, offsets, yaw, roll)
                    obs = np.zeros(61, dtype=np.float64)
                    obs[0:3] = gyro
                    obs[3:6] = grav
                    obs[6:20] = q
                    obs[20:34] = qd
                    obs[34:48] = last_action
                    obs[48] = cmd_vx
                    try:
                        action = policy.infer(obs)
                    except Exception as exc:
                        say(f"推理失败（{exc}），回到 HOME。")
                        phase = "stand"
                        action = np.zeros(14)
                    if not np.all(np.isfinite(action)):
                        phase = "stand"
                        action = np.zeros(14)
                    if abs(cmd_vx) < VX_STAND:
                        action = stand_balance.apply(action, gyro, grav)
                    else:
                        stand_balance.reset()
                    target = {
                        mid: cmd_deg(val)
                        for mid, val in action_to_deg(action, offsets).items()
                    }
                    target = rate_limit_pose(target, last_target)
                    last_action = deg_to_action(target, offsets)
                    send_pose(bus, servos, target, GAIT_VEL)
                    last_target = dict(target)
                    gait_log.write(
                        phase,
                        len(CAN_IDS) - len(stale),
                        stale,
                        volts,
                        gyro,
                        grav,
                        q,
                        qd,
                        action,
                        last_target,
                        pos,
                        vel,
                        tau,
                        yaw,
                        roll,
                        imu_reader.live,
                        gyro_raw,
                        grav_raw,
                        cmd_vx,
                    )

            vel_prev = {mid: vel.get(mid, vel_prev.get(mid, 0.0)) for mid in CAN_IDS}
            loop_n += 1
            if now >= next_print:
                next_print = now + 0.5
                hz = loop_n / max(1e-3, now - loop_t0)
                loop_n = 0
                loop_t0 = now
                vtxt = f"{volts:.1f} V" if volts is not None else "--"
                ready, worst = home_ready(pos, home, yaw, roll, servos.ok)
                follow, follow_id = follow_error(pos, last_target)
                tau_id = max(CAN_IDS, key=lambda mid: abs(tau.get(mid, 0.0)))
                say(
                    f"{phase}  n={len(CAN_IDS) - len(stale)}  {hz:.0f}Hz  {VOLT_ID}号 {vtxt}  "
                    f"grav {grav[0]:+.2f} {grav[1]:+.2f} {grav[2]:+.2f}  "
                    f"vx {cmd_vx:+.2f}  "
                    f"HOME误差 {worst:.1f}°"
                    + ("  到位" if ready else "")
                    + ("" if pad.fd >= 0 else "  手柄未接入")
                    + ("" if imu_ok and imu_reader.live else ("  IMU保持" if imu_ok else "  IMU无效"))
                    + (f"  缺{stale}" if stale else "")
                    + f"  跟随 {follow_id}号 {follow:.1f}°"
                    + f"  力矩 {tau_id}号 {tau.get(tau_id, 0.0):+.2f}Nm"
                )

            next_tick += DT
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()
    finally:
        if keys is not None:
            keys.close()
        if pad.fd >= 0:
            os.close(pad.fd)
            pad.fd = -1
        unload(bus, servos)
        bus.close()
        if imu is not None and hasattr(imu, "close"):
            imu.close()
        if lib is not None:
            try:
                lib.i2c_gpio_close()
            except Exception:
                pass
        if lock_fd is not None:
            os.close(lock_fd)
        gait_log.close()
        say(f"策略步态记录已写入 {gait_log.path}，共 {gait_log.rows} 行。")
        say("电机已卸力，策略程序退出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
