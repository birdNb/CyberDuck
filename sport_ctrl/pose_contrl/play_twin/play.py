#!/usr/bin/env python3
"""数字孪生动作序列播放器。

解析 play_twin/csv_file 下的关节轨迹 CSV（URDF 弧度），按时序下发到实机。
1 / 6 号轮子列会被读取但永不输出。13–15 号（yaw/roll/嘴）串口舵机参与记录与播放。
CSV 按 twin_sign.yaml 的符号转成电机角。

启动后先平滑进入 pose_config 的 drive（与轮行长按 Y 同姿态）并待机；
收到播放指令后再平滑过渡到首帧，按 50 Hz 时序播放（CSV t_s）。帧间 smootherstep。

用法：
  python3 play.py list
  python3 play.py play moveHead50hz_joints
  python3 play.py record                 # 示教记录 50 Hz → csv_file
  python3 play.py completion --install

记录中按键（同 teach）：
  r  开始/停止记录（无阻尼，卸力跟人掰）
  c  检查回放（空格播/停）
  n  命名保存为孪生 CSV
  q  先 unload 再卸力退出

空格播放/暂停，播完回 drive 待机；q 先到 unload 再卸力（不直接倒地）。
不要与 wheel_drive 同时开。
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import select
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
POSE_DIR = HERE.parent
REPO = POSE_DIR.parents[1]
CSV_DIR = HERE / "csv_file"
CONFIG = POSE_DIR / "pose_config.yaml"
SIGN_YAML = HERE / "twin_sign.yaml"

sys.path.insert(0, str(POSE_DIR))
sys.path.insert(0, str(REPO / "motor"))
sys.path.insert(0, str(REPO / "servo"))

from pose import (  # noqa: E402
    DEG,
    _position_fresh,
    command_position,
    load_config,
    open_bus,
    pose_spec,
    read_degrees,
    smootherstep,
    unload_target,
)

# 轮子执行器：CSV 可含这些列，播放时一律忽略。
WHEEL_IDS = frozenset({1, 6})
# CAN 身体关节（不含轮子）。
CAN_BODY_IDS = (2, 3, 4, 5, 7, 8, 9, 10, 11, 12)
SERVO_IDS = (13, 14, 15)
COL_ID = re.compile(r"^id(\d{1,2})(?:_|$)", re.IGNORECASE)

# 与长按 Y 进入轮行相同的默认待机姿态。
IDLE_POSE = "drive"
# 控制环频率（发位置）；动作关键帧按 FRAME_HZ / CSV 时间轴播放。
PLAY_HZ = 100.0
FRAME_HZ = 50.0
# 播放时位置环速度上限要够跟轨迹；过渡段仍靠时长控制平滑。
PLAY_VEL = 8.0
# 起点到位确认（仅首帧）；播放过程按时序 50Hz，不再每帧卡等到位。
KEYFRAME_TOL_DEG = 1.0
KEYFRAME_TIMEOUT_S = 3.0


def load_twin_meta(path: Path = SIGN_YAML) -> tuple[dict[int, float], dict[int, str]]:
    """从 twin_sign.yaml 读取符号与关节名。"""
    try:
        import yaml
    except ImportError as exc:
        raise SystemExit("缺少 PyYAML，请先: pip install pyyaml") from exc
    if not path.is_file():
        raise SystemExit(f"缺少方向校准文件: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    signs_raw = data.get("signs") or data
    signs: dict[int, float] = {}
    names: dict[int, str] = {}
    for key, val in signs_raw.items():
        mid = int(key)
        if isinstance(val, dict):
            sign = float(val.get("sign", 1))
            names[mid] = str(val.get("name") or f"joint_{mid}")
        else:
            sign = float(val)
            names[mid] = f"joint_{mid}"
        if abs(sign) < 1e-9:
            raise SystemExit(f"{path.name}: ID {mid} 的 sign 不能为 0")
        signs[mid] = 1.0 if sign > 0 else -1.0
    if not signs:
        raise SystemExit(f"{path.name} 里没有 signs")
    return signs, names


SIM_TO_MOTOR_SIGN, JOINT_NAMES = load_twin_meta()
NAME_OK = re.compile(r"^[\w\-\u4e00-\u9fff]+$", re.UNICODE)
# 示教记录列顺序 / 表头：与 moveHead50hz_joints.csv 对齐。
RECORD_IDS = tuple(range(1, 16))
TWIN_CSV_HEADER = [
    "t_s",
    "id01_r_ankle_joint",
    "id02_r_calf_joint",
    "id03_r_hip_pitch_joint",
    "id04_r_hip_roll_joint",
    "id05_r_hip_yaw_joint",
    "id06_l_ankle_joint",
    "id07_l_calf_joint",
    "id08_l_hip_pitch_joint",
    "id09_l_hip_roll_joint",
    "id10_l_hip_yaw_joint",
    "id11_head_pitch_joint",
    "id12_neck_pitch_joint",
    "id13_head_yaw_joint",
    "id14_head_roll_joint",
    "id15_mouth_joint",
]
DAMP_NM = 0.08


def fmt_twin_num(x: float) -> str:
    """与编辑器导出一致：0 写成 0，其余用紧凑有效数字。"""
    if not math.isfinite(x) or abs(x) < 1e-15:
        return "0"
    return f"{x:.9g}"


class Keys:
    def __init__(self) -> None:
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd) if sys.stdin.isatty() else None
        if self.old is not None:
            tty.setcbreak(self.fd)

    def poll(self) -> str:
        if self.old is None or not select.select([sys.stdin], [], [], 0)[0]:
            return ""
        return sys.stdin.read(1)

    def close(self) -> None:
        if self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None


def resolve_csv(path_or_name: str) -> Path:
    raw = Path(path_or_name)
    candidates = [
        raw,
        HERE / raw,
        CSV_DIR / raw,
        CSV_DIR / f"{raw.stem}.csv",
        CSV_DIR / f"{path_or_name}.csv",
    ]
    for path in candidates:
        if path.is_file():
            return path.resolve()
    raise SystemExit(f"找不到轨迹文件: {path_or_name}\n可试: python3 play.py list")


def parse_header(columns: list[str]) -> dict[int, int]:
    """列名 → 电机 ID。支持 id01_r_ankle_joint 或纯数字列。"""
    mapping: dict[int, int] = {}
    for index, name in enumerate(columns):
        if index == 0:
            continue
        key = name.strip()
        matched = COL_ID.match(key)
        if matched:
            mid = int(matched.group(1))
        elif key.isdigit():
            mid = int(key)
        else:
            raise SystemExit(f"无法识别列名: {name!r}")
        if mid < 1 or mid > 15:
            raise SystemExit(f"关节 ID 超出 1–15: {name!r}")
        if mid in mapping:
            raise SystemExit(f"重复的关节列: ID {mid}")
        mapping[mid] = index
    if not mapping:
        raise SystemExit("表头没有关节列")
    return mapping


def load_trajectory(path: Path) -> tuple[list[int], list[float], list[dict[int, float]], list[int]]:
    """返回 (全部轨迹 ID, 时间轴秒, 每帧弧度, 被忽略的轮子 ID)。"""
    with path.open(encoding="utf-8", newline="") as fh:
        rows = list(csv.reader(fh))
    if len(rows) < 2:
        raise SystemExit(f"{path} 是空的")
    columns = rows[0]
    if columns[0].strip().lower() not in ("t_s", "t", "time", "time_s"):
        raise SystemExit(f"首列应为 t_s，实际是 {columns[0]!r}")
    col_of = parse_header(columns)
    ids = sorted(col_of)
    ignored = [mid for mid in ids if mid in WHEEL_IDS]
    times: list[float] = []
    frames: list[dict[int, float]] = []
    for line_no, row in enumerate(rows[1:], start=2):
        if not row or all(not cell.strip() for cell in row):
            continue
        if len(row) < len(columns):
            raise SystemExit(f"{path.name}:{line_no} 列数不足")
        stamp = float(row[0])
        if times and stamp < times[-1]:
            raise SystemExit(f"{path.name}:{line_no} 时间戳未单调递增")
        frame = {mid: float(row[col_of[mid]]) for mid in ids}
        for mid, value in frame.items():
            if not math.isfinite(value):
                raise SystemExit(f"{path.name}:{line_no} ID {mid} 不是有限值")
        times.append(stamp)
        frames.append(frame)
    if not frames:
        raise SystemExit(f"{path} 没有数据行")
    t0 = times[0]
    times = [t - t0 for t in times]
    return ids, times, frames, ignored


def playable_ids(ids: list[int]) -> list[int]:
    return [mid for mid in ids if mid not in WHEEL_IDS]


def sim_rad_to_motor_deg(frame_rad: dict[int, float], ids: list[int]) -> dict[int, float]:
    """URDF/孪生弧度 → 电机度（乘 SIM_TO_MOTOR_SIGN）。"""
    out: dict[int, float] = {}
    for mid in ids:
        sign = SIM_TO_MOTOR_SIGN.get(mid, 1.0)
        out[mid] = sign * (frame_rad[mid] / DEG)
    return out


def summary(path: Path, ids: list[int], times: list[float], frames: list[dict[int, float]], ignored: list[int]) -> None:
    active = playable_ids(ids)
    duration = times[-1] if times else 0.0
    dt = duration / max(1, len(frames) - 1) if len(frames) > 1 else 0.0
    flipped = [mid for mid in active if SIM_TO_MOTOR_SIGN.get(mid, 1.0) < 0]
    print(f"{path.name}")
    print(f"  时长 {duration:.2f} s，{len(frames)} 帧，约 {0 if dt <= 0 else 1 / dt:.0f} Hz")
    print(f"  轨迹列 ID: {ids[0]}..{ids[-1]}")
    if ignored:
        print(f"  忽略轮子: {ignored}")
    print(f"  将播放: {active}")
    if flipped:
        print(f"  仿真→电机取反: {flipped}")
    print(f"{'ID':>4}  {'仿真起':>8}  {'电机起':>8}  {'电机末':>8}  {'电机min':>8}  {'电机max':>8}")
    for mid in active:
        sim = [frame[mid] / DEG for frame in frames]
        mot = [SIM_TO_MOTOR_SIGN.get(mid, 1.0) * v for v in sim]
        print(
            f"{mid:4d}  {sim[0]:+7.2f}°  {mot[0]:+7.2f}°  {mot[-1]:+7.2f}°  "
            f"{min(mot):+7.2f}°  {max(mot):+7.2f}°"
        )


def lerp_pose(a: dict[int, float], b: dict[int, float], ids: list[int], u: float) -> dict[int, float]:
    """端点速度为 0 的 smootherstep 插值，不过冲、不阶跃。"""
    scale = smootherstep(max(0.0, min(1.0, u)))
    return {mid: a[mid] + (b[mid] - a[mid]) * scale for mid in ids}


def sample_at(times: list[float], frames: list[dict[int, float]], ids: list[int], elapsed: float) -> dict[int, float]:
    if elapsed <= times[0]:
        return {mid: frames[0][mid] for mid in ids}
    if elapsed >= times[-1]:
        return {mid: frames[-1][mid] for mid in ids}
    index = 0
    while index + 1 < len(times) and times[index + 1] < elapsed:
        index += 1
    span = times[index + 1] - times[index]
    u = 0.0 if span <= 1e-9 else (elapsed - times[index]) / span
    return lerp_pose(frames[index], frames[index + 1], ids, u)


def load_idle_deg(cfg: dict, can_ids: list[int], servo_ids: list[int]) -> dict[int, float]:
    """长按 Y 进入的 drive 姿态（度）。缺的舵机默认为 0。"""
    joints = pose_spec(cfg, IDLE_POSE).get("joints") or {}
    out: dict[int, float] = {}
    for mid in can_ids:
        if str(mid) not in joints and mid not in joints:
            raise SystemExit(f"姿态 {IDLE_POSE} 缺少关节 {mid}")
        out[mid] = float(joints.get(str(mid), joints.get(mid)))
    for mid in servo_ids:
        out[mid] = float(joints.get(str(mid), joints.get(mid, 0.0)))
    return out


def issue(
    bus,
    can_ids: list[int],
    hold_deg: dict[int, float],
    torque: float,
    vel_limit: float,
    servos: "ServoTwin | None",
) -> None:
    missed = command_position(
        bus,
        can_ids,
        {mid: hold_deg[mid] for mid in can_ids},
        torque,
        vel_limit=vel_limit,
        strict=False,
    )
    # command_position(strict=False) 会吞掉掉线错误；整组都没发出去时再拉一次 CAN。
    if can_ids and missed and len(missed) == len(can_ids):
        try:
            bus.read_status(can_ids[0])
        except OSError as exc:
            if _is_can_lost(exc):
                _recover_can(bus)
                command_position(
                    bus,
                    can_ids,
                    {mid: hold_deg[mid] for mid in can_ids},
                    torque,
                    vel_limit=vel_limit,
                    strict=False,
                )
    if servos is not None:
        servos.write_degrees({mid: hold_deg[mid] for mid in servos.ids if mid in hold_deg})


def blend_deg(
    bus,
    can_ids: list[int],
    origin_deg: dict[int, float],
    goal_deg: dict[int, float],
    ids: list[int],
    seconds: float,
    torque: float,
    vel_limit: float,
    keys: Keys | None,
    servos: "ServoTwin | None",
    *,
    cancelable: bool = True,
) -> tuple[bool, dict[int, float]]:
    """从 origin 平滑过渡到 goal（度）。返回 (未取消, 最终姿态)。"""
    t0 = time.monotonic()
    hold = dict(origin_deg)
    while True:
        if cancelable and keys is not None and keys.poll() in ("q", "Q"):
            return False, hold
        elif keys is not None:
            keys.poll()  # 丢掉按键，卸力过渡中不中断
        u = min(1.0, (time.monotonic() - t0) / max(seconds, 1e-3))
        hold = lerp_pose(origin_deg, goal_deg, ids, u)
        issue(bus, can_ids, hold, torque, vel_limit, servos)
        if u >= 1.0:
            return True, {mid: goal_deg[mid] for mid in ids}
        time.sleep(1.0 / PLAY_HZ)


def safe_release(
    bus,
    cfg: dict,
    can_ids: list[int],
    hold_deg: dict[int, float],
    torque: float,
    servos: "ServoTwin | None",
    keys: Keys | None = None,
) -> None:
    """先平滑进 unload 卸力姿态，再失能，避免直接倒地。"""
    approach_s = max(0.5, float(cfg.get("transition_s", 3.0)))
    target = unload_target(cfg, can_ids)
    if target is not None:
        origin = {mid: hold_deg.get(mid, target[mid]) for mid in can_ids}
        for mid in can_ids:
            origin.setdefault(mid, target[mid])
        print(f"{approach_s:.0f} 秒进入 unload（卸力姿态），到位后再卸力。", flush=True)
        _, hold_deg = blend_deg(
            bus,
            can_ids,
            origin,
            target,
            can_ids,
            approach_s,
            torque,
            PLAY_VEL,
            keys,
            servos,
            cancelable=False,
        )
        # 到位后再保持一小会儿，确认位置环跟上。
        t_hold = time.monotonic() + 0.4
        while time.monotonic() < t_hold:
            issue(bus, can_ids, hold_deg, torque, PLAY_VEL, servos)
            time.sleep(1.0 / PLAY_HZ)
    else:
        print("pose_config 没有完整 unload，本次直接卸力。", flush=True)
    if servos is not None:
        servos.release()
    print("release：失能关节。", flush=True)
    still = bus.disable_all(can_ids, rounds=8)
    if still:
        still = bus.disable_all(still, rounds=8)
    if still:
        print(f"警告：仍未卸力: {still}", flush=True)
    else:
        print("已卸力。", flush=True)


def ensure_servo_port(port: str) -> None:
    """串口常属 dialout；当前用户不在组里时尝试 chmod 666。"""
    if not Path(port).exists():
        raise FileNotFoundError(f"没有串口 {port}")
    if os.access(port, os.R_OK | os.W_OK):
        return
    try:
        subprocess.run(["sudo", "-n", "chmod", "666", port], check=True, capture_output=True)
    except Exception as exc:
        raise PermissionError(
            f"无法读写 {port}（{exc}）。可执行: sudo chmod 666 {port} "
            f"或 sudo usermod -aG dialout $USER 后重新登录"
        ) from exc
    if not os.access(port, os.R_OK | os.W_OK):
        raise PermissionError(f"chmod 后仍无法读写 {port}")


class ServoTwin:
    """13 yaw / 14 roll / 15 mouth。输入为电机相对角（度）。"""

    def __init__(self, ids: list[int], neck_cfg: dict) -> None:
        from bus_servo import FtScsBus
        from servo_controller import ServoConfig, ServoController
        import yaml

        self.ids = [mid for mid in ids if mid in SERVO_IDS]
        self.ok = False
        if not self.ids:
            return
        servo_yaml = yaml.safe_load((REPO / "servo" / "servo_config.yaml").read_text(encoding="utf-8")) or {}
        port = str(servo_yaml.get("port", "/dev/ttyMSM0"))
        ensure_servo_port(port)
        self.bus = FtScsBus(
            port,
            baudrate=int(servo_yaml.get("baudrate", 1000000)),
            timeout=0.05,
            write_timeout=0.05,
        )
        servos_yaml = servo_yaml.get("servos") or {}
        mouth_spec = servos_yaml.get("mouth") or {}
        yaw_bus = servos_yaml.get("neck_yaw") or {}
        roll_bus = servos_yaml.get("neck_roll") or {}
        defaults = {
            13: ("yaw", neck_cfg.get("yaw") or {}, yaw_bus),
            14: ("roll", neck_cfg.get("roll") or {}, roll_bus),
            15: ("mouth", neck_cfg.get("mouth") or {}, mouth_spec),
        }
        configs = {}
        for mid in self.ids:
            name, spec, bus_spec = defaults[mid]
            if mid == 15:
                center = float(bus_spec.get("center_deg", 180.0))
                open_deg = min(30.0, float(spec.get("open_deg", 30.0)))
                cfg = ServoConfig(
                    servo_id=int(bus_spec.get("id", mid)),
                    name=name,
                    center_deg=center,
                    min_deg=center,
                    max_deg=center + open_deg,
                    direction=int(spec.get("direction", bus_spec.get("direction", -1))),
                    center_raw=int(spec.get("center_raw", bus_spec.get("center_raw", 1001))),
                )
            else:
                span_lo = float(spec.get("min_deg", -45.0))
                span_hi = float(spec.get("max_deg", 45.0))
                cfg = ServoConfig(
                    servo_id=int(bus_spec.get("id", spec.get("id", mid))),
                    name=name,
                    center_deg=180.0,
                    min_deg=180.0 + span_lo,
                    max_deg=180.0 + span_hi,
                    direction=1 if int(spec.get("direction", bus_spec.get("direction", 1))) >= 0 else -1,
                    center_raw=int(spec.get("center_raw", bus_spec.get("center_raw", 2048))),
                )
            configs[name] = cfg
        self.ctrl = ServoController(self.bus, configs)
        # 用逻辑 ID 索引，避免和舵机总线号混淆。
        self.name_of = {mid: defaults[mid][0] for mid in self.ids}
        self.ok = True
        for mid in self.ids:
            sid = self.ctrl.configs[self.name_of[mid]].servo_id
            answered = False
            for _ in range(3):
                try:
                    self.bus.ping(sid)
                    answered = True
                    break
                except Exception:
                    time.sleep(0.02)
            if answered:
                print(f"舵机 ID {mid}（总线 {sid}）已应答。")
            else:
                print(f"舵机 ID {mid}（总线 {sid}）无应答，仍会尝试写位置。")

    def arm(self) -> None:
        """上力矩并写好速度/力矩参数，之后用 write_degrees 只改目标角。"""
        if not self.ok:
            return
        self._armed = True
        for mid in self.ids:
            name = self.name_of[mid]
            try:
                self.ctrl.torque(name, True)
                self.ctrl.configure(
                    name,
                    speed=0,
                    acceleration=0,
                    torque_limit=800 if mid == 15 else 300,
                )
            except Exception as exc:
                print(f"舵机 ID {mid} 上力失败: {exc}", flush=True)

    def write_degrees(self, relative_deg: dict[int, float]) -> None:
        if not self.ok:
            return
        if not getattr(self, "_armed", False):
            self.arm()
        for mid, deg in relative_deg.items():
            name = self.name_of.get(mid)
            if name is None:
                continue
            cfg = self.ctrl.configs[name]
            if mid == 15:
                angle = cfg.center_deg + max(0.0, deg)
            else:
                angle = 180.0 + deg
            try:
                # 高频环只写目标位置，避免串口堵死导致终端假死。
                self.ctrl.set_goal_only(name, angle)
            except Exception as exc:
                print(f"舵机 ID {mid} 写入失败: {exc}", flush=True)

    def read_degrees(self) -> dict[int, float]:
        """读相对角（度），与 write_degrees 同一约定。"""
        out: dict[int, float] = {}
        if not self.ok:
            return out
        for mid in self.ids:
            name = self.name_of[mid]
            cfg = self.ctrl.configs[name]
            try:
                abs_deg = self.ctrl.read_angle(name)
                if mid == 15:
                    out[mid] = max(0.0, abs_deg - cfg.center_deg)
                else:
                    out[mid] = abs_deg - 180.0
            except Exception:
                pass
        return out

    def set_passive(self) -> None:
        """卸力矩，方便示教时用手掰 yaw/roll/嘴。"""
        if not self.ok:
            return
        self._armed = False
        for name in list(self.ctrl.configs):
            try:
                self.ctrl.torque(name, False)
            except Exception:
                pass

    def release(self) -> None:
        if not self.ok:
            return
        self.set_passive()
        try:
            self.bus.close()
        except Exception:
            pass
        self.ok = False


def open_servos(ids: list[int], cfg: dict) -> ServoTwin | None:
    want = [mid for mid in ids if mid in SERVO_IDS] or list(SERVO_IDS)
    try:
        twin = ServoTwin(want, cfg.get("neck") or {})
    except Exception as exc:
        print(f"串口舵机未打开（{exc}）。13–15 本趟跳过。")
        return None
    return twin if twin.ok else None


def _refresh_feedback(bus, can_ids: list[int], fresh: dict[int, tuple[float, float]]) -> None:
    """批量查状态，更新反馈缓存。避免单台轮询 + flush 把回包冲掉。"""
    try:
        bus.poll_status(can_ids, timeout=0.05)
    except OSError:
        return
    now = time.monotonic()
    for mid in can_ids:
        motor = bus.motors[mid]
        if _position_fresh(motor, max_age_s=0.6):
            fresh[mid] = (now, motor.state.position / DEG)


def wait_keyframe(
    bus,
    can_ids: list[int],
    target: dict[int, float],
    torque: float,
    keys: Keys,
    servos: "ServoTwin | None",
    *,
    tol_deg: float = KEYFRAME_TOL_DEG,
    timeout_s: float = KEYFRAME_TIMEOUT_S,
    label: str = "",
) -> str:
    """持续发目标直到 CAN 关节都进容差。

    返回: reached | quit | pause | timeout
    舵机只跟发，不参与到位判定（无可靠快反馈）。
    """
    t0 = time.monotonic()
    last_print = 0.0
    fresh: dict[int, tuple[float, float]] = {}
    period = 1.0 / PLAY_HZ
    fresh_max_age = 2.5
    while True:
        key = keys.poll()
        if key in ("q", "Q"):
            return "quit"
        if key == " ":
            return "pause"

        issue(bus, can_ids, target, torque, PLAY_VEL, servos)
        if not can_ids:
            return "reached"

        _refresh_feedback(bus, can_ids, fresh)

        far: list[tuple[int, float]] = []
        missing: list[int] = []
        now = time.monotonic()
        for joint_id in can_ids:
            item = fresh.get(joint_id)
            if item is None or now - item[0] > fresh_max_age:
                missing.append(joint_id)
                continue
            err = abs(item[1] - target[joint_id])
            if err > tol_deg:
                far.append((joint_id, err))

        # 有反馈的都进容差即可；短暂缺反馈不挡到达（避免误报「等反馈」卡死）。
        if not far and len(fresh) >= max(1, len(can_ids) - 2):
            if not missing:
                return "reached"
            # 仅 1～2 台短暂无新包，且其余已到位 → 视为到达
            if len(missing) <= 2 and all(
                joint_id in fresh and abs(fresh[joint_id][1] - target[joint_id]) <= tol_deg
                for joint_id in can_ids
                if joint_id not in missing
            ):
                return "reached"

        if now - t0 >= timeout_s:
            detail = []
            if missing:
                detail.append(f"无反馈 {missing}")
            if far:
                detail.append(
                    "偏差 "
                    + ", ".join(f"{jid}:{err:.1f}°" for jid, err in sorted(far)[:6])
                )
            tag = f"{label} " if label else ""
            print(f"关键帧超时（>{timeout_s:.0f}s）仍未到 ±{tol_deg}°：{tag}{'; '.join(detail)}", flush=True)
            return "timeout"

        if now - last_print > 1.0:
            last_print = now
            if far or missing:
                bits = []
                if far:
                    bits.append(
                        " ".join(f"{jid}:{err:.1f}°" for jid, err in sorted(far)[:4])
                    )
                if missing:
                    bits.append(f"反馈旧 {missing}")
                tag = f"{label} " if label else ""
                print(f"等待到位 {tag}±{tol_deg}°  {'; '.join(bits)}", flush=True)

        time.sleep(period)


def playback(
    bus,
    cfg: dict,
    can_ids: list[int],
    times: list[float],
    frames: list[dict[int, float]],
    keys: Keys,
    servos: ServoTwin | None,
) -> dict[int, float]:
    """播放主循环。返回退出时的指令角，供后续进 unload。"""
    torque = abs(float(cfg.get("torque_nm", 2.0)))
    approach_s = max(0.5, float(cfg.get("transition_s", 3.0)))
    track_ids = playable_ids(list(frames[0]))
    servo_ids = [mid for mid in track_ids if mid in SERVO_IDS]
    idle_deg = load_idle_deg(cfg, can_ids, servo_ids)
    # 孪生 CSV 是 URDF 弧度 → 乘符号变成电机度后再插值。
    frames_deg = [sim_rad_to_motor_deg(frame, track_ids) for frame in frames]
    n_frames = len(frames_deg)
    # 时间轴：优先用 CSV t_s；否则按 FRAME_HZ 均匀排布。
    if len(times) == n_frames and n_frames > 1:
        play_times = list(times)
    else:
        play_times = [i / FRAME_HZ for i in range(n_frames)]
    duration = play_times[-1] if play_times else 0.0
    print(
        "轨迹已按仿真→电机符号转换；drive 待机姿态仍用 pose_config 电机角。",
        flush=True,
    )
    print(
        f"动作按 {FRAME_HZ:.0f} Hz 时序播放（{n_frames} 帧，时长 {duration:.2f}s）；"
        f"控制环 {PLAY_HZ:.0f} Hz。",
        flush=True,
    )
    for mid in can_ids:
        bus.enable(mid)
        bus.set_torque_limit(mid, torque)

    origin = read_degrees(bus, can_ids, strict=False)
    for mid in can_ids:
        origin.setdefault(mid, idle_deg[mid])
    for mid in servo_ids:
        origin.setdefault(mid, idle_deg.get(mid, 0.0))

    print(f"{approach_s:.0f} 秒进入 {IDLE_POSE}（长按 Y 同姿态）。按 q 则先 unload 再卸力。", flush=True)
    ok, hold = blend_deg(
        bus, can_ids, origin, idle_deg, track_ids, approach_s, torque, PLAY_VEL, keys, servos
    )
    if not ok:
        print("取消进入 drive，改为卸力流程。", flush=True)
        return hold

    period = 1.0 / PLAY_HZ
    # idle：drive 待机；playing / paused：按 CSV 时间轴 50Hz 采样。
    state = "idle"
    progress = 0.0
    seg_t0 = time.monotonic()
    print(
        f"已在 {IDLE_POSE} 待机。空格开始播放，播放中空格暂停/继续，q 先 unload 再卸力。",
        flush=True,
    )

    while True:
        key = keys.poll()
        if key in ("q", "Q"):
            print("退出播放。", flush=True)
            return hold

        if key == " ":
            if state == "idle":
                print(f"{approach_s:.0f} 秒平滑到动作起点。", flush=True)
                ok, hold = blend_deg(
                    bus,
                    can_ids,
                    hold,
                    frames_deg[0],
                    track_ids,
                    approach_s,
                    torque,
                    PLAY_VEL,
                    keys,
                    servos,
                )
                if not ok:
                    print("取消过渡，改为卸力流程。", flush=True)
                    return hold
                # 起点快速确认，超时不堵整段播放。
                result = wait_keyframe(
                    bus,
                    can_ids,
                    frames_deg[0],
                    torque,
                    keys,
                    servos,
                    timeout_s=KEYFRAME_TIMEOUT_S,
                    label="起点",
                )
                hold = dict(frames_deg[0])
                if result == "quit":
                    return hold
                state = "playing"
                progress = 0.0
                seg_t0 = time.monotonic()
                print(f"播放 {FRAME_HZ:.0f} Hz", flush=True)
            elif state == "playing":
                progress = min(duration, time.monotonic() - seg_t0)
                state = "paused"
                print(f"暂停 @ {progress:.2f}s / {duration:.2f}s", flush=True)
            elif state == "paused":
                state = "playing"
                seg_t0 = time.monotonic() - progress
                print(f"继续 @ {progress:.2f}s", flush=True)

        if state == "playing":
            elapsed = time.monotonic() - seg_t0
            if elapsed >= duration:
                hold = dict(frames_deg[-1])
                print(f"播完。{approach_s:.0f} 秒回 {IDLE_POSE} 待机。", flush=True)
                ok, hold = blend_deg(
                    bus,
                    can_ids,
                    hold,
                    idle_deg,
                    track_ids,
                    approach_s,
                    torque,
                    PLAY_VEL,
                    keys,
                    servos,
                )
                if not ok:
                    print("取消回 drive，改为卸力流程。", flush=True)
                    return hold
                state = "idle"
                progress = 0.0
                print(f"已在 {IDLE_POSE} 待机。空格再播，q 退出。", flush=True)
            else:
                hold = sample_at(play_times, frames_deg, track_ids, elapsed)

        issue(bus, can_ids, hold, torque, PLAY_VEL, servos)
        time.sleep(period)


def list_clips() -> int:
    files = sorted(CSV_DIR.glob("*.csv")) if CSV_DIR.exists() else []
    if not files:
        print(f"{CSV_DIR} 里还没有轨迹。")
        return 0
    for path in files:
        ids, times, frames, ignored = load_trajectory(path)
        active = playable_ids(ids)
        dur = times[-1] if times else 0.0
        print(
            f"{path.stem}  {dur:.2f}s  {len(frames)}帧  播放 {active[0]}..{active[-1]}"
            + (f"  忽略轮子 {ignored}" if ignored else "")
        )
    return 0


# SocketCAN 掉线：PCAN 重挂后旧套接字会报这些错。
_CAN_LOST_ERRNOS = {6, 9, 19, 100, 101}  # ENXIO EBADF ENODEV ENETDOWN ENETUNREACH


def _is_can_lost(exc: BaseException) -> bool:
    if not isinstance(exc, OSError):
        return False
    if exc.errno in _CAN_LOST_ERRNOS:
        return True
    text = str(exc).lower()
    return "no such device" in text or "network is down" in text


def _wait_can_iface(iface: str, timeout_s: float = 6.0) -> bool:
    """等 PCAN USB 重新枚举出 can0。"""
    deadline = time.monotonic() + timeout_s
    sysfs = Path(f"/sys/class/net/{iface}")
    while time.monotonic() < deadline:
        if sysfs.exists():
            return True
        time.sleep(0.2)
    return sysfs.exists()


def _force_can_up(iface: str = "can0") -> None:
    """PCAN USB 掉线重挂后 can0 常停在 DOWN，强制跑 setup。"""
    setup = REPO / "motor" / "setup_can0.sh"
    print(f"强制重启 {iface}: {setup}", flush=True)
    if not _wait_can_iface(iface):
        raise SystemExit(f"{iface} 不存在（PCAN-USB 未识别到）")
    try:
        subprocess.check_call([str(setup), iface])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"抬起 {iface} 失败: {exc}") from exc


def _recover_can(bus, iface: str | None = None) -> None:
    """can0 掉线后拉起接口，并给已打开的 MotorBus 换新套接字。"""
    from ht_can import SocketCan

    iface = iface or getattr(bus, "_can_iface", None) or "can0"
    now = time.monotonic()
    last = float(getattr(bus, "_can_recover_at", 0.0))
    if getattr(bus, "_can_recover_failed", False) and now - last < 1.0:
        raise OSError(6, f"{iface} 仍未恢复")
    bus._can_recover_at = now
    print(f"{iface} 掉线，自动拉起…", flush=True)
    try:
        bus.close()
    except OSError:
        pass
    try:
        _force_can_up(iface)
        bus.can = SocketCan(iface)
    except (SystemExit, OSError) as exc:
        bus._can_recover_failed = True
        raise OSError(6, f"拉起 {iface} 失败: {exc}") from exc
    bus._can_recover_failed = False
    _wrap_can_io(bus)
    print(f"{iface} 已重新拉起。", flush=True)


def _wrap_can_io(bus) -> None:
    """收包/清缓冲碰到掉线时先拉起再重试。"""
    can = bus.can
    if getattr(can, "_recover_wrapped", False):
        return
    orig_recv = can.recv
    orig_flush = can.flush_rx

    def recv(timeout=0.05):
        try:
            return orig_recv(timeout)
        except OSError as exc:
            if not _is_can_lost(exc):
                raise
            _recover_can(bus)
            return bus.can.recv(timeout)

    def flush_rx(limit: int = 128) -> int:
        try:
            return orig_flush(limit)
        except OSError as exc:
            if not _is_can_lost(exc):
                raise
            _recover_can(bus)
            return bus.can.flush_rx(limit)

    can.recv = recv
    can.flush_rx = flush_rx
    can._recover_wrapped = True


def _arm_can_recover(bus, iface: str) -> None:
    """发送帧掉线时自动拉起 can0，旧套接字作废后继续控关节。"""
    if bus is None or getattr(bus, "_can_recover_armed", False):
        return
    bus._can_iface = iface
    bus._can_recover_armed = True
    bus._can_recover_failed = False
    bus._can_recover_at = 0.0

    from ht_can import motor_can_id

    def send_cmd(motor_id: int, data: bytes, reply: bool = True) -> None:
        frame_id = motor_can_id(motor_id, reply=reply)
        try:
            bus.can.send(frame_id, data, extended=True)
        except OSError as exc:
            if not _is_can_lost(exc):
                raise
            _recover_can(bus, iface)
            bus.can.send(frame_id, data, extended=True)

    bus.send_cmd = send_cmd
    _wrap_can_io(bus)


def _open_bus_with_can_retry(scan_cfg: dict):
    """打开前若 can0 DOWN 就先拉起；扫不到关节时再重启一次。"""
    iface = str(scan_cfg.get("interface", "can0"))
    try:
        from pose import ensure_can, iface_down_reason

        if iface_down_reason(iface) is not None:
            print(f"{iface} 未就绪，自动拉起。", flush=True)
            ensure_can(iface)
            if iface_down_reason(iface) is not None:
                _force_can_up(iface)
    except SystemExit:
        _force_can_up(iface)
    try:
        bus, online = open_bus(scan_cfg)
    except SystemExit as first:
        msg = str(first)
        if "没有在线关节" not in msg and "处于 DOWN" not in msg and "不存在" not in msg:
            raise
        print(f"{msg} → 尝试重启 PCAN 后重扫。", flush=True)
        _force_can_up(iface)
        bus, online = open_bus(scan_cfg)
    except OSError as first:
        if not _is_can_lost(first):
            raise
        print(f"打开 {iface} 失败（{first}）→ 自动拉起后重试。", flush=True)
        _force_can_up(iface)
        bus, online = open_bus(scan_cfg)
    _arm_can_recover(bus, iface)
    return bus, online


def play_clip(path_or_name: str, *, dry_run: bool) -> int:
    path = resolve_csv(path_or_name)
    ids, times, frames, ignored = load_trajectory(path)
    summary(path, ids, times, frames, ignored)
    active = playable_ids(ids)
    can_ids = [mid for mid in active if mid in CAN_BODY_IDS]
    servo_ids = [mid for mid in active if mid in SERVO_IDS]
    if dry_run:
        print("dry-run：只解析，不连电机。")
        return 0
    if not can_ids and not servo_ids:
        raise SystemExit("去掉轮子后没有可播放关节。")
    cfg = load_config(CONFIG)
    # 只扫身体 CAN 关节，不把 1/6 放进总线。
    scan_cfg = dict(cfg)
    scan_cfg["start_id"] = min(can_ids) if can_ids else 2
    scan_cfg["end_id"] = max(can_ids) if can_ids else 12
    scan_cfg["skip_ids"] = sorted(set(cfg.get("skip_ids") or []) | set(WHEEL_IDS) | ({15} - set(servo_ids)))
    bus = None
    online: list[int] = []
    if can_ids:
        bus, online = _open_bus_with_can_retry(scan_cfg)
        missing = [mid for mid in can_ids if mid not in online]
        if missing:
            if bus is not None:
                bus.close()
            raise SystemExit(f"这些关节不在线，不能回放: {missing}")
        can_ids = [mid for mid in can_ids if mid in online]
    servos = open_servos(servo_ids, cfg)
    keys = Keys()
    released = False
    hold: dict[int, float] = {}
    try:
        if bus is None:
            raise SystemExit("没有可播放的 CAN 关节。")
        hold = playback(bus, cfg, can_ids, times, frames, keys, servos)
        torque = abs(float(cfg.get("torque_nm", 2.0)))
        safe_release(bus, cfg, can_ids, hold, torque, servos, keys)
        released = True
        servos = None  # 已在 safe_release 里关掉
    except KeyboardInterrupt:
        print("\n中断：先 unload 再卸力。", flush=True)
        if bus is not None and can_ids:
            torque = abs(float(cfg.get("torque_nm", 2.0)))
            try:
                if not hold:
                    try:
                        hold = read_degrees(bus, can_ids, strict=False)
                    except OSError as exc:
                        if not _is_can_lost(exc):
                            raise
                        _recover_can(bus)
                        hold = read_degrees(bus, can_ids, strict=False)
                safe_release(bus, cfg, can_ids, hold, torque, servos, keys)
                released = True
                servos = None
            except Exception as exc:
                print(f"安全卸力失败: {exc}", flush=True)
                try:
                    if _is_can_lost(exc) or isinstance(exc, OSError):
                        _recover_can(bus)
                    bus.disable_all(can_ids, rounds=8)
                    released = True
                except Exception as exc2:
                    print(f"拉起 CAN 后仍无法卸力: {exc2}", flush=True)
    finally:
        keys.close()
        if servos is not None:
            servos.release()
        if bus is not None:
            if not released:
                for mid in online:
                    try:
                        bus.disable(mid)
                    except OSError:
                        pass
            bus.close()
    return 0


def clip_stems() -> list[str]:
    if not CSV_DIR.exists():
        return []
    return sorted(p.stem for p in CSV_DIR.glob("*.csv"))


def motor_deg_to_sim_rad(mid: int, deg: float) -> float:
    """电机度 → 孪生 URDF 弧度（与 sim_rad_to_motor_deg 互逆）。"""
    sign = SIM_TO_MOTOR_SIGN.get(mid, 1.0)
    return sign * deg * DEG


def sample_motor_deg(bus, ids: list[int], last: dict[int, float]) -> dict[int, float]:
    """读 CAN 反馈角（度）；无新包时沿用上次。"""
    bus.poll_status(ids, timeout=0.02)
    out = dict(last)
    for mid in ids:
        motor = bus.motors[mid]
        if _position_fresh(motor, max_age_s=0.5):
            out[mid] = motor.state.position / DEG
        elif mid not in out:
            out[mid] = motor.state.position / DEG
    return out


def resample_uniform(
    frames: list[dict[int, float]], stamps: list[float]
) -> list[dict[int, float]]:
    """按真实采样时刻线性插值，重排成严格 FRAME_HZ 等间隔，保证回放速度与录制一致。"""
    if len(frames) < 2 or len(stamps) != len(frames):
        return frames
    t0 = stamps[0]
    ts = [t - t0 for t in stamps]
    duration = ts[-1]
    if duration <= 0:
        return frames
    n_out = int(duration * FRAME_HZ) + 1
    ids = sorted({mid for frame in frames for mid in frame})
    out: list[dict[int, float]] = []
    j = 0
    for i in range(n_out):
        t = i / FRAME_HZ
        while j + 1 < len(ts) - 1 and ts[j + 1] < t:
            j += 1
        a, b = frames[j], frames[j + 1]
        span = ts[j + 1] - ts[j]
        u = 0.0 if span <= 1e-9 else min(1.0, max(0.0, (t - ts[j]) / span))
        out.append(
            {
                mid: a.get(mid, b.get(mid, 0.0)) * (1.0 - u) + b.get(mid, a.get(mid, 0.0)) * u
                for mid in ids
            }
        )
    return out


def save_twin_clip(name: str, frames_motor_deg: list[dict[int, float]]) -> Path:
    """保存为孪生 CSV，格式对齐 moveHead50hz_joints.csv。"""
    if not NAME_OK.match(name):
        raise ValueError("名字只能用字母、数字、下划线、减号或中文")
    CSV_DIR.mkdir(parents=True, exist_ok=True)
    path = CSV_DIR / f"{name}.csv"
    if path.exists():
        raise FileExistsError(path)
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(TWIN_CSV_HEADER)
        for i, frame in enumerate(frames_motor_deg):
            # 50 Hz：0, 0.02, 0.04…（与参考 CSV 相同）
            row = [fmt_twin_num(i / FRAME_HZ)]
            for mid in RECORD_IDS:
                deg = float(frame.get(mid, 0.0))
                row.append(fmt_twin_num(motor_deg_to_sim_rad(mid, deg)))
            writer.writerow(row)
    return path


def record_summary(frames: list[dict[int, float]], ids: list[int]) -> None:
    if not frames:
        print("还没有记录。")
        return
    print(f"共 {len(frames)} 帧，{len(frames) / FRAME_HZ:.2f} s，{FRAME_HZ:.0f} Hz")
    print(f"{'ID':>4}  {'起点':>8}  {'终点':>8}  {'最小':>8}  {'最大':>8}")
    for mid in ids:
        col = [frame[mid] for frame in frames if mid in frame]
        if not col:
            continue
        print(
            f"{mid:4d}  {col[0]:+7.2f}°  {col[-1]:+7.2f}°  "
            f"{min(col):+7.2f}°  {max(col):+7.2f}°"
        )


def check_recorded(
    bus,
    cfg: dict,
    can_ids: list[int],
    frames_motor_deg: list[dict[int, float]],
    keys: Keys,
    servos: "ServoTwin | None",
) -> dict[int, float] | None:
    """用电机度直接检查回放（不经符号），50 Hz 时序；含 13–15。"""
    if not frames_motor_deg:
        print("还没有记录。")
        return None
    torque = abs(float(cfg.get("torque_nm", 2.0)))
    approach_s = max(0.5, float(cfg.get("transition_s", 3.0)))
    ids = list(can_ids)
    servo_ids = [mid for mid in SERVO_IDS if mid in frames_motor_deg[0]]
    track_ids = ids + servo_ids
    times = [i / FRAME_HZ for i in range(len(frames_motor_deg))]
    duration = times[-1]
    for mid in ids:
        bus.enable(mid)
        bus.set_torque_limit(mid, torque)
    origin = sample_motor_deg(bus, ids, frames_motor_deg[0])
    if servos is not None:
        origin.update(servos.read_degrees())
    for mid in track_ids:
        origin.setdefault(mid, frames_motor_deg[0].get(mid, 0.0))
    print(f"{approach_s:.0f} 秒走到记录起点。空格开始/暂停，q 结束检查。", flush=True)
    ok, hold = blend_deg(
        bus,
        ids,
        origin,
        frames_motor_deg[0],
        track_ids,
        approach_s,
        torque,
        PLAY_VEL,
        keys,
        servos,
    )
    if not ok:
        print("检查已取消。", flush=True)
        return hold
    playing = False
    finished = False
    progress = 0.0
    seg_t0 = time.monotonic()
    period = 1.0 / PLAY_HZ
    print("已到起点。空格播放；播完自动结束检查。q 立刻退出检查。", flush=True)
    while True:
        key = keys.poll()
        if key in ("q", "Q"):
            print("检查结束。按 n 保存，否则退出会丢失。", flush=True)
            return hold
        if key == " ":
            if finished:
                # 已播完再按空格：重新从起点检查一轮
                finished = False
                origin = sample_motor_deg(bus, ids, hold)
                if servos is not None:
                    origin.update(servos.read_degrees())
                for mid in track_ids:
                    origin.setdefault(mid, hold.get(mid, frames_motor_deg[0].get(mid, 0.0)))
                ok, hold = blend_deg(
                    bus,
                    ids,
                    origin,
                    frames_motor_deg[0],
                    track_ids,
                    approach_s,
                    torque,
                    PLAY_VEL,
                    keys,
                    servos,
                )
                if not ok:
                    print("检查结束。按 n 保存，否则退出会丢失。", flush=True)
                    return hold
                progress = 0.0
            playing = not playing
            if playing:
                seg_t0 = time.monotonic() - progress
            else:
                progress = min(duration, time.monotonic() - seg_t0)
            print("播放" if playing else "暂停", flush=True)
        if playing:
            elapsed = time.monotonic() - seg_t0
            if elapsed >= duration:
                hold = dict(frames_motor_deg[-1])
                issue(bus, ids, hold, torque, PLAY_VEL, servos)
                print("播完。检查结束，回到记录菜单。请按 n 保存！", flush=True)
                return hold
            hold = sample_at(times, frames_motor_deg, track_ids, elapsed)
        issue(bus, ids, hold, torque, PLAY_VEL, servos)
        time.sleep(period)


def record_session() -> int:
    """示教记录：阻尼跟人掰，50 Hz 采样（含 13–15 舵机），存孪生 CSV。"""
    cfg = load_config(CONFIG)
    # 扫 1–12（含轮，便于写满 CSV）；13–15 走串口舵机。
    scan_cfg = dict(cfg)
    scan_cfg["start_id"] = 1
    scan_cfg["end_id"] = 12
    scan_cfg["skip_ids"] = []
    bus, online = _open_bus_with_can_retry(scan_cfg)
    can_ids = [mid for mid in range(1, 13) if mid in online]
    body_ids = [mid for mid in can_ids if mid not in WHEEL_IDS]
    if not body_ids:
        bus.close()
        raise SystemExit("没有在线身体关节，无法记录。")
    servos = open_servos(list(SERVO_IDS), cfg)
    if servos is None:
        print("警告：13–15 舵机未打开，记录里将写 0。", flush=True)
    else:
        servos.set_passive()
        print("13–15 舵机已开：记录时卸力可读角，停止后位置保持。", flush=True)
    damp_nm = float(cfg.get("damping_torque_nm", DAMP_NM))
    hold_nm = abs(float(cfg.get("torque_nm", 2.0)))
    keys = Keys()
    frames: list[dict[int, float]] = []
    recording = False
    holding = False
    next_sample = time.monotonic()
    hold: dict[int, float] = {}
    follow: dict[int, float] = {mid: 0.0 for mid in list(can_ids) + list(SERVO_IDS)}
    summary_ids = body_ids + [mid for mid in SERVO_IDS if servos is not None]
    saved_len = 0
    next_servo_hold = 0.0
    next_free_release = 0.0
    stamps: list[float] = []
    last_report = 0.0
    print("孪生示教记录。进入后关节卸力待机。")
    print(f"  采样 {FRAME_HZ:.0f} Hz，保存到 {CSV_DIR}")
    print("  r  开始记录（腿/头全部卸力无阻尼，跟人掰）/ 停止并位置保持")
    print("  c  检查回放（播完自动回菜单；q 立刻退出检查）")
    print("  n  命名并保存为孪生 CSV（必须按，否则不落盘）")
    print("  q  先 unload 再卸力退出")
    try:
        while True:
            key = keys.poll()
            if key in ("q", "Q"):
                if frames and len(frames) != saved_len:
                    print(
                        f"还有 {len(frames)} 帧未保存。2 秒内按 n 去保存，或再按 q 丢弃退出。",
                        flush=True,
                    )
                    t_confirm = time.monotonic() + 2.0
                    decided = ""
                    while time.monotonic() < t_confirm:
                        k2 = keys.poll()
                        if k2 in ("q", "Q"):
                            decided = "quit"
                            break
                        if k2 in ("n", "N"):
                            decided = "save"
                            break
                        time.sleep(0.02)
                    if decided == "save":
                        key = "n"
                    elif decided == "quit":
                        break
                    else:
                        print("已取消退出，请按 n 保存或再按 q。", flush=True)
                        continue
                else:
                    break
            if key in ("r", "R"):
                recording = not recording
                if recording:
                    holding = False
                    frames = []
                    stamps = []
                    last_report = time.monotonic()
                    follow = sample_motor_deg(bus, can_ids, follow)
                    if servos is not None:
                        servos.set_passive()
                        follow.update(servos.read_degrees())
                    # 无阻尼：腿关节三相断开，纯手动跟人掰，只读反馈角。
                    for mid in body_ids:
                        bus.disable(mid)
                    next_free_release = time.monotonic() + 1.0
                    next_sample = time.monotonic()
                    print(
                        "开始记录，腿关节无阻尼（已卸力）；舵机卸力可掰。再按 r 停止。",
                        flush=True,
                    )
                else:
                    holding = True
                    if frames:
                        hold = dict(frames[-1])
                    elif follow:
                        hold = dict(follow)
                    for mid in body_ids:
                        bus.enable(mid)
                        bus.set_torque_limit(mid, hold_nm)
                    if servos is not None:
                        servos.write_degrees({mid: hold[mid] for mid in servos.ids if mid in hold})
                    raw_n = len(frames)
                    real_s = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
                    if raw_n > 1 and real_s > 0:
                        print(
                            f"实际采样 {raw_n} 帧 / {real_s:.2f} s ≈ {raw_n / real_s:.1f} Hz，"
                            f"按真实时间插值重排为 {FRAME_HZ:.0f} Hz。",
                            flush=True,
                        )
                        frames = resample_uniform(frames, stamps)
                        stamps = []
                    print(
                        f"停止。{len(frames)} 帧，{len(frames) / FRAME_HZ:.2f} s。"
                        f"位置保持，力矩 {hold_nm:.2f} Nm。",
                        flush=True,
                    )
                    record_summary(frames, summary_ids)
                    print("⚠ 尚未落盘。请按 n 命名保存，直接 q 会丢失本次记录。", flush=True)
            elif key in ("c", "C"):
                if recording:
                    print("正在记录，先按 r 停止再检查。", flush=True)
                elif not frames:
                    print("没有可检查的记录。先按 r 录一段。", flush=True)
                else:
                    record_summary(frames, summary_ids)
                    stayed = check_recorded(bus, cfg, body_ids, frames, keys, servos)
                    if stayed:
                        hold = stayed
                        holding = True
                    for mid in body_ids:
                        bus.set_torque_limit(mid, hold_nm)
                    print("已回记录菜单：n 保存 / r 重录 / q 退出。", flush=True)
            if key in ("n", "N"):
                if recording:
                    print("正在记录，先按 r 停止再保存。", flush=True)
                elif not frames:
                    print("没有可保存的记录。")
                else:
                    keys.close()
                    try:
                        name = input("名字（将写入 csv_file/<名>.csv）: ").strip()
                    finally:
                        keys = Keys()
                    if not name:
                        print("已取消保存，内存里记录还在。")
                    else:
                        try:
                            path = save_twin_clip(name, frames)
                        except (FileExistsError, ValueError) as exc:
                            print(f"保存失败: {exc}")
                        else:
                            print(f"已保存 {path}（URDF 弧度，可用 play 播放）")
                            saved_len = len(frames)
            now = time.monotonic()
            if recording:
                if now >= next_sample:
                    measured = sample_motor_deg(bus, can_ids, follow)
                    if servos is not None:
                        measured.update(servos.read_degrees())
                    for mid in SERVO_IDS:
                        measured.setdefault(mid, follow.get(mid, 0.0))
                    follow = {mid: measured.get(mid, 0.0) for mid in list(can_ids) + list(SERVO_IDS)}
                    frames.append(dict(measured))
                    stamps.append(now)
                    if now - last_report >= 1.0:
                        last_report = now
                        print(f"  记录中 {now - stamps[0]:.0f} s", flush=True)
                    next_sample += 1.0 / FRAME_HZ
                    if next_sample < now:
                        next_sample = now
                # 腿、舵机均卸力，只读角；每秒补发一次 stop，防止偶发丢帧又出力。
                if now >= next_free_release:
                    for mid in body_ids:
                        bus.disable(mid)
                    next_free_release = now + 1.0
            elif holding and hold:
                cmd = {mid: hold[mid] for mid in body_ids if mid in hold}
                command_position(bus, body_ids, cmd, hold_nm, vel_limit=PLAY_VEL, strict=False)
                # 舵机保持降到 20 Hz，避免串口占满导致按键无响应。
                if servos is not None and now >= next_servo_hold:
                    servos.write_degrees({mid: hold[mid] for mid in servos.ids if mid in hold})
                    next_servo_hold = now + 0.05
            time.sleep(0.005)
    finally:
        keys.close()
        try:
            if body_ids:
                if not hold:
                    try:
                        hold = sample_motor_deg(bus, body_ids, follow)
                    except OSError as exc:
                        if not _is_can_lost(exc):
                            raise
                        _recover_can(bus)
                        hold = sample_motor_deg(bus, body_ids, follow)
                    if servos is not None:
                        hold.update(servos.read_degrees())
                safe_release(bus, cfg, body_ids, hold, hold_nm, servos, None)
                servos = None
        except Exception as exc:
            print(f"卸力流程异常: {exc}", flush=True)
            try:
                if _is_can_lost(exc) or isinstance(exc, OSError):
                    _recover_can(bus)
            except Exception:
                pass
            for mid in online:
                try:
                    bus.disable(mid)
                except OSError:
                    pass
            if servos is not None:
                servos.release()
        bus.close()
    return 0


def bash_completion_script() -> str:
    """供 eval \"$(python3 play.py completion)\"：注册 play-twin 命令与 Tab 补全。"""
    play_py = str((HERE / "play.py").resolve())
    csv_dir = str(CSV_DIR.resolve())
    return f"""
play-twin() {{
  python3 "{play_py}" "$@"
}}
_play_twin_complete() {{
  local cur cmd
  COMPREPLY=()
  cur="${{COMP_WORDS[COMP_CWORD]}}"
  if (( COMP_CWORD == 1 )); then
    COMPREPLY=( $(compgen -W "list play record completion" -- "$cur") )
    return 0
  fi
  cmd="${{COMP_WORDS[1]}}"
  if [[ "$cmd" == play ]]; then
    if [[ "$cur" == -* ]]; then
      COMPREPLY=( $(compgen -W "--dry-run" -- "$cur") )
      return 0
    fi
    local clips="" f
    for f in "{csv_dir}"/*.csv; do
      [[ -e "$f" ]] || continue
      clips+=" $(basename "$f" .csv)"
    done
    COMPREPLY=( $(compgen -W "$clips" -- "$cur") )
    return 0
  fi
  if [[ "$cmd" == completion ]]; then
    COMPREPLY=( $(compgen -W "--install" -- "$cur") )
  fi
  return 0
}}
complete -o nospace -F _play_twin_complete play-twin
""".strip()


def install_bash_completion() -> int:
    marker = "# play_twin tab completion"
    line = f'eval "$(python3 {HERE / "play.py"} completion)"  {marker}'
    bashrc = Path.home() / ".bashrc"
    text = bashrc.read_text(encoding="utf-8") if bashrc.exists() else ""
    if marker in text:
        print(f"已在 {bashrc} 里。当前终端: eval \"$(python3 {HERE / 'play.py'} completion)\"")
        return 0
    with bashrc.open("a", encoding="utf-8") as fh:
        fh.write(f"\n{line}\n")
    print(f"已写入 {bashrc}。")
    print("当前终端立刻生效:")
    print(f'  eval "$(python3 {HERE / "play.py"} completion)"')
    print("之后可用: play-twin play <Tab>")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="数字孪生关节序列播放/记录（忽略 1/6 号轮子输出）")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="列出 csv_file 下的轨迹")
    play = sub.add_parser("play", help="播放轨迹")
    play.add_argument("clip", help="文件名、stem，或相对/绝对路径")
    play.add_argument("--dry-run", action="store_true", help="只解析 CSV，不连电机")
    sub.add_parser("record", help="示教记录 50 Hz，保存孪生 CSV 到 csv_file")
    comp = sub.add_parser("completion", help="输出 bash Tab 补全脚本（可 eval）")
    comp.add_argument("--install", action="store_true", help="写入 ~/.bashrc")
    args = parser.parse_args(argv)
    if args.cmd == "list":
        return list_clips()
    if args.cmd == "record":
        return record_session()
    if args.cmd == "completion":
        if args.install:
            return install_bash_completion()
        print(bash_completion_script())
        return 0
    return play_clip(args.clip, dry_run=args.dry_run)


if __name__ == "__main__":
    raise SystemExit(main())
