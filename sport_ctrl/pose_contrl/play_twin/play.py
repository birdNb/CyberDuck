#!/usr/bin/env python3
"""数字孪生动作序列播放器。

解析 play_twin/csv_file 下的关节轨迹 CSV（URDF 弧度），按时序下发到实机。
1 / 6 号轮子列会被读取但永不输出。13–15 号走串口舵机。
CSV 按 twin_sign.yaml 的符号转成电机角。

启动后先平滑进入 pose_config 的 drive（与轮行长按 Y 同姿态）并待机；
收到播放指令后再平滑过渡到首帧并播放。帧间用 smootherstep，避免阶跃/过冲。

用法：
  python3 play.py list
  python3 play.py play 1854_joints
  python3 play.py completion --install   # 安装 Tab 补全
  eval "$(python3 play.py completion)"   # 当前终端生效 → play-twin play <Tab>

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
PLAY_HZ = 100.0
# 播放时位置环速度上限要够跟轨迹；过渡段仍靠时长控制平滑。
PLAY_VEL = 8.0
# 关键帧到位容差与单帧最长等待（超时仍前进并告警，避免卡死）。
KEYFRAME_TOL_DEG = 0.5
KEYFRAME_TIMEOUT_S = 5.0


def load_twin_signs(path: Path = SIGN_YAML) -> dict[int, float]:
    """从 twin_sign.yaml 读取 motor_deg = sign * degrees(urdf_rad)。"""
    try:
        import yaml
    except ImportError as exc:
        raise SystemExit("缺少 PyYAML，请先: pip install pyyaml") from exc
    if not path.is_file():
        raise SystemExit(f"缺少方向校准文件: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    signs = data.get("signs") or data
    out: dict[int, float] = {}
    for key, val in signs.items():
        mid = int(key)
        if isinstance(val, dict):
            sign = float(val.get("sign", 1))
        else:
            sign = float(val)
        if abs(sign) < 1e-9:
            raise SystemExit(f"{path.name}: ID {mid} 的 sign 不能为 0")
        out[mid] = 1.0 if sign > 0 else -1.0
    if not out:
        raise SystemExit(f"{path.name} 里没有 signs")
    return out


SIM_TO_MOTOR_SIGN = load_twin_signs()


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

    def write_degrees(self, relative_deg: dict[int, float]) -> None:
        if not self.ok:
            return
        for mid, deg in relative_deg.items():
            name = self.name_of.get(mid)
            if name is None:
                continue
            cfg = self.ctrl.configs[name]
            if mid == 15:
                angle = cfg.center_deg + max(0.0, deg)
                torque_limit = 800
            else:
                angle = 180.0 + deg
                torque_limit = 300
            try:
                self.ctrl.torque(name, True)
                self.ctrl.set_angle(name, angle, speed=0, acceleration=0, torque_limit=torque_limit)
            except Exception as exc:
                print(f"舵机 ID {mid} 写入失败: {exc}", flush=True)

    def release(self) -> None:
        if not self.ok:
            return
        for name in list(self.ctrl.configs):
            try:
                self.ctrl.torque(name, False)
            except Exception:
                pass
        try:
            self.bus.close()
        except Exception:
            pass
        self.ok = False


def open_servos(ids: list[int], cfg: dict) -> ServoTwin | None:
    want = [mid for mid in ids if mid in SERVO_IDS]
    if not want:
        return None
    try:
        twin = ServoTwin(want, cfg.get("neck") or {})
    except Exception as exc:
        print(f"串口舵机未打开（{exc}）。13–15 本趟不播。")
        return None
    return twin if twin.ok else None


def _poll_one_deg(bus, mid: int) -> float | None:
    """读一台反馈角（度）；失败返回 None。"""
    motor = bus.motors[mid]
    try:
        bus.can.flush_rx(8)
        motor.state.t_pos = 0.0
        bus.read_status(mid)
        bus.collect(timeout=0.02)
        if not _position_fresh(motor, max_age_s=0.3):
            bus.read_voltage(mid)
            bus.collect(timeout=0.02)
        if _position_fresh(motor, max_age_s=0.3):
            return motor.state.position / DEG
    except OSError:
        return None
    return None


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
    cursor = 0
    period = 1.0 / PLAY_HZ
    while True:
        key = keys.poll()
        if key in ("q", "Q"):
            return "quit"
        if key == " ":
            return "pause"

        issue(bus, can_ids, target, torque, PLAY_VEL, servos)
        if not can_ids:
            return "reached"

        mid = can_ids[cursor % len(can_ids)]
        cursor += 1
        pos = _poll_one_deg(bus, mid)
        if pos is not None:
            fresh[mid] = (time.monotonic(), pos)

        far: list[tuple[int, float]] = []
        missing: list[int] = []
        now = time.monotonic()
        for joint_id in can_ids:
            item = fresh.get(joint_id)
            if item is None or now - item[0] > 1.5:
                missing.append(joint_id)
                continue
            err = abs(item[1] - target[joint_id])
            if err > tol_deg:
                far.append((joint_id, err))

        if not missing and not far:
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
                if missing:
                    bits.append(f"等反馈 {missing}")
                if far:
                    bits.append(
                        " ".join(f"{jid}:{err:.1f}°" for jid, err in sorted(far)[:4])
                    )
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
    print(
        "轨迹已按仿真→电机符号转换；drive 待机姿态仍用 pose_config 电机角。",
        flush=True,
    )
    print(
        f"播放按关键帧推进：CAN 关节到位 ±{KEYFRAME_TOL_DEG}° 后再进下一帧（共 {n_frames} 帧）。",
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
    # idle：drive 待机；playing / paused：按关键帧索引推进。
    state = "idle"
    frame_i = 0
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
                result = wait_keyframe(
                    bus,
                    can_ids,
                    frames_deg[0],
                    torque,
                    keys,
                    servos,
                    label="起点",
                )
                hold = dict(frames_deg[0])
                if result == "quit":
                    return hold
                if result == "pause":
                    state = "paused"
                    frame_i = 0
                    print("暂停在起点", flush=True)
                    continue
                state = "playing"
                frame_i = 1  # 起点已确认到位
                print("播放（关键帧到位制）", flush=True)
            elif state == "playing":
                state = "paused"
                print(f"暂停 @ 帧 {frame_i + 1}/{n_frames}", flush=True)
            elif state == "paused":
                state = "playing"
                print(f"继续 @ 帧 {frame_i + 1}/{n_frames}", flush=True)

        if state == "playing":
            if frame_i >= n_frames:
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
                frame_i = 0
                print(f"已在 {IDLE_POSE} 待机。空格再播，q 退出。", flush=True)
                continue

            hold = dict(frames_deg[frame_i])
            # 与上一帧几乎相同则跳过等待，避免静止段卡顿。
            if frame_i > 0:
                prev = frames_deg[frame_i - 1]
                max_d = max(abs(hold[mid] - prev[mid]) for mid in can_ids) if can_ids else 0.0
                if max_d <= KEYFRAME_TOL_DEG:
                    issue(bus, can_ids, hold, torque, PLAY_VEL, servos)
                    frame_i += 1
                    continue

            result = wait_keyframe(
                bus,
                can_ids,
                hold,
                torque,
                keys,
                servos,
                label=f"{frame_i + 1}/{n_frames}",
            )
            if result == "quit":
                return hold
            if result == "pause":
                state = "paused"
                print(f"暂停 @ 帧 {frame_i + 1}/{n_frames}", flush=True)
                continue
            # reached 或 timeout：推进
            frame_i += 1
            if frame_i % 25 == 0 or frame_i >= n_frames:
                print(f"关键帧 {min(frame_i, n_frames)}/{n_frames}", flush=True)
            continue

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


def _force_can_up(iface: str = "can0") -> None:
    """PCAN USB 掉线重挂后 can0 常停在 DOWN，强制跑 setup。"""
    setup = REPO / "motor" / "setup_can0.sh"
    print(f"强制重启 {iface}: {setup}", flush=True)
    try:
        subprocess.check_call([str(setup), iface])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"抬起 {iface} 失败: {exc}") from exc


def _open_bus_with_can_retry(scan_cfg: dict):
    """扫不到关节时重启 can0 再扫一次（应对 PCAN urb abort / DOWN）。"""
    try:
        return open_bus(scan_cfg)
    except SystemExit as first:
        msg = str(first)
        if "没有在线关节" not in msg and "处于 DOWN" not in msg and "不存在" not in msg:
            raise
        print(f"{msg} → 尝试重启 PCAN 后重扫。", flush=True)
        iface = str(scan_cfg.get("interface", "can0"))
        _force_can_up(iface)
        return open_bus(scan_cfg)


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
            if not hold:
                hold = read_degrees(bus, can_ids, strict=False)
            torque = abs(float(cfg.get("torque_nm", 2.0)))
            try:
                safe_release(bus, cfg, can_ids, hold, torque, servos, keys)
                released = True
                servos = None
            except Exception as exc:
                print(f"安全卸力失败: {exc}", flush=True)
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
    COMPREPLY=( $(compgen -W "list play completion" -- "$cur") )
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
    parser = argparse.ArgumentParser(description="数字孪生关节序列播放（忽略 1/6 号轮子）")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="列出 csv_file 下的轨迹")
    play = sub.add_parser("play", help="播放轨迹")
    play.add_argument("clip", help="文件名、stem，或相对/绝对路径")
    play.add_argument("--dry-run", action="store_true", help="只解析 CSV，不连电机")
    comp = sub.add_parser("completion", help="输出 bash Tab 补全脚本（可 eval）")
    comp.add_argument("--install", action="store_true", help="写入 ~/.bashrc")
    args = parser.parse_args(argv)
    if args.cmd == "list":
        return list_clips()
    if args.cmd == "completion":
        if args.install:
            return install_bash_completion()
        print(bash_completion_script())
        return 0
    return play_clip(args.clip, dry_run=args.dry_run)


if __name__ == "__main__":
    raise SystemExit(main())
