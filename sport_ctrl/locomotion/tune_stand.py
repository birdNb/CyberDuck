#!/usr/bin/env python3
"""足形态站姿微调。键盘操作，50 Hz。

上电卸力等待。按 S 用 3 秒平滑进入站立姿。全部关节进入 HOME 后才能微调。
按 B 卸力，脚本继续等待。不启动步态。保护力矩 1.0 Nm。

按键：
  S       进入站立姿
  B       卸力
  ← →     切换关节
  ↑ ↓     当前关节 ±1°，长按连续快速调节
  回车    保存到 config/leg_stand_offset_deg.json
  q       卸力退出

用法（必须在终端里运行，才能读键盘）：
  sudo python3 sport_ctrl/locomotion/tune_stand.py
"""
from __future__ import annotations

import json
import math
import os
import select
import signal
import sys
import termios
import time
import tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from leg_gait import (  # noqa: E402
    CAN_IDS,
    OFFSET_PATH,
    STAND_VEL,
    HeadServos,
    blend,
    home_motor_deg,
    load_offsets,
    open_can,
    send_pose,
    unload,
)

LOG_DIR = Path(__file__).resolve().parents[1] / "logs"
LOG_PATH = LOG_DIR / "tune_stand.log"
HZ = 50.0
DT = 1.0 / HZ
STAND_S = 3.0
STEP = 1.0
HOME_TOL_DEG = 2.0
FRESH_S = 0.08
STOP_FRAME = bytes([0x01, 0x00])

# 按电机号排，方便左右键顺着腿走。
TUNE_IDS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 11, 13, 14)
NAMES = {
    1: "右踝",
    2: "右小腿",
    3: "右髋pitch",
    4: "右髋roll",
    5: "右髋yaw",
    6: "左踝",
    7: "左小腿",
    8: "左髋pitch",
    9: "左髋roll",
    10: "左髋yaw",
    11: "头pitch",
    12: "颈pitch",
    13: "头yaw",
    14: "头roll",
}

g_stop = False


def cmd_deg(value: float) -> float:
    """控制指令保留一位小数。"""
    return float(f"{float(value):.1f}")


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


class CanPacketLog:
    def __init__(self) -> None:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = LOG_DIR / f"tune_stand_can_{stamp}.log"
        self.fp = self.path.open("a", encoding="utf-8")
        self.fp.write("# time dir can_id dlc data\n")
        self.fp.flush()

    def write(self, direction: str, can_id: int, data: bytes) -> None:
        stamp = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"
        payload = " ".join(f"{b:02X}" for b in data)
        self.fp.write(f"{stamp} {direction} 0x{can_id:05X} [{len(data)}] {payload}\n")
        self.fp.flush()

    def close(self) -> None:
        try:
            self.fp.flush()
            self.fp.close()
        except OSError:
            pass


def attach_can_log(bus, packet_log: CanPacketLog) -> None:
    orig_send = bus.can.send
    orig_recv = bus.can.recv

    def send(can_id: int, data: bytes, extended: bool = True) -> None:
        packet_log.write("TX", can_id & 0x1FFFFFFF, bytes(data))
        orig_send(can_id, data, extended)

    def recv(timeout=0.05):
        frame = orig_recv(timeout)
        if frame is not None and not frame.error:
            packet_log.write("RX", frame.arb_id, frame.data)
        return frame

    bus.can.send = send
    bus.can.recv = recv


def on_stop(*_args) -> None:
    global g_stop
    g_stop = True


def gait_busy() -> bool:
    try:
        import subprocess

        out = subprocess.check_output(["pgrep", "-af", "locomotion/leg_gait.py"], text=True)
    except (OSError, subprocess.CalledProcessError):
        return False
    return "leg_gait.py" in out


def base_home_deg() -> dict[int, float]:
    return home_motor_deg({})


def offsets_from_target(target: dict[int, float]) -> dict[int, float]:
    base = base_home_deg()
    out = {}
    for mid in TUNE_IDS:
        delta = cmd_deg(target.get(mid, 0.0) - base.get(mid, 0.0))
        if abs(delta) >= 0.05:
            out[mid] = delta
    return out


def save_offsets(target: dict[int, float]) -> dict[int, float]:
    offsets = offsets_from_target(target)
    payload = {
        "note": "站姿微调，单位度，加在电机目标角上。键是电机号。",
        "offset_deg": {str(mid): offsets[mid] for mid in sorted(offsets)},
    }
    OFFSET_PATH.parent.mkdir(parents=True, exist_ok=True)
    OFFSET_PATH.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return offsets


class Keys:
    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("需要在终端里运行，才能读键盘方向键。")
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        self.buf = b""
        tty.setcbreak(self.fd)

    def _fill(self) -> None:
        while select.select([sys.stdin], [], [], 0)[0]:
            chunk = os.read(self.fd, 32)
            if not chunk:
                break
            self.buf += chunk

    def poll(self) -> str:
        self._fill()
        if not self.buf:
            return ""
        if self.buf.startswith(b"\x1b"):
            if len(self.buf) < 3:
                # 方向键是 ESC [ A/B/C/D。字节没收齐时先留着，避免把末尾 B 当成卸力。
                if select.select([sys.stdin], [], [], 0.02)[0]:
                    self._fill()
                if len(self.buf) < 3 and self.buf == b"\x1b":
                    self.buf = b""
                    return ""
                if len(self.buf) < 3:
                    return ""
            seq = self.buf[:3]
            self.buf = self.buf[3:]
            return {
                b"\x1b[D": "left",
                b"\x1b[C": "right",
                b"\x1b[A": "up",
                b"\x1b[B": "down",
            }.get(seq, "")
        raw = self.buf[:1]
        self.buf = self.buf[1:]
        if raw in (b"s", b"S"):
            return "stand"
        if raw in (b"b", b"B"):
            return "unload"
        if raw in (b"\r", b"\n"):
            return "enter"
        if raw in (b"q", b"Q"):
            return "quit"
        return ""

    def close(self) -> None:
        if self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None


def measured_deg(pos: dict[int, float], yaw: float, roll: float) -> dict[int, float]:
    out = {mid: math.degrees(pos[mid]) for mid in CAN_IDS if mid in pos}
    out[13] = yaw
    out[14] = roll
    return out


def show(target: dict[int, float], meas: dict[int, float], index: int) -> None:
    mid = TUNE_IDS[index]
    err = meas.get(mid, float("nan")) - target[mid]
    say(
        f"> {mid:2d} {NAMES[mid]}  目标 {target[mid]:+6.1f}°  "
        f"实测 {meas.get(mid, float('nan')):+6.1f}°  误差 {err:+5.1f}°"
    )
    bits = []
    for i, jid in enumerate(TUNE_IDS):
        mark = ">" if i == index else " "
        bits.append(f"{mark}{jid}:{target[jid]:+5.1f}")
    say("  ".join(bits))


def apply_tune_key(key: str, target: dict[int, float], index: int) -> tuple[dict[int, float], int, str]:
    if key == "left":
        return target, (index - 1) % len(TUNE_IDS), "show"
    if key == "right":
        return target, (index + 1) % len(TUNE_IDS), "show"
    mid = TUNE_IDS[index]
    if key == "up":
        target[mid] = cmd_deg(target[mid] + STEP)
        return target, index, "show"
    if key == "down":
        target[mid] = cmd_deg(target[mid] - STEP)
        return target, index, "show"
    if key == "enter":
        return target, index, "enter"
    return target, index, ""


def fresh_pos(bus) -> dict[int, float]:
    now = time.monotonic()
    pos = {}
    for mid in CAN_IDS:
        st = bus.motors[mid].state
        if st.t_pos > 0 and now - st.t_pos < FRESH_S:
            pos[mid] = st.position
    return pos


def poll_feedback(bus) -> dict[int, float]:
    for mid in CAN_IDS:
        bus.read_status(mid)
    try:
        bus.collect(timeout=0.006)
    except OSError:
        pass
    return fresh_pos(bus)


def hold_unloaded(bus, servos: HeadServos) -> None:
    for mid in CAN_IDS:
        try:
            bus.send_cmd(mid, STOP_FRAME, reply=False)
        except OSError:
            pass
    servos.release()


def home_status(
    meas: dict[int, float],
    target: dict[int, float],
    servos_ok: bool,
) -> tuple[bool, float, list[str]]:
    missing = [mid for mid in CAN_IDS if mid not in meas]
    late = []
    worst = 0.0
    for mid in CAN_IDS:
        if mid not in meas:
            continue
        err = abs(meas[mid] - target[mid])
        worst = max(worst, err)
        if err > HOME_TOL_DEG:
            late.append(f"{mid}{NAMES[mid]} {meas[mid] - target[mid]:+.1f}°")
    if servos_ok:
        for mid in (13, 14):
            err = abs(meas.get(mid, 0.0) - target[mid])
            worst = max(worst, err)
            if err > HOME_TOL_DEG:
                late.append(f"{mid}{NAMES[mid]} {meas.get(mid, 0.0) - target[mid]:+.1f}°")
    ready = not missing and not late
    detail = []
    if missing:
        detail.append("反馈不全 " + ",".join(str(m) for m in missing))
    detail.extend(late)
    return ready, worst, detail


def main() -> int:
    if gait_busy():
        say("步态进程还占着 CAN。先停掉 leg_gait.py。")
        return 2
    if not sys.stdin.isatty():
        say("需要在终端里运行，才能用键盘 S / B / 方向键。")
        return 2

    signal.signal(signal.SIGINT, on_stop)
    signal.signal(signal.SIGTERM, on_stop)

    saved = load_offsets()
    home = {mid: cmd_deg(val) for mid, val in home_motor_deg(saved).items()}
    target = {mid: home[mid] for mid in TUNE_IDS}
    say("足形态站姿微调。保护力矩 1.0 Nm。控制频率 50 Hz。不启动步态。")
    say("HOME 电机目标角（度，已含已保存微调）：")
    for mid in TUNE_IDS:
        say(f"  {mid:2d} {NAMES[mid]:<10s} {target[mid]:+6.1f}")

    bus, _found = open_can()
    packet_log = CanPacketLog()
    attach_can_log(bus, packet_log)
    keys = None
    say(f"CAN 报文写入 {packet_log.path}")
    servos = HeadServos()
    keys = Keys()
    say("已卸力。按 S 用 3 秒进入站立姿，按 B 卸力。")
    say("全部关节进入 HOME 后才能微调：左右切换关节，上下 ±1°，长按连续快速调节，回车保存，q 退出。")

    index = 0
    phase = "wait"
    slew_from: dict[int, float] = {}
    slew_t0 = 0.0
    next_tick = time.monotonic()
    next_print = 0.0

    try:
        pos = poll_feedback(bus)
        yaw, roll = servos.read()
        if len(pos) < 12:
            say(f"关节反馈不全，在线 {sorted(pos)}，拒绝启动。")
            return 1
        meas = measured_deg(pos, yaw, roll)
        say("当前关节角：")
        for mid in TUNE_IDS:
            say(f"  {mid:2d} {NAMES[mid]:<10s} {meas.get(mid, float('nan')):+6.1f}")

        while not g_stop:
            now = time.monotonic()
            if bus.recover_if_stalled():
                attach_can_log(bus, packet_log)
                say("CAN 回包中断，已重连适配器。")
                if phase == "wait":
                    unload(bus, servos)
            pos = poll_feedback(bus)
            yaw, roll = servos.read()
            meas = measured_deg(pos, yaw, roll)
            key = keys.poll()

            if key == "quit":
                say("退出。")
                break
            if key == "unload":
                left = []
                try:
                    left = bus.disable_all(CAN_IDS, rounds=8)
                except Exception:
                    left = list(CAN_IDS)
                servos.release()
                attach_can_log(bus, packet_log)
                phase = "wait"
                if left:
                    say(f"B：停止帧已发，但仍未确认卸力 {left}。")
                else:
                    say("B：已卸力。再按 S 进入站立姿。")
            elif key == "stand" and phase == "wait":
                if len(pos) < 12:
                    say("关节反馈不全，暂不站立。")
                else:
                    target = {mid: home[mid] for mid in TUNE_IDS}
                    slew_from = {mid: cmd_deg(meas.get(mid, 0.0)) for mid in TUNE_IDS}
                    slew_t0 = now
                    phase = "slew"
                    index = 0
                    say(f"S：开始 {STAND_S:.0f} 秒平滑进入站立姿。")

            if phase == "wait":
                hold_unloaded(bus, servos)
            elif phase == "slew":
                u = (now - slew_t0) / STAND_S
                send_pose(
                    bus,
                    servos,
                    {mid: cmd_deg(val) for mid, val in blend(slew_from, target, u).items()},
                    STAND_VEL,
                )
                if u >= 1.0:
                    phase = "settle"
                    say("3 秒过渡结束，继续追 HOME。全部关节到位后才能微调。")
            elif phase == "settle":
                send_pose(bus, servos, target, STAND_VEL)
                ready, worst, detail = home_status(meas, target, servos.ok)
                if ready:
                    phase = "tune"
                    say(f"全部关节已进入 HOME，最大误差 {worst:.1f}°。开始微调。")
                    show(target, meas, index)
            elif phase == "tune":
                target, index, action = apply_tune_key(key, target, index)
                if action == "enter":
                    offsets = save_offsets(target)
                    home = {mid: cmd_deg(val) for mid, val in home_motor_deg(offsets).items()}
                    say(f"已保存 {OFFSET_PATH}")
                    if offsets:
                        say("偏移：" + ", ".join(f"{k}:{v:+.1f}°" for k, v in sorted(offsets.items())))
                    else:
                        say("当前目标与仿真 HOME 一致，偏移为空。")
                    show(target, meas, index)
                elif action == "show":
                    show(target, meas, index)
                send_pose(bus, servos, target, STAND_VEL)

            if now >= next_print:
                next_print = now + 1.0
                if phase == "tune":
                    mid = TUNE_IDS[index]
                    err = meas.get(mid, float("nan")) - target[mid]
                    _ready, worst, _detail = home_status(meas, target, servos.ok)
                    say(
                        f"tune  {mid} {NAMES[mid]}  目标 {target[mid]:+.1f}  "
                        f"实测 {meas.get(mid, float('nan')):+.1f}  误差 {err:+.1f}  "
                        f"n={len(pos)}  max {worst:.1f}"
                    )
                elif phase == "settle":
                    ready, worst, detail = home_status(meas, target, servos.ok)
                    say(
                        f"settle  n={len(pos)}  max {worst:.1f}°  "
                        + ("到位" if ready else "未齐 " + " ".join(detail))
                    )
                elif phase == "slew":
                    say(f"slew  n={len(pos)}  1号 {meas.get(1, float('nan')):+.1f}°")
                elif phase == "wait":
                    one = meas.get(1, float("nan"))
                    say(f"wait  n={len(pos)}  1号 {one:+.1f}°  已卸力，按 S 进入站立姿")

            next_tick += DT
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()
    finally:
        if keys is not None:
            keys.close()
        unload(bus, servos)
        bus.close()
        packet_log.close()
        say("电机已卸力，微调程序退出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
