#!/usr/bin/env python3
"""站立姿态下的轮行驾驶：手柄控制 6 号（左轮）和 1 号（右轮）。

流程：扫描全部关节 → 柔性进入 stand 站立姿态 →
1 号和 6 号改为速度控制，其余关节保持站立角 → 监听手柄开车。
上电后轮子不转，不做自检和倒计时，启动直接进入站立。

手柄（北通，/dev/input/js0，和 watch_policy.py 同一套轴号）：
  左摇杆上下：前进 / 后退。默认半速，按住 LT 才到全速，起步和松杆都走斜坡
  左摇杆左右：行进中转弯（差速）
  右摇杆左右：原地自转
  右摇杆上下：只升降双腿。髋 pitch 和膝（2、3、7、8 号）在收缩点
    （drive 姿态）和伸直点（extended 姿态，腿物理伸直时的实测读数）之间
    逐关节一一对应插值：推上升高，拉下降低。零位不准，所以不拟合到 0。
    脖子不跟右摇杆。自平衡只改两侧髋 pitch。
  A 键：站立后触发前左翻滚策略（再按 A 或满 5s 退出）。
  B 键：卸力停下，程序不退出。卸力等待时 RB 仍可开头部表演，长按 Y 再进入驾驶
  X 键：切换灯效（和 watch_policy.py 同一套灯环）
  Y 键：关闭 / 打开实时平衡（起立后默认开，只用两侧髋）
  RB：开关头部随机张望（默认关闭）。打开后头、脖子、yaw、roll 按 head_play 张望，嘴和短叫声一起张合
  扳机：嘴舵机张开（上限 30°）。短按短叫，按住满 3 秒才长鸣
  进入驾驶后前 3 秒不发轮速；摇杆同时卡在 ±0.5 视为错误模式，指令作废
  十字键上下：喇叭音量，一格 5%，松开保持
  十字键左右：左右侧倾。目标在 pose_config.yaml 的 lean_left / lean_right。
    抬起侧的膝和髋 pitch 伸向 0，压低侧保持收缩，髋 roll 同时偏。
    默认 50%，按住 LT 到 100%。侧出和回中都是 12°/s，避免腿突然伸直把车身弹起来

全程力矩保护默认 1 N·m：站立保持、升降和轮电机共用该上限。
驾驶只用手柄，不用键盘。站姿微调见 wheel_run/tune_zero.py。

启动后先扫描（默认卸力）。卸力等待时 RB 可开头部表演，腿保持卸力；
长按 Y 才柔性进入轮行姿态 drive。1 / 6 号为轮电机，姿态到位后切速度控制。

按 B：轮速归零（轮子不追位置）→ 腿和脖子走到卸力姿态并确认到位 →
逐台回读到停止模式后停住；卸力等待时 RB 仍可表演，长按 Y 再进入。Ctrl+C 才关总线退出。

用法（在 sport_ctrl 目录）：
  python3 wheel_run/wheel_drive.py
  python3 wheel_run/wheel_drive.py --vmax 6
  python3 wheel_run/wheel_drive.py --swap-wheels
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import random
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "IMU"))

ROOT = REPO / "motor"
RUN_DIR = Path(__file__).resolve().parent
POSE_CONFIG = REPO / "sport_ctrl" / "pose_contrl" / "pose_config.yaml"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(RUN_DIR))
sys.path.insert(0, str(ROOT / "pose_contrl"))

import pose
from getup_policy import GetupPolicy
from roulade_policy import RouladePolicy
from ht_can import (
    MODE_POS_VEL_TQE,
    MODE_STOP,
    QUERY_STATUS,
    QUERY_TEMP,
    Motor,
    MotorBus,
    pos_from_int,
)
from wheel_speed import (
    MODE_VELOCITY,
    battery_percent,
    battery_text,
    send_speed,
    yellow_nm,
)

# 实机安装：6 号是左轮，1 号是右轮。
WHEEL_LEFT = 6
WHEEL_RIGHT = 1
WHEELS = (WHEEL_LEFT, WHEEL_RIGHT)


def confirm_all_released(bus: MotorBus, ids, wheel_ids, abort) -> list:
    """逐台发停止，并用 0x0C 回读。连续两次读到停止模式才算卸力。

    轮子只在开头写一次 0 速。确认循环里再写速度会把轮子拉回速度模式，
    停止帧刚生效又被冲掉，1 号就会一直停在模式 0x05。
    轮子速度已经接近 0、停止帧也发过数次，就不再死等模式字节。
    abort() 为真（再按一次 Ctrl+C）时返回还没确认的 ID。
    """
    wheels = {int(mid) for mid in wheel_ids}
    for _ in range(4):
        for mid in wheels:
            motor = bus.motors.get(mid)
            if motor is None:
                continue
            try:
                send_speed(bus, motor, 0.0, 0.0, reply=False)
            except OSError:
                time.sleep(0.02)
        time.sleep(0.02)
    pending = [int(mid) for mid in ids if mid in bus.motors]
    streak = {mid: 0 for mid in pending}
    stop_sent = {mid: 0 for mid in pending}
    last_print = 0.0
    bus.can.flush_rx(64)
    if pending:
        print("确认卸力中。再按一次 Ctrl+C 可放弃等待。", flush=True)
    while pending:
        if abort():
            print(f"再次中断，这些关节还没确认卸力: {pending}", flush=True)
            return pending
        still = []
        for mid in pending:
            motor = bus.motors[mid]
            try:
                bus.can.flush_rx(8)
                t_send = time.monotonic()
                motor.state.mode = 0
                motor.state.t_pos = 0.0
                bus.send_cmd(mid, bytes([MODE_STOP, QUERY_TEMP]), reply=False)
                bus.collect(0.04)
                if mid in wheels:
                    bus.read_status(mid)
                    bus.collect(0.03)
            except OSError:
                time.sleep(0.03)
                streak[mid] = 0
                still.append(mid)
                continue
            stop_sent[mid] += 1
            mode_ok = motor.state.t_rx >= t_send and motor.state.mode == MODE_STOP
            wheel_idle = (
                mid in wheels
                and stop_sent[mid] >= 4
                and motor.state.t_pos >= t_send
                and abs(motor.state.velocity) < 0.4
            )
            if mode_ok or wheel_idle:
                streak[mid] += 1
            else:
                streak[mid] = 0
            if streak[mid] < 2:
                still.append(mid)
        pending = still
        now = time.monotonic()
        if pending and now - last_print >= 0.8:
            bits = []
            for mid in pending:
                motor = bus.motors[mid]
                bits.append(f"{mid}:模式0x{motor.state.mode:02X}")
            print(f"等待卸力确认: {', '.join(bits)}", flush=True)
            last_print = now
    print("全部关节已确认卸力。", flush=True)
    return []
# 头颈组件（12 关节机：11/12；旧 13/14 若不在线会自动跳过）。
NECK_IDS = (11, 12, 13, 14)
# 升降组件：双腿髋 pitch 和膝。左腿髋 8 膝 7，右腿髋 3 膝 2。
LIFT_IDS = (2, 3, 7, 8)
# 髋 roll：右 4、左 9。中位 0；右肩向下为正（和 IMU wx>0 一致）。
# 侧倾同时动膝、髋 pitch：抬起侧伸直，压低侧保持收缩。目标在 yaml。
ROLL_IDS = (4, 9)
LEAN_LEG_IDS = (2, 3, 7, 8)
# 侧出和回中同一速率。抬起侧的腿在伸直，太快会把车身弹离地面。
ROLL_RATE_DEG_S = 12.0
LOG_DIR = RUN_DIR.parent / "logs" / "diagnostics"
diag = None


def prune_csv_logs(directory: Path, prefix: str, keep: int = 10) -> None:
    """同一前缀的 *.csv 只留最新 keep 个。前缀后须是时间戳数字，避免 drive_ 误匹配 drive_cpp_。"""
    if keep < 1 or not directory.is_dir():
        return
    hits: list[Path] = []
    for p in directory.iterdir():
        name = p.name
        if not (p.is_file() and name.startswith(prefix) and name.endswith(".csv")):
            continue
        if len(name) <= len(prefix) or not name[len(prefix)].isdigit():
            continue
        hits.append(p)
    if len(hits) <= keep:
        return
    hits.sort(key=lambda x: x.stat().st_mtime, reverse=True)
    for old in hits[keep:]:
        try:
            old.unlink()
            print(f"日志清理：删除 {old}", flush=True)
        except OSError:
            pass


def can_counters(iface: str = "can0") -> dict[str, int]:
    base = Path(f"/sys/class/net/{iface}/statistics")
    out: dict[str, int] = {}
    for key in ("tx_packets", "rx_packets", "tx_errors", "rx_errors", "tx_dropped", "rx_dropped"):
        try:
            out[key] = int((base / key).read_text(encoding="utf-8").strip())
        except (OSError, ValueError):
            out[key] = -1
    return out


def note(msg: str) -> None:
    if diag is not None:
        diag.event(msg)


class DriveDiag:
    """驾驶排查日志。主循环卡住时由旁路线程写下停在哪一步，CSV 写不出来的那一段靠它留下。"""

    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._f = path.open("a", encoding="utf-8", buffering=1)
        self.phase = "init"
        self.beat = time.monotonic()
        self.snap = (0.0, 0.0, 0.0)
        self.can_send_fail = 0
        self._stop = False
        self._lock = threading.Lock()
        self._can_prev = can_counters()
        self._thread = threading.Thread(target=self._watch, name="drive-diag", daemon=True)
        self._thread.start()
        self.event(f"排查日志 {path}")
        self.event("can " + self._fmt(self._can_prev))

    def mark(self, phase: str) -> None:
        now = time.monotonic()
        held = now - self.beat
        prev = self.phase
        self.phase = phase
        self.beat = now
        if held >= 0.04 and prev not in ("sleep", "init"):
            fwd, left, right = self.snap
            self.event(
                f"慢 {prev} {held * 1000:.0f}ms 杆{fwd:+.2f} 轮指令 左{left:+.2f} 右{right:+.2f}"
            )

    def event(self, msg: str) -> None:
        line = f"{time.strftime('%H:%M:%S')} {msg}\n"
        with self._lock:
            if self._f.closed:
                return
            self._f.write(line)

    def close(self) -> None:
        self._stop = True
        self._thread.join(timeout=0.4)
        self.event("排查日志关闭")
        with self._lock:
            self._f.close()

    @staticmethod
    def _fmt(cnt: dict[str, int]) -> str:
        return " ".join(f"{key}={cnt.get(key, -1)}" for key in (
            "tx_packets", "rx_packets", "tx_errors", "rx_errors", "tx_dropped", "rx_dropped"
        ))

    def _watch(self) -> None:
        stalled = False
        next_can = time.monotonic() + 1.0
        while not self._stop:
            time.sleep(0.05)
            if self._stop:
                break
            age = time.monotonic() - self.beat
            if age >= 0.25:
                fwd, left, right = self.snap
                self.event(
                    f"主循环卡住 phase={self.phase} 已{age * 1000:.0f}ms "
                    f"杆{fwd:+.2f} 轮指令 左{left:+.2f} 右{right:+.2f} "
                    f"发送失败{self.can_send_fail} {self._fmt(can_counters())}"
                )
                stalled = True
                time.sleep(0.45)
                continue
            if stalled:
                self.event(f"主循环恢复 phase={self.phase}")
                stalled = False
            now = time.monotonic()
            if now < next_can:
                continue
            next_can = now + 1.0
            cur = can_counters()
            prev = self._can_prev
            dtx = cur["tx_packets"] - prev["tx_packets"]
            drx = cur["rx_packets"] - prev["rx_packets"]
            bad = any(
                cur[key] > prev[key]
                for key in ("tx_errors", "rx_errors", "tx_dropped", "rx_dropped")
                if cur[key] >= 0 and prev[key] >= 0
            )
            if bad or dtx == 0:
                self.event(
                    f"can 1s tx+{dtx} rx+{drx} "
                    f"tx_err+{cur['tx_errors'] - prev['tx_errors']} "
                    f"rx_err+{cur['rx_errors'] - prev['rx_errors']} "
                    f"tx_drop+{cur['tx_dropped'] - prev['tx_dropped']} "
                    f"rx_drop+{cur['rx_dropped'] - prev['rx_dropped']} "
                    f"发送失败{self.can_send_fail}"
                )
            self._can_prev = cur
DEADZONE = 0.12
# 进入驾驶后这么久内不发轮速，给手柄模式确认和扳机归零留时间。
SPEED_ARM_S = 3.0
# 嘴最大张角（相对闭嘴 center）。
MOUTH_OPEN_MAX_DEG = 30.0


def load_lean_targets(cfg: dict) -> tuple[dict[int, float], dict[int, float]]:
    """读 lean_left / lean_right：髋 roll，以及膝、髋 pitch。缺省一侧伸直、一侧收缩。"""
    defaults = {
        "lean_right": {2: -100.51, 3: -98.39, 4: 20.0, 7: 0.0, 8: 0.0, 9: 20.0},
        "lean_left": {2: 0.0, 3: 0.0, 4: -20.0, 7: 100.51, 8: 98.39, 9: -20.0},
    }
    keep = set(ROLL_IDS) | set(LEAN_LEG_IDS)
    out: dict[str, dict[int, float]] = {}
    for name, fallback in defaults.items():
        try:
            spec = pose.pose_spec(cfg, name)
        except SystemExit:
            out[name] = dict(fallback)
            continue
        joints = {
            int(k): float(v)
            for k, v in (spec.get("joints") or {}).items()
            if int(k) in keep
        }
        if not joints:
            joints = dict(fallback)
        for mid, val in fallback.items():
            joints.setdefault(mid, val)
        out[name] = joints
    return out["lean_left"], out["lean_right"]


def wheel_sign(motor_id: int) -> float:
    """两轮一起取反，摇杆前推是机器人前进。1 号和 6 号安装方向仍相反。"""
    return 1.0 if motor_id == 1 else -1.0


def wheel_chase(motor, vel_rad_s: float) -> tuple[float, float]:
    """速度指令换成当前位置前方的一小段。

    协议位置是 int16，大约 ±3.3 圈就到头。用弧度一直累加会被夹死，
    夹死之后目标等于当前角，轮子力矩为 0。这里直接在原始计数上
    前进大约 1.2 弧度，并按 16 位回绕。
    """
    raw = int(motor.state.raw_pos)
    if abs(vel_rad_s) < 0.08:
        return pos_from_int(raw), 2.0
    lead = int(math.copysign(1900, vel_rad_s))
    target = raw + lead
    if target > 32767:
        target -= 65536
    elif target < -32768:
        target += 65536
    return pos_from_int(target), max(abs(vel_rad_s), 0.8)


def deadzone(v: float) -> float:
    v = max(-1.0, min(1.0, v))
    if abs(v) < DEADZONE:
        return 0.0
    # 死区外重新拉满，手感线性。
    return (abs(v) - DEADZONE) / (1.0 - DEADZONE) * (1.0 if v > 0 else -1.0)


# 启动确认：手柄 Y 需按住这么久才算长按，避免误触。
START_Y_HOLD_S = 1.0


def note_pad_edges(pad: "Gamepad") -> None:
    """把这一拍新按下的键打出来。摇杆和长按判定仍由调用方看 buttons。"""
    if pad.button_y:
        pad.button_y = False
        print("收到手柄 Y。", flush=True)
    if pad.button_a:
        pad.button_a = False
        print("收到手柄 A。", flush=True)
    if pad.button_b:
        pad.button_b = False
        print("收到手柄 B。", flush=True)
    if pad.button_x:
        pad.button_x = False
        print("收到手柄 X。", flush=True)
    if pad.button_rb:
        pad.button_rb = False
        print("收到手柄 RB。", flush=True)


def watch_pad(pad: "Gamepad", seconds: float, on_poll=None) -> None:
    """关节还没齐时也读手柄，避免按键被扫描循环吃掉。"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pad.poll()
        if on_poll is not None:
            on_poll()
        note_pad_edges(pad)
        time.sleep(0.02)


def wait_for_y(
    running,
    bus=None,
    ids: list[int] | None = None,
    stand_deg: dict[int, float] | None = None,
    torque_nm: float = 2.0,
    period: float = 0.02,
    mouth: "Mouth | None" = None,
    led: "LedRing | None" = None,
    pad=None,
) -> bool:
    """卸力等待：长按手柄 Y 进入轮行；RB 可开头部表演，腿始终卸力。不用键盘。"""
    own_pad = pad is None
    if own_pad:
        pad = Gamepad()
    y_down_at: float | None = None
    head: HeadLook | None = None
    neck_ids: list[int] = []
    look_powered = False
    prev_t = time.monotonic()

    def _power_down_head() -> None:
        nonlocal look_powered
        if head is None:
            look_powered = False
            return
        for mid in neck_ids:
            try:
                bus.disable(mid)
            except Exception:
                pass
        head.release_look_servos()
        with head.mouth.io_lock:
            head.servos.clear()
        head.armed = False
        head._last_raw.clear()
        head.phase = "off"
        look_powered = False

    try:
        if bus is not None and mouth is not None and stand_deg is not None and ids is not None:
            neck_ids = [
                mid
                for mid in (HEAD_PITCH_ID, NECK_PITCH_ID)
                if mid in ids and mid in stand_deg
            ]
            head = HeadLook(mouth, stand_deg)
            cur = pose.read_degrees(bus, neck_ids, retries=2, strict=False) if neck_ids else {}
            pitch = float(cur.get(HEAD_PITCH_ID, stand_deg.get(HEAD_PITCH_ID, 0.0)))
            neck = float(cur.get(NECK_PITCH_ID, stand_deg.get(NECK_PITCH_ID, 0.0)))
            head.pose["pitch"] = pitch
            head.pose["neck"] = neck
            head.goals["pitch"] = pitch
            head.goals["neck"] = neck
            head.rest = {
                "pitch": pitch,
                "neck": neck,
                "yaw": float(stand_deg.get(HEAD_YAW_ID, 0.0)),
                "roll": float(stand_deg.get(HEAD_ROLL_ID, 0.0)),
            }
            head.center_yaw(release_torque=True)
            print(
                "卸力等待中：RB 可开头部表演（腿保持卸力）；"
                f"十字键上下调音量；长按 Y {START_Y_HOLD_S:.0f} 秒进入轮行。",
                flush=True,
            )

        volume = DuckVolume(mouth.speaker if mouth is not None else None)

        while running():
            now = time.monotonic()
            dt = max(0.001, now - prev_t)
            prev_t = now
            pad.poll()
            # 边沿标志清掉。卸力等待里按过的 B 不能带到下一次驾驶，否则一起立就卸力。
            pad.button_y = False
            pad.button_a = False
            pad.button_b = False

            hat_y = pad.axis[7] if len(pad.axis) > 7 else 0.0
            if volume.apply_hat(hat_y, now):
                print(f"音量 {volume.percent():.0f}%", flush=True)

            if pad.button_x:
                pad.button_x = False
                if led is not None:
                    print(f"灯效：{led.cycle()}", flush=True)
                    led.drain()

            if head is not None and pad.button_rb:
                pad.button_rb = False
                was_off = head.phase == "off"
                head.toggle()
                if was_off:
                    look_powered = True
                    print("腿保持卸力，只动头部。", flush=True)

            y_held = pad.y_held()
            if y_held:
                if y_down_at is None:
                    y_down_at = now
                elif now - y_down_at >= START_Y_HOLD_S:
                    print(f"收到长按 Y（{START_Y_HOLD_S:.0f}s），开始进入轮行姿态。")
                    if head is not None:
                        head.release()
                        head = None
                    if bus is not None and neck_ids:
                        for mid in neck_ids:
                            try:
                                bus.disable(mid)
                            except Exception:
                                pass
                    return True
            else:
                y_down_at = None

            # 张望关掉并回到默认后，脖子、头俯仰和舵机一起卸力，不再单独保持。
            if head is not None and head.phase != "off":
                head.tick(dt)
                if neck_ids:
                    neck_cmd = head.can_deg()
                    try:
                        pose.command_position(
                            bus,
                            neck_ids,
                            neck_cmd,
                            torque_nm,
                            vel_limit=max(1.2, math.radians(head.rate) * 1.4),
                            strict=False,
                        )
                    except OSError as exc:
                        print(f"头部 CAN 发送失败：{exc}", flush=True)
            elif look_powered:
                _power_down_head()
                if mouth is not None:
                    mouth.torque(False)
                print("头部表演结束，脖子和头已卸力。", flush=True)

            spent = time.monotonic() - now
            if spent < period:
                time.sleep(period - spent)
    finally:
        if head is not None:
            try:
                head.release()
            except Exception:
                pass
        if own_pad:
            pad.close()
    return False


def wheel_targets(
    fwd_stick: float,
    turn_stick: float,
    spin_stick: float,
    vmax: float,
    turn_max: float,
    spin_max: float,
) -> tuple[float, float]:
    """由摇杆量算左右轮目标速度 rad/s。左转（正）时左轮慢、右轮快。

    左摇杆纯横向打杆（无前后、无自转）时走单轮枢轴：转弯内侧轮保持
    静止，只有外侧轮动。前进或后退中的转弯仍是左右差速。
    """
    fwd = deadzone(fwd_stick) * vmax
    turn = deadzone(turn_stick) * turn_max
    spin = deadzone(spin_stick) * spin_max
    if abs(fwd) < 1e-9 and spin == 0.0 and turn != 0.0:
        if turn > 0:
            return 0.0, turn
        return -turn, 0.0
    diff = turn + spin
    left = fwd - diff
    right = fwd + diff
    cap = max(vmax, spin_max)
    left = max(-cap, min(cap, left))
    right = max(-cap, min(cap, right))
    return left, right


def ramp(cur: float, goal: float, accel: float, dt: float) -> float:
    dv = abs(accel) * dt
    if cur < goal:
        return min(goal, cur + dv)
    if cur > goal:
        return max(goal, cur - dv)
    return goal


def lowpass(cur: float, goal: float, tau: float, dt: float) -> float:
    """一阶低通。tau 是时间常数，越小越跟手。"""
    if tau <= 1e-4:
        return goal
    alpha = max(0.0, min(1.0, dt / (tau + dt)))
    nxt = cur + (goal - cur) * alpha
    if abs(goal) < 1e-4 and abs(nxt) < 0.02:
        return 0.0
    return nxt


class LedRing:
    """灯环在单独进程里刷新，避免 WS2812 位bang 卡住控制环。手柄 X 轮询切换。

    和 locomotion/scripts/watch_policy.py 的 LedRing 同一套 fifo 协议。
    """

    ORDER = (
        ("battery", "剩余电量"),
        ("comet", "彗星"),
        ("breathe-fast", "快闪呼吸"),
        ("flow", "流水灯"),
        ("duck", "鸭黄心跳"),
        ("ironman", "钢铁侠"),
        ("breathe", "呼吸灯"),
        ("torque", "力矩亮度"),
        ("off", "熄灭"),
        # 不再轮询 white：旧版 100% 常亮极易过热；要测白光用网页并限亮度。
    )

    def __init__(self) -> None:
        self.proc: subprocess.Popen[str] | None = None
        self.index = -1
        self.label = "未连接"
        self.fifo = Path("/tmp/cyberduck-led.fifo")
        self.fifo_fd = -1
        self._bright = -1
        self._batt_pct = -1.0

    def _open_fifo(self) -> None:
        if self.fifo.exists():
            self.fifo.unlink()
        os.mkfifo(self.fifo, 0o666)
        os.chmod(self.fifo, 0o666)

    def _ensure_tlmm(self) -> None:
        """PIN_22 的寄存器映射在 ws2812_tlmm 里。开机服务会先 insmod，这里自己补上。"""
        ko = REPO / "LED_Ring" / "ws2812_tlmm.ko"
        try:
            listed = subprocess.run(
                ["lsmod"],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            print(f"查看灯环驱动失败：{exc}", flush=True)
            return
        if "ws2812_tlmm" in listed.stdout:
            return
        if not ko.is_file():
            print(f"灯环驱动文件不在：{ko}", flush=True)
            return
        try:
            ins = subprocess.run(
                ["insmod", str(ko)],
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            print(f"加载灯环驱动失败：{exc}", flush=True)
            return
        if ins.returncode != 0:
            err = (ins.stderr or ins.stdout).strip()
            print(f"加载灯环驱动失败：{err}", flush=True)
            return
        print("灯环驱动已加载。", flush=True)

    def _stop_other_rings(self) -> None:
        """同一根 GPIO 上只能有一个灯环进程。开机服务和上一轮留下的进程都先停掉。"""
        try:
            subprocess.run(
                ["systemctl", "stop", "led-boot.service"],
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            print(f"停 led-boot 失败（继续试开灯环）：{exc}", flush=True)
        try:
            listed = subprocess.run(
                ["pgrep", "-f", "/LED_Ring/white_flow.py"],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            listed = None
        if listed is not None:
            for token in listed.stdout.split():
                try:
                    os.kill(int(token), signal.SIGTERM)
                except (OSError, ValueError):
                    pass
        time.sleep(0.3)

    def start(self) -> None:
        script = REPO / "LED_Ring" / "white_flow.py"
        self._ensure_tlmm()
        self._stop_other_rings()
        try:
            self._open_fifo()
        except OSError as exc:
            print(f"灯环命令管道没建起来：{exc}")
            return
        # 命令走 fifo。sudo 默认 use_pty 时，写给子进程的 stdin 到不了灯环。
        # 默认彗星：力矩模式在静止时只有约 5% 亮度，看起来像「没灯效」。
        cmd = [
            "/usr/bin/python3", "-u", str(script),
            "--remote", "--fifo", str(self.fifo), "--effect", "comet",
            "--brightness", "48",
            "--no-sudo", "--chip", "4", "--line", "57",
        ]
        if os.geteuid() != 0:
            # aidlux 已配置 NOPASSWD，-n 避免开机或手动启动时停在密码提示。
            cmd = ["sudo", "-n", "-E", *cmd]
            print("灯环要 root，使用免密 sudo 启动。")
        try:
            self.proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            print(f"灯环没启动：{exc}")
            self.proc = None
            return
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                err = ""
                if self.proc.stdout is not None:
                    err = self.proc.stdout.read() or ""
                print(f"灯环退出了。{err.strip()}")
                self.proc = None
                return
            if self.proc.stdout is None:
                break
            ready, _, _ = select.select([self.proc.stdout], [], [], 0.2)
            if not ready:
                continue
            line = self.proc.stdout.readline().strip()
            if line == "READY":
                try:
                    self.fifo_fd = os.open(self.fifo, os.O_WRONLY | os.O_NONBLOCK)
                except OSError as exc:
                    print(f"灯环命令管道打不开：{exc}")
                self.index = next(
                    i for i, (key, _label) in enumerate(self.ORDER) if key == "comet"
                )
                self.label = self.ORDER[self.index][1]
                self._bright = 48
                self._batt_pct = -1.0
                print("灯环已接通，当前彗星灯效（亮度 48）。手柄 X 切换灯效。")
                return
            if line:
                print(line)
        print("灯环等待超时，按 X 不会切灯。")
        self.close()

    def drain(self) -> None:
        proc = self.proc
        if proc is None or proc.stdout is None or proc.poll() is not None:
            return
        while True:
            ready, _, _ = select.select([proc.stdout], [], [], 0)
            if not ready:
                return
            if not proc.stdout.readline():
                return

    def cycle(self) -> str:
        self.drain()
        self.index = (self.index + 1) % len(self.ORDER)
        key, label = self.ORDER[self.index]
        self.label = label
        # 灯环进程重启后，原来的 Popen 已经退出，但管道还在。只要写端开着就继续切灯效。
        if self.fifo_fd < 0:
            return f"{label}（灯环没接通）"
        try:
            if key == "torque":
                self._bright = -1
            elif key == "off":
                os.write(self.fifo_fd, b"b 1\n")
                self._bright = 1
            else:
                os.write(self.fifo_fd, b"b 48\n")
                self._bright = 48
            if key == "battery" and self._batt_pct >= 0.0:
                os.write(self.fifo_fd, f"battery {self._batt_pct:.1f}\n".encode())
            else:
                os.write(self.fifo_fd, (key + "\n").encode())
        except OSError:
            return f"{label}（灯环写失败）"
        return label

    def set_torque_level(self, ratio: float) -> None:
        """默认灯效：亮度 = 5% + 95% × 最大力矩 / 力矩上限。"""
        if self.fifo_fd < 0 or self.index < 0 or self.ORDER[self.index][0] != "torque":
            return
        ratio = max(0.0, min(1.0, ratio))
        level = int(round(255 * (0.05 + 0.95 * ratio)))
        # 亮度别刷太勤：fifo 一抖，位 bang 更容易被打断花屏。
        if abs(level - self._bright) < 12:
            return
        self._bright = level
        try:
            os.write(self.fifo_fd, f"b {level}\n".encode())
        except OSError:
            self.fifo_fd = -1

    def set_battery(self, pct: float) -> None:
        """剩余电量灯效：0~100%。在 battery 灯效下更新；首次有效读数切到电量灯。"""
        if self.fifo_fd < 0:
            return
        pct = max(0.0, min(100.0, float(pct)))
        cur = getattr(self, "_batt_pct", -1.0)
        on_batt = self.index >= 0 and self.ORDER[self.index][0] == "battery"
        # 还没切到电量灯、且第一次拿到有效电量时，自动切过去。
        if not on_batt and cur < 0.0 and pct > 0.5:
            self.index = next(i for i, (key, _) in enumerate(self.ORDER) if key == "battery")
            self.label = self.ORDER[self.index][1]
            on_batt = True
            try:
                os.write(self.fifo_fd, b"b 48\n")
                os.write(self.fifo_fd, f"battery {pct:.1f}\n".encode())
                self._batt_pct = pct
                self._bright = 48
            except OSError:
                self.fifo_fd = -1
            return
        if not on_batt:
            return
        if abs(pct - cur) < 1.0:
            return
        self._batt_pct = pct
        try:
            os.write(self.fifo_fd, f"soc {pct:.1f}\n".encode())
        except OSError:
            self.fifo_fd = -1

    def close(self) -> None:
        proc = self.proc
        self.proc = None
        if self.fifo_fd >= 0:
            try:
                os.write(self.fifo_fd, b"quit\n")
            except OSError:
                pass
            os.close(self.fifo_fd)
            self.fifo_fd = -1
        if proc is not None:
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        try:
            if self.fifo.exists():
                self.fifo.unlink()
        except OSError:
            pass


class BodyImu:
    """自平衡用 LSM6DSV16X，默认接 IIC6。"""

    def __init__(self) -> None:
        self.lib = None
        self.lock_fd = -1
        self.dev = None
        try:
            import fcntl

            from lsm6dsv16x import (
                ADDRS,
                IMU_BUS,
                LSM6DSV16X,
                SDA_LINE,
                SCL_LINE,
                WHO_AM_I_VAL,
                I2CGpioError,
                load_lib,
                open_bus,
                scan_bus,
            )

            self.lock_fd = os.open("/tmp/microduck-imu-i2c6.lock", os.O_CREAT | os.O_RDWR, 0o644)
            try:
                fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise I2CGpioError("IMU 被占用，可能有另一个程序在读")
            os.write(self.lock_fd, f"{os.getpid()}\n".encode())
            self.lib = load_lib()
            open_bus(self.lib, pullup=False)
            found = scan_bus(self.lib)
            for addr in [a for a in found if a in ADDRS] or list(ADDRS):
                candidate = LSM6DSV16X(self.lib, addr)
                try:
                    who = candidate.who_am_i()
                except I2CGpioError:
                    continue
                if who == WHO_AM_I_VAL:
                    candidate.init()
                    self.dev = candidate
                    break
            if self.dev is None:
                raise I2CGpioError("未找到 LSM6DSV16X")
            print(
                f"IMU 已打开：{IMU_BUS.upper()}  GPIO{SDA_LINE}=SDA  GPIO{SCL_LINE}=SCL  "
                f"LSM6DSV16X @ 0x{self.dev.addr:02X}，自平衡启用。"
            )
        except Exception as exc:
            print(f"IMU 未打开（{exc}），自平衡禁用，其余驾驶功能正常。")
            self.close()

    @property
    def ok(self) -> bool:
        return self.dev is not None

    def read(self):
        """返回 (gyro rad/s, gravity 单位向量)。直立时 gravity 约 (0, 0, -1)，前倾时 gx > 0。"""
        sample = self.dev.read_raw().to_policy()
        return sample.gyro, sample.gravity

    def close(self) -> None:
        if self.lib is not None:
            try:
                self.lib.i2c_gpio_close()
            except Exception:
                pass
            self.lib = None
        if self.lock_fd >= 0:
            try:
                os.close(self.lock_fd)
            except OSError:
                pass
            self.lock_fd = -1
        self.dev = None


class Balance:
    """机身俯仰负反馈。前倾为正，补偿方向已按实测翻正。

    倾角不用重力低通。重力低通会把观测拖后一两百毫秒，补偿按过时角度去追就会震荡。
    这里用互补滤波：陀螺积分给出几乎无延迟的倾角，加速度只以较慢的时间常数
    把漂移拉回来。阻尼按角速度的「度/秒」计算，和比例项同一量纲。
    """

    ACC_TAU_S = 0.8
    # 比例只看倾角的慢变化（坡度）。4 秒左右的来回晃不进比例环，避免髋追着自己晃。
    HOLD_TAU_S = 0.7
    RATE_DEG_S = 50.0
    DEAD_DEG = 1.5
    RATE_LPF_S = 0.08
    RATE_DEAD_DPS = 4.0

    def __init__(self, imu: BodyImu, kp: float, kd: float, max_deg: float, neck_ratio: float, flip: bool) -> None:
        self.imu = imu
        self.kp = kp
        self.kd = kd
        self.max_deg = max_deg
        self.neck_ratio = neck_ratio
        self.flip = -1.0 if flip else 1.0
        self.lean_deg: float | None = None
        self.lean_hold: float | None = None
        self.rate_f = 0.0
        self.delta = 0.0
        self.gravity = (0.0, 0.0, -1.0)
        self.gyro = (0.0, 0.0, 0.0)

    @staticmethod
    def _accel_lean_deg(gravity: tuple[float, float, float]) -> float:
        gx, gy, gz = gravity
        return math.degrees(math.atan2(gx, math.hypot(gy, gz)))

    def update(self, dt: float, active: bool = True) -> tuple[float, float, float]:
        """返回（前倾角°，髋补偿°，颈补偿°）。关闭时补偿按速率平滑回零，倾角估计不停。"""
        if not self.imu.ok:
            return 0.0, 0.0, 0.0
        try:
            gyro, gravity = self.imu.read()
            self.gyro = (float(gyro[0]), float(gyro[1]), float(gyro[2]))
            self.gravity = (float(gravity[0]), float(gravity[1]), float(gravity[2]))
        except Exception:
            lean = 0.0 if self.lean_deg is None else self.lean_deg
            return lean, self.delta, self.delta * self.neck_ratio
        dt = max(0.001, min(0.05, dt))
        meas = self._accel_lean_deg(gravity)
        rate_deg_s = math.degrees(float(gyro[1]))
        if self.lean_deg is None:
            self.lean_deg = meas
        else:
            # 倾角仍用这一拍陀螺积分，保持坡上的响应。阻尼另走低通。
            self.lean_deg += rate_deg_s * dt
            self.lean_deg += (meas - self.lean_deg) * (dt / self.ACC_TAU_S)
        a = dt / (self.RATE_LPF_S + dt)
        self.rate_f += a * (rate_deg_s - self.rate_f)
        rate_d = 0.0 if abs(self.rate_f) < self.RATE_DEAD_DPS else self.rate_f
        lean = self.lean_deg
        if self.lean_hold is None:
            self.lean_hold = lean
        else:
            b = dt / (self.HOLD_TAU_S + dt)
            self.lean_hold += b * (lean - self.lean_hold)
        hold = self.lean_hold
        hold_eff = hold - math.copysign(self.DEAD_DEG, hold) if abs(hold) > self.DEAD_DEG else 0.0
        raw = (self.kp * hold_eff + self.kd * rate_d) * self.flip
        raw = max(-self.max_deg, min(self.max_deg, raw))
        if not active:
            raw = 0.0
        step = self.RATE_DEG_S * dt
        self.delta += max(-step, min(step, raw - self.delta))
        return lean, self.delta, self.delta * self.neck_ratio


# 髋 pitch 两侧电机符号：左 8 号为正向、右 3 号镜像为负向，补偿按机身方向施加时先乘这个。
HIP_SIGN = {8: 1.0, 3: -1.0}
NECK_PITCH_ID = 12
HEAD_PITCH_ID = 11
HEAD_YAW_ID = 13
HEAD_ROLL_ID = 14


def _meas_deg_txt(bus, mid: int, now: float) -> str:
    motor = bus.motors.get(mid)
    if motor is None or motor.state.t_pos <= 0.0 or now - motor.state.t_pos > 0.4:
        return "  --"
    return f"{motor.state.position / pose.DEG:+5.1f}"
JUMP_HALF_S = 0.12
# 起跳不套平时的 1 N·m / 6 rad/s 软限。数值按协议 int16 上限留一点余量。
JUMP_TQE_NM = 300.0
JUMP_VEL_RAD_S = 50.0


class Mouth:
    """扳机张开嘴舵机，按下沿同时叫一声。舵机不在时驾驶照常进行。"""

    def __init__(self) -> None:
        self.ok = False
        self.ctrl = None
        self.bus = None
        self.speaker = None
        self.closed_deg = 180.0
        self.open_deg = 210.0
        self._playing = False
        self._lock = threading.Lock()
        self.io_lock = threading.Lock()
        self._warned = False
        try:
            sys.path.insert(0, str(REPO / "servo"))
            sys.path.insert(0, str(REPO / "speaker"))
            import yaml
            from bus_servo import FtScsBus
            from duck import Speaker
            from servo_controller import ServoConfig, ServoController

            raw = yaml.safe_load((REPO / "servo" / "servo_config.yaml").read_text(encoding="utf-8"))
            spec = (raw.get("servos") or {}).get("mouth") or {}
            servo_id = int(spec.get("id", 15))
            self.closed_deg = float(spec.get("center_deg", 180.0))
            # 最大张嘴限制 30°，即使 yaml 写更大也裁掉。
            yaml_open = float(spec.get("max_deg", self.closed_deg + MOUTH_OPEN_MAX_DEG))
            self.open_deg = min(yaml_open, self.closed_deg + MOUTH_OPEN_MAX_DEG)
            self.speaker = Speaker()
            self.bus = FtScsBus(
                str(raw.get("port", "/dev/ttyMSM0")),
                baudrate=int(raw.get("baudrate", 1000000)),
                timeout=0.02,
                write_timeout=0.02,
            )
            cfg = ServoConfig(
                servo_id=servo_id,
                name="mouth",
                center_deg=self.closed_deg,
                min_deg=float(spec.get("min_deg", self.closed_deg)),
                max_deg=self.open_deg,
                direction=int(spec.get("direction", 1)),
                center_raw=int(spec.get("center_raw", 2048)),
            )
            self.ctrl = ServoController(self.bus, {"mouth": cfg})
            self.ok = True
            try:
                self.bus.ping(servo_id)
                print(
                    f"嘴舵机 ID {servo_id} 已应答。"
                    f"张嘴上限 {self.open_deg - self.closed_deg:.0f}°。右扳机按下张嘴并鸭叫。"
                )
            except Exception as exc:
                print(f"嘴舵机 ID {servo_id} 没有回包（{exc}）。右扳机仍会发位置。")
            # 没给张嘴指令前保持卸力，扳机按下才上力矩。
            self.ctrl.torque("mouth", False)
        except Exception as exc:
            print(f"嘴舵机串口打不开（{exc}）。右扳机仍会鸭叫，嘴巴先不动。")
            if self.bus is not None:
                try:
                    self.bus.close()
                except OSError:
                    pass
                self.bus = None

    def set_level(self, level: float) -> None:
        if not self.ok or self.ctrl is None:
            return
        level = max(0.0, min(1.0, level))
        span = min(self.open_deg - self.closed_deg, MOUTH_OPEN_MAX_DEG)
        angle = self.closed_deg + span * level
        try:
            with self.io_lock:
                self.ctrl.torque("mouth", True)
                # 这批 HD1910M 速度 0 才是最快。写成几十反而几乎不动，张嘴幅度看起来很小。
                self.ctrl.set_angle("mouth", angle, speed=0, acceleration=0, torque_limit=800)
        except Exception as exc:
            if not self._warned:
                print(f"嘴舵机写入失败：{exc}")
                self._warned = True
            self.ok = False

    def torque(self, enabled: bool) -> None:
        if self.ctrl is None:
            return
        try:
            with self.io_lock:
                self.ctrl.torque("mouth", enabled)
        except Exception as exc:
            if not self._warned:
                print(f"嘴舵机卸力失败：{exc}", flush=True)
                self._warned = True

    def quack(self, kind: str = "short") -> bool:
        if self.speaker is None:
            return False
        with self._lock:
            if self._playing:
                return False
            self._playing = True
        tag = "wheee" if kind == "long" else random.choice(("peck", "chirp", "greet", "coo", "inquire"))

        def _run() -> None:
            try:
                print("鸭叫：长鸣" if kind == "long" else f"鸭叫：{tag}", flush=True)
                self.speaker.quack(tag)
                note(f"鸭叫 {tag} 设备 {self.speaker.device}")
            except Exception as exc:
                note(f"鸭叫失败 {exc}")
                if not self._warned:
                    print(f"鸭叫没播出来：{exc}")
                    self._warned = True
            finally:
                with self._lock:
                    self._playing = False

        threading.Thread(target=_run, daemon=True).start()
        return True

    def start_timed(self, tags: tuple[str, ...]) -> float:
        """开始一声短叫，返回这一声的秒数。正在叫时返回 0。"""
        if self.speaker is None:
            return 0.0
        with self._lock:
            if self._playing:
                return 0.0
            self._playing = True
        try:
            tag = random.choice(tags)
        except Exception as exc:
            print(f"鸭叫没生成：{exc}", flush=True)
            with self._lock:
                self._playing = False
            return 0.0
        # 合成放进播放线程。在控制环里 render 会占住 GIL，轮速指令跟着停一两百毫秒。
        duration = 0.40

        def _run() -> None:
            try:
                import numpy as np
                from duck import render, variant_count
                from play import play_pcm
                from synth import SR

                variant = random.randrange(variant_count(tag))
                buf = render(tag, self.speaker.personality, variant)
                vol = max(0.0, min(1.0, float(self.speaker.volume)))
                if vol < 0.999:
                    buf = np.clip(buf * vol, -1.0, 1.0)
                used = play_pcm(buf, self.speaker.device)
                self.speaker.device = used
                secs = float(np.asarray(buf).shape[0]) / SR
                note(f"鸭叫 {tag} {secs:.2f}s 设备 {used}")
            except Exception as exc:
                note(f"鸭叫失败 {exc}")
                print(f"鸭叫没播出来：{exc}", flush=True)
            finally:
                with self._lock:
                    self._playing = False

        print(f"鸭叫：{tag}", flush=True)
        threading.Thread(target=_run, daemon=True).start()
        return duration

    def release(self) -> None:
        """回到闭嘴零位，再卸力。总线还在就要卸力，即使刚才写角度失败过。"""
        if self.ctrl is None:
            return
        try:
            if self.ok:
                print("嘴舵机：回零位并卸力 ...", flush=True)
                self.set_level(0.0)
                time.sleep(0.35)
            with self.io_lock:
                self.ctrl.torque("mouth", False)
            print("嘴舵机已卸力。", flush=True)
        except Exception as exc:
            if not self._warned:
                print(f"嘴舵机回零/卸力失败：{exc}", flush=True)
                self._warned = True

    def close(self) -> None:
        self.release()
        if self.bus is not None:
            try:
                self.bus.close()
            except OSError:
                pass
            self.bus = None
        self.ok = False
        self.ctrl = None


class HeadLook:
    """把 head_play 的随机张望嵌进驾驶循环。RB 开关，默认关。

    11 头俯仰、12 脖子俯仰走 CAN，13 yaw、14 roll、15 嘴走已打开的舵机总线。
    yaw、roll 收到 0° 再随机看。12 号脖子只到零位往后 30°，头俯仰同向 15°，让头保持相对水平。
    张嘴和这一声短叫同时开始、同时结束。关闭后头、脖子、yaw、roll 回到表演前的默认位置，嘴回零再卸力。
    """

    AXES = ("pitch", "neck", "yaw", "roll")
    SHORT_TAGS = ("peck", "chirp", "greet", "coo", "inquire")

    def __init__(self, mouth: Mouth, drive_deg: dict[int, float]) -> None:
        self.mouth = mouth
        self.drive = {
            "pitch": float(drive_deg.get(HEAD_PITCH_ID, 0.0)),
            "neck": float(drive_deg.get(NECK_PITCH_ID, 0.0)),
            "yaw": float(drive_deg.get(HEAD_YAW_ID, 0.0)),
            "roll": float(drive_deg.get(HEAD_ROLL_ID, 0.0)),
        }
        self.phase = "off"
        self.pose = {
            "pitch": self.drive["pitch"],
            "neck": self.drive["neck"],
            "yaw": self.drive["yaw"],
            "roll": self.drive["roll"],
            "mouth": 0.0,
        }
        self.goals = dict(self.pose)
        self.rest = {
            "pitch": self.pose["pitch"],
            "neck": self.pose["neck"],
            "yaw": self.drive["yaw"],
            "roll": self.drive["roll"],
        }
        self.want_mouth = False
        self.deadline = 0.0
        self.mouth_rate_now = 40.0
        self.servos: dict = {}
        self.armed = False
        self._look_released = False
        self._arm_retry_at = 0.0
        self.look_i = 0
        self.rate = 40.0
        self.mouth_rate = 200.0
        self.open_deg = MOUTH_OPEN_MAX_DEG
        self.neck_back = self.drive["neck"]
        self.head_level = 0.0
        self._mouth_phases: list[tuple[float, float, float]] = []
        self._mouth_i = 0
        self._last_raw: dict[str, int] = {}
        self.fb = {"yaw": 0.0, "roll": 0.0}
        self._servo_stop = False
        self._servo_thread = threading.Thread(
            target=self._servo_loop, name="head-servo", daemon=True
        )
        self._servo_thread.start()
        self._load()

    def _load(self) -> None:
        try:
            import yaml

            raw = yaml.safe_load(
                POSE_CONFIG.read_text(encoding="utf-8")
            ) or {}
            neck = raw.get("neck") or {}
        except Exception as exc:
            print(f"头部限位没读到（{exc}），张望用默认范围。")
            neck = {}
        self.rate = float(neck.get("rate_deg_s", 40.0))
        self.mouth_rate = float(neck.get("mouth_rate_deg_s", 200.0))
        self.mouth_rate_now = self.rate
        defaults = {
            "pitch": {"id": 11, "min_deg": -20.0, "max_deg": 20.0},
            "neck": {"id": 12, "min_deg": -25.0, "max_deg": 25.0},
            "yaw": {"id": 13, "min_deg": -45.0, "max_deg": 45.0, "center_raw": 2048, "direction": 1},
            "roll": {"id": 14, "min_deg": -25.0, "max_deg": 25.0, "center_raw": 2048, "direction": 1},
            "mouth": {"id": 15, "open_deg": 30.0, "center_raw": 1001, "direction": -1},
        }
        self.specs = {}
        for name, fallback in defaults.items():
            spec = dict(fallback)
            spec.update(neck.get(name) or {})
            self.specs[name] = spec
        self.open_deg = min(MOUTH_OPEN_MAX_DEG, float(self.specs["mouth"].get("open_deg", 30.0)))
        # 张望时脖子只比零位再往后 30°。默认姿态太靠后，会压到电池。
        # 头俯仰同向再偏 15°，和脖子形成同位角，头保持相对水平。
        drive_n = self.drive["neck"]
        sign = 1.0 if drive_n >= 0.0 else -1.0
        self.neck_back = sign * 30.0
        self.head_level = sign * 15.0

    def active(self) -> bool:
        return self.phase != "off"

    def toggle(self) -> None:
        if self.phase == "off":
            self._arm()
            self.goals = {
                "pitch": self.head_level,
                "neck": self.neck_back,
                "yaw": 0.0,
                "roll": 0.0,
                "mouth": 0.0,
            }
            self.look_i = 0
            self.phase = "home"
            self.mouth_rate_now = self.rate
            print("RB：头部张望开。脖子到零位后 30°，头俯仰同向 15°。每动 3 次叫一声。", flush=True)
        else:
            self.goals = {
                "pitch": self.rest["pitch"],
                "neck": self.rest["neck"],
                "yaw": self.rest["yaw"],
                "roll": self.rest["roll"],
                "mouth": 0.0,
            }
            self._arm_mouth()
            self.mouth_rate_now = self.mouth_rate
            self.phase = "park"
            print(
                "RB：头部张望关。回到默认位置，"
                f"头 {self.rest['pitch']:+.1f}° 脖子 {self.rest['neck']:+.1f}° "
                f"yaw {self.rest['yaw']:+.1f}° roll {self.rest['roll']:+.1f}°。",
                flush=True,
            )

    def hold_current(self, pitch: float, neck: float) -> None:
        """不表演时抓住现在的头、脖子和 yaw/roll，嘴保持卸力。"""
        self.pose["pitch"] = float(pitch)
        self.pose["neck"] = float(neck)
        self.goals["pitch"] = self.pose["pitch"]
        self.goals["neck"] = self.pose["neck"]
        self._arm()
        for name in ("yaw", "roll"):
            self.goals[name] = self.pose.get(name, 0.0)
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
        self.phase = "off"
        # 默认 yaw/roll 用 drive 姿态（yaml 13/14），不要硬编码 0。
        self.rest = {
            "pitch": self.pose["pitch"],
            "neck": self.pose["neck"],
            "yaw": float(self.drive.get("yaw", 0.0)),
            "roll": float(self.drive.get("roll", 0.0)),
        }
        self.goals["yaw"] = self.rest["yaw"]
        self.goals["roll"] = self.rest["roll"]
        self.center_yaw(release_torque=False)
        self._write_servos()
        self.mouth.torque(False)
        print(
            "头部默认位置："
            f"头 {self.rest['pitch']:+.1f}° 脖子 {self.rest['neck']:+.1f}° "
            f"yaw {self.rest['yaw']:+.1f}° roll {self.rest['roll']:+.1f}°。",
            flush=True,
        )

    def center_yaw(self, release_torque: bool = False, timeout: float = 2.0) -> None:
        """把 yaw/roll 收到 drive 默认角（yaml 13/14）。"""
        self._arm()
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
        self.mouth.torque(False)
        yaw_tgt = float(self.drive.get("yaw", 0.0))
        roll_tgt = float(self.drive.get("roll", 0.0))
        if "yaw" not in self.servos and "roll" not in self.servos:
            print("yaw/roll 舵机不在，无法回到默认角。", flush=True)
            return
        start = float(self.pose.get("yaw", 0.0))
        self.goals["yaw"] = yaw_tgt
        self.goals["roll"] = roll_tgt
        self.rest["yaw"] = yaw_tgt
        self.rest["roll"] = roll_tgt
        if abs(start - yaw_tgt) > 0.6:
            print(f"yaw 从 {start:+.1f}° 到默认 {yaw_tgt:+.1f}°。", flush=True)
        t0 = time.monotonic()
        prev = t0
        while (
            abs(self.pose.get("yaw", 0.0) - yaw_tgt) > 0.6
            or abs(self.pose.get("roll", 0.0) - roll_tgt) > 0.6
        ) and time.monotonic() - t0 < timeout:
            now = time.monotonic()
            dt = max(0.001, min(0.05, now - prev))
            prev = now
            self.pose["yaw"] = ramp(self.pose["yaw"], yaw_tgt, self.rate, dt)
            self.pose["roll"] = ramp(self.pose.get("roll", roll_tgt), roll_tgt, self.rate, dt)
            self._write_servos()
            time.sleep(0.02)
        self.pose["yaw"] = yaw_tgt
        self.pose["roll"] = roll_tgt
        self._last_raw.pop("yaw", None)
        self._last_raw.pop("roll", None)
        self._write_servos()
        time.sleep(0.08)
        self.mouth.torque(False)
        if not release_torque:
            print(f"yaw/roll 已到默认 {yaw_tgt:+.1f}° / {roll_tgt:+.1f}°。", flush=True)
            return
        self.release_look_servos()
        with self.mouth.io_lock:
            self.servos.pop("yaw", None)
            self.servos.pop("roll", None)
            self.servos.pop("mouth", None)
        self._last_raw.pop("yaw", None)
        self._last_raw.pop("roll", None)
        self.armed = False
        print(
            f"头 yaw、roll 已到默认 {yaw_tgt:+.1f}° / {roll_tgt:+.1f}° 并卸力。",
            flush=True,
        )

    def freeze(self) -> None:
        """表演结束，停在这一帧，不再回到驾驶角，也不卸力。"""
        for name in ("pitch", "neck", "yaw", "roll"):
            self.goals[name] = self.pose.get(name, 0.0)
        self.goals["mouth"] = 0.0
        self.pose["mouth"] = 0.0
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
        self.phase = "off"
        self._write_servos()
        self.mouth.torque(False)

    def release_look_servos(self) -> None:
        """关掉 yaw、roll 力矩，不追位置。嘴留给扳机。"""
        bus = self.mouth.bus
        if bus is None:
            return
        try:
            from bus_servo import ADDR_TORQUE_ENABLE
        except Exception as exc:
            print(f"头部舵机卸力失败：{exc}", flush=True)
            return
        with self.mouth.io_lock:
            for name, fallback in (("yaw", 13), ("roll", 14)):
                sid = int(self.specs.get(name, {}).get("id", fallback))
                cfg = self.servos.get(name)
                if cfg is not None:
                    sid = int(cfg.servo_id)
                try:
                    bus.write_u8(sid, ADDR_TORQUE_ENABLE, 0)
                except Exception as exc:
                    print(f"头部舵机 {name} ID {sid} 卸力失败：{exc}", flush=True)
        self._look_released = True

    def return_to_drive(self) -> None:
        """退出起身策略后抓住默认姿态。yaw、roll 保持力矩，不卸力。"""
        self.phase = "off"
        self.pose["pitch"] = self.drive["pitch"]
        self.pose["neck"] = self.drive["neck"]
        self.goals["pitch"] = self.drive["pitch"]
        self.goals["neck"] = self.drive["neck"]
        self.pose["yaw"] = self.drive["yaw"]
        self.pose["roll"] = self.drive["roll"]
        self.goals["yaw"] = self.drive["yaw"]
        self.goals["roll"] = self.drive["roll"]
        self.pose["mouth"] = 0.0
        self.goals["mouth"] = 0.0
        self._arm()
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
        print(
            "默认姿态："
            f"头 {self.drive['pitch']:+.1f}° 脖子 {self.drive['neck']:+.1f}° "
            "yaw 0° roll 0°。",
            flush=True,
        )

    def can_deg(self) -> dict[int, float]:
        return {HEAD_PITCH_ID: self.pose["pitch"], NECK_PITCH_ID: self.pose["neck"]}

    def _clamp_servo(self, name: str, deg: float) -> float:
        spec = self.specs.get(name) or {}
        lo = float(spec.get("min_deg", -45.0))
        hi = float(spec.get("max_deg", 45.0))
        return max(lo, min(hi, float(deg)))

    def read_yaw_roll(self) -> dict[str, float]:
        """起身观测用实测角。只给 yaw、roll 上力矩，嘴保持卸力。"""
        self._arm()
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
            return {
                "yaw": float(self.fb.get("yaw", 0.0)),
                "roll": float(self.fb.get("roll", 0.0)),
            }

    def track_yaw_roll(self, yaw_deg: float, roll_deg: float) -> None:
        """起身策略写头 yaw、roll，夹在舵机行程里。嘴不参与。"""
        self._arm()
        with self.mouth.io_lock:
            self.servos.pop("mouth", None)
        self.pose["yaw"] = self._clamp_servo("yaw", yaw_deg)
        self.pose["roll"] = self._clamp_servo("roll", roll_deg)
        self.goals["yaw"] = self.pose["yaw"]
        self.goals["roll"] = self.pose["roll"]

    def tick(self, dt: float) -> None:
        if self.phase == "off":
            return
        for name in self.AXES + ("mouth",):
            rate = self.mouth_rate_now if name == "mouth" else self.rate
            self.pose[name] = ramp(self.pose[name], self.goals[name], rate, dt)
        if self.phase == "home":
            if self._arrived(self.AXES + ("mouth",)):
                print("头已到水平位，开始张望。", flush=True)
                self._begin_look()
        elif self.phase == "look":
            if self._arrived(self.AXES):
                if self.want_mouth:
                    self._begin_mouth()
                else:
                    self.phase = "hold"
                    self.deadline = time.monotonic() + random.uniform(0.15, 0.35)
        elif self.phase == "hold":
            if time.monotonic() >= self.deadline:
                self._begin_look()
        elif self.phase == "mouth":
            if time.monotonic() >= self.deadline:
                self._advance_mouth()
        elif self.phase == "park" and self._arrived(self.AXES + ("mouth",)):
            with self.mouth.io_lock:
                self.servos.pop("mouth", None)
            self.mouth.torque(False)
            self.phase = "off"
            print("头部已回到默认位置，接着卸掉脖子和头的力矩。", flush=True)

    def release(self) -> None:
        """卸力 yaw、roll、嘴。没按过 RB 时 self.servos 是空的，也要按 ID 关力矩。"""
        self._servo_stop = True
        if self._servo_thread.is_alive():
            self._servo_thread.join(timeout=0.3)
        bus = self.mouth.bus
        if bus is None:
            print("舵机总线没打开，头部舵机无法卸力。", flush=True)
            return
        try:
            from bus_servo import ADDR_TORQUE_ENABLE
        except Exception as exc:
            print(f"头部舵机卸力失败：{exc}", flush=True)
            return
        ids = {
            "yaw": int(self.specs.get("yaw", {}).get("id", 13)),
            "roll": int(self.specs.get("roll", {}).get("id", 14)),
            "mouth": int(self.specs.get("mouth", {}).get("id", 15)),
        }
        with self.mouth.io_lock:
            for name, cfg in self.servos.items():
                ids[name] = int(cfg.servo_id)
            for name, sid in ids.items():
                try:
                    bus.write_u8(sid, ADDR_TORQUE_ENABLE, 0)
                    print(f"头部舵机 {name} ID {sid} 已卸力。", flush=True)
                except Exception as exc:
                    print(f"头部舵机 {name} ID {sid} 卸力失败：{exc}", flush=True)

    def _sample(self, lo: float, hi: float) -> float:
        if random.random() < 0.75:
            mid = (lo + hi) * 0.5
            half = (hi - lo) * 0.28
            return random.uniform(mid - half, mid + half)
        return random.uniform(lo, hi)

    def _arrived(self, names: tuple[str, ...]) -> bool:
        return all(abs(self.pose[name] - self.goals[name]) <= 0.4 for name in names)

    def _sample_neck(self) -> float:
        """张望时脖子固定在零位往后 30°。"""
        return self.neck_back

    def _begin_look(self) -> None:
        self.goals = {
            name: self._sample(float(self.specs[name]["min_deg"]), float(self.specs[name]["max_deg"]))
            for name in ("yaw", "roll")
        }
        self.goals["pitch"] = self.head_level
        self.goals["neck"] = self._sample_neck()
        self.goals["mouth"] = 0.0
        self.look_i += 1
        self.want_mouth = self.look_i % 3 == 0
        self.mouth_rate_now = self.rate
        self.phase = "look"
        print(
            f"张望 {self.look_i}  "
            f"头 {self.goals['pitch']:+.0f}°  脖子 {self.goals['neck']:+.0f}°  "
            f"yaw {self.goals['yaw']:+.0f}°  roll {self.goals['roll']:+.0f}°"
            + ("  叫一声" if self.want_mouth else ""),
            flush=True,
        )

    def _begin_mouth(self) -> None:
        opened = random.uniform(0.75, 1.0) * self.open_deg
        self._arm_mouth()
        sound_s = self.mouth.start_timed(self.SHORT_TAGS)
        if sound_s < 0.08:
            sound_s = 0.28
        open_s = min(0.14, max(0.06, sound_s * 0.32))
        close_s = min(0.12, max(0.05, sound_s * 0.28))
        if open_s + close_s > sound_s:
            scale = sound_s / (open_s + close_s)
            open_s *= scale
            close_s *= scale
        hold_s = max(0.0, sound_s - open_s - close_s)
        self._mouth_phases = [
            (opened, opened / open_s, open_s),
            (opened, self.mouth_rate, hold_s),
            (0.0, opened / close_s, close_s),
        ]
        self._mouth_i = 0
        self.phase = "mouth"
        self._apply_mouth_phase()
        print(f"张嘴 {opened:.0f}°，和叫声一起 {sound_s:.2f}s", flush=True)

    def _apply_mouth_phase(self) -> None:
        goal, rate, seconds = self._mouth_phases[self._mouth_i]
        self.goals["mouth"] = goal
        self.mouth_rate_now = max(1.0, rate)
        self.deadline = time.monotonic() + seconds

    def _advance_mouth(self) -> None:
        self._mouth_i += 1
        if self._mouth_i >= len(self._mouth_phases):
            self.goals["mouth"] = 0.0
            self.pose["mouth"] = 0.0
            self._write_servos()
            self._begin_look()
            return
        self._apply_mouth_phase()

    def _arm_mouth(self) -> None:
        """张嘴或收回时上力矩。这批舵机速度 0 才是最快，不写的话短叫那一下几乎张不开。"""
        if self.mouth.ctrl is None or self.mouth.bus is None:
            return
        cfg = self.mouth.ctrl.configs.get("mouth")
        if cfg is None:
            return
        try:
            from bus_servo import ADDR_GOAL_SPEED, ADDR_TORQUE_ENABLE, ADDR_TORQUE_LIMIT, signed_value
        except Exception as exc:
            print(f"嘴舵机准备失败：{exc}", flush=True)
            return
        with self.mouth.io_lock:
            self.servos["mouth"] = cfg
            try:
                self.mouth.bus.write_u16(cfg.servo_id, ADDR_TORQUE_LIMIT, 800)
                self.mouth.bus.write(cfg.servo_id, ADDR_GOAL_SPEED, signed_value(0))
                self.mouth.bus.write_u8(cfg.servo_id, ADDR_TORQUE_ENABLE, 1)
            except Exception as exc:
                print(f"嘴舵机上力矩失败：{exc}", flush=True)
                self.servos.pop("mouth", None)

    def _arm(self) -> None:
        """yaw、roll 掉线或卸力后，下次调用再接上并上力矩。"""
        missing = [name for name in ("yaw", "roll") if name not in self.servos]
        now = time.monotonic()
        if missing and now >= self._arm_retry_at:
            self._arm_retry_at = now + 0.5
            self._attach_look_servos(missing)
        if self._look_released:
            self._enable_look_torque()

    def _enable_look_torque(self) -> None:
        bus = self.mouth.bus
        if bus is None:
            return
        try:
            from bus_servo import ADDR_TORQUE_ENABLE
        except Exception as exc:
            print(f"头部舵机上力矩失败：{exc}", flush=True)
            return
        enabled = False
        with self.mouth.io_lock:
            for name in ("yaw", "roll"):
                cfg = self.servos.get(name)
                if cfg is None:
                    continue
                try:
                    bus.write_u8(int(cfg.servo_id), ADDR_TORQUE_ENABLE, 1)
                    enabled = True
                except Exception as exc:
                    print(f"{name} ID {cfg.servo_id} 上力矩失败：{exc}", flush=True)
                    self.servos.pop(name, None)
        if enabled and all(name in self.servos for name in ("yaw", "roll")):
            self._look_released = False
            self.armed = True

    def _attach_look_servos(self, names: list[str]) -> None:
        bus = self.mouth.bus
        ctrl = self.mouth.ctrl
        if bus is None or ctrl is None:
            print("舵机串口不可用，张望只动头和脖子。", flush=True)
            return
        try:
            from bus_servo import ADDR_TORQUE_ENABLE, signed_value
            from servo_controller import ServoConfig
        except Exception as exc:
            print(f"舵机模块没装上（{exc}），张望只动头和脖子。", flush=True)
            return
        center = 180.0
        for name in names:
            spec = self.specs[name]
            cfg = ServoConfig(
                servo_id=int(spec["id"]),
                name=name,
                center_deg=center,
                min_deg=center + float(spec["min_deg"]),
                max_deg=center + float(spec["max_deg"]),
                direction=1 if int(spec.get("direction", 1)) >= 0 else -1,
                center_raw=int(spec.get("center_raw", 2048)),
                raw_min=0,
                raw_max=4096,
            )
            ctrl.configs[name] = cfg
            ctrl.by_id[cfg.servo_id] = cfg
        with self.mouth.io_lock:
            for name in names:
                self.servos[name] = ctrl.configs[name]
            for name in names:
                cfg = self.servos.get(name)
                if cfg is None:
                    continue
                try:
                    bus.ping(cfg.servo_id)
                    raw = bus.read_u16(cfg.servo_id, 0x38) & 0x0FFF
                    self.pose[name] = (raw - cfg.center_raw) * cfg.direction * 360.0 / 4096.0
                    if name in self.fb:
                        self.fb[name] = self.pose[name]
                    # 嘴只在扳机或张望叫的时候上力矩。这里上电会把 ID 15 留在出力状态。
                    if name != "mouth":
                        bus.write_u8(cfg.servo_id, ADDR_TORQUE_ENABLE, 1)
                    bus.write_u16(cfg.servo_id, 0x30, 700 if name == "mouth" else 300)
                    bus.write_u8(cfg.servo_id, 0x29, 0)
                    bus.write(cfg.servo_id, 0x2E, signed_value(0))
                    print(f"{name} ID {cfg.servo_id}  现在 {self.pose[name]:+.1f}°", flush=True)
                except Exception as exc:
                    print(f"{name} 舵机没有应答（{exc}），这路先不动。", flush=True)
                    self.servos.pop(name, None)

    def _servo_loop(self) -> None:
        """舵机串口单独写。主循环只发 CAN，不再等串口 flush。"""
        while not self._servo_stop:
            t0 = time.monotonic()
            try:
                self._write_servos()
            except Exception as exc:
                note(f"舵机线程写入失败 {exc}")
            spent = time.monotonic() - t0
            time.sleep(max(0.005, 0.02 - spent))

    def _write_servos(self) -> None:
        ctrl = self.mouth.ctrl
        bus = self.mouth.bus
        if ctrl is None or bus is None or not self.servos:
            return
        try:
            from bus_servo import ADDR_GOAL_POSITION
            from servo_controller import ServoController
        except Exception:
            return
        with self.mouth.io_lock:
            if not self.servos:
                return
            pending = False
            for name, cfg in list(self.servos.items()):
                if name == "mouth":
                    angle = self.mouth.closed_deg + max(0.0, min(self.open_deg, self.pose["mouth"]))
                else:
                    angle = 180.0 + self.pose[name]
                try:
                    raw = ServoController.angle_to_raw(angle, cfg)
                    if self._last_raw.get(name) == raw:
                        continue
                    bus.write_u16(cfg.servo_id, ADDR_GOAL_POSITION, raw, flush=False)
                    self._last_raw[name] = raw
                    pending = True
                except Exception as exc:
                    print(f"{name} 舵机写入失败：{exc}", flush=True)
                    self.servos.pop(name, None)
                    self._last_raw.pop(name, None)
                    return
            if pending:
                try:
                    bus.ser.flush()
                except Exception as exc:
                    print(f"舵机串口刷新失败：{exc}", flush=True)
            for name in ("yaw", "roll"):
                cfg = self.servos.get(name)
                if cfg is None:
                    continue
                try:
                    raw_now = bus.read_u16(cfg.servo_id, 0x38) & 0x0FFF
                    self.fb[name] = (raw_now - cfg.center_raw) * cfg.direction * 360.0 / 4096.0
                except Exception:
                    pass


class DuckVolume:
    """手柄十字键上下调节音量。软件增益给鸭叫，系统喇叭同步到同一档。"""

    STEP = 0.05

    def __init__(self, speaker) -> None:
        self.speaker = speaker
        self.level = self._read_hw()
        self._held = 0
        self._repeat_at = 0.0
        self._push_soft()
        print(f"音量 {self.percent():.0f}%。十字键上加大，下减小。")

    def percent(self) -> float:
        return self.level * 100.0

    def _audio_env(self) -> dict:
        try:
            from play import audio_env
            return audio_env()
        except Exception:
            return os.environ.copy()

    def _read_hw(self) -> float:
        try:
            out = subprocess.check_output(
                ["wpctl", "get-volume", "@DEFAULT_AUDIO_SINK@"],
                text=True,
                stderr=subprocess.STDOUT,
                timeout=1.0,
                env=self._audio_env(),
            )
        except (OSError, subprocess.SubprocessError) as exc:
            note(f"读喇叭音量失败 {exc}")
            return 0.75
        if "MUTED" in out:
            note(f"喇叭已静音 {out.strip()}")
        for tok in out.replace("[MUTED]", " ").split():
            try:
                return max(0.0, min(1.0, float(tok)))
            except ValueError:
                continue
        return 0.75

    def _push_soft(self) -> None:
        if self.speaker is not None:
            self.speaker.volume = self.level

    def _push_hw(self) -> None:
        level = f"{self.level:.2f}"

        def _run() -> None:
            try:
                proc = subprocess.run(
                    ["wpctl", "set-volume", "@DEFAULT_AUDIO_SINK@", level],
                    capture_output=True,
                    text=True,
                    timeout=1.0,
                    check=False,
                    env=self._audio_env(),
                )
                if proc.returncode != 0:
                    err = ((proc.stderr or "") + (proc.stdout or "")).strip()
                    note(f"写喇叭音量失败 rc={proc.returncode} {err[:160]}")
            except (OSError, subprocess.SubprocessError) as exc:
                note(f"写喇叭音量失败 {exc}")

        threading.Thread(target=_run, daemon=True).start()

    def apply_hat(self, hat_y: float, now: float) -> bool:
        """十字键纵向。北通上推是负。返回这一拍音量是否变了。"""
        direction = 1 if hat_y <= -0.5 else -1 if hat_y >= 0.5 else 0
        if direction == 0:
            self._held = 0
            return False
        if direction != self._held:
            self._held = direction
            self._repeat_at = now + 0.35
            return self._step(direction)
        if now < self._repeat_at:
            return False
        self._repeat_at = now + 0.16
        return self._step(direction)

    def _step(self, direction: int) -> bool:
        nxt = max(0.0, min(1.0, round(self.level + self.STEP * direction, 2)))
        if abs(nxt - self.level) < 1e-4:
            return False
        self.level = nxt
        self._push_soft()
        self._push_hw()
        return True


class Gamepad:
    """读 /dev/input/js* 的最新摇杆位置。轴号和 watch_policy.py 一致。"""

    PATHS = ("/dev/input/js0", "/dev/input/js1", "/dev/input/js2", "/dev/input/js3")
    # 模拟扳机轴。数字键按北通常见布局：左侧 6/4，右侧 7/5。
    LT_AXIS = 5

    def __init__(self) -> None:
        self.axis = [0.0] * 8
        # 扳机静止是 -1；默认 0 会被当成半按，一上来嘴就开。
        self.axis[4] = -1.0
        self.axis[5] = -1.0
        self.axis_seen = [False] * 8
        self.buttons = [False] * 16
        self.button_a = False
        self.button_b = False
        self.button_x = False
        self.button_y = False
        self.button_rb = False
        self.fd = -1
        self.path = ""
        self.xbox = False
        self._next_open = 0.0
        self._next_warn = 0.0
        self._bogus_warned = False
        self.try_open()

    @staticmethod
    def _is_xbox(path: str) -> bool:
        name = os.path.basename(path)
        try:
            text = open(f"/sys/class/input/{name}/device/name", encoding="utf-8").read()
        except OSError:
            return False
        low = text.lower()
        return "x-box" in low or "xbox" in low

    def lb_held(self) -> bool:
        """Xbox 的 LB 是 js 4。这只北通的 Y 占了 js 4，LB 在 js 6。"""
        idx = 4 if getattr(self, "xbox", False) else 6
        return idx < len(self.buttons) and bool(self.buttons[idx])

    def y_held(self) -> bool:
        """长按起立看的是脸部 Y，不是肩键。Xbox 的 Y 在 js 3，北通在 js 4。"""
        idx = 3 if self.xbox else 4
        return self.fd >= 0 and idx < len(self.buttons) and self.buttons[idx]

    def try_open(self) -> None:
        if self.fd >= 0:
            return
        now = time.monotonic()
        if now < self._next_open:
            return
        self._next_open = now + 1.0
        last_exc: OSError | None = None
        for path in self.PATHS:
            try:
                self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as exc:
                last_exc = exc
                continue
            self.path = path
            self.xbox = self._is_xbox(path)
            self._next_warn = 0.0
            self._bogus_warned = False
            self.axis = [0.0] * 8
            self.axis[4] = -1.0
            self.axis[5] = -1.0
            self.axis_seen = [False] * 8
            layout = "Xbox，Y 在脸部北键" if self.xbox else "北通"
            print(
                f"手柄已接入 {path}（{layout}）。请确认是 PC/XInput 模式（摇杆回中应为 0）。"
                "左摇杆前进后退和转弯，右摇杆左右自转，B 键卸力，长按 Y 再进入。"
            )
            return
        if now >= self._next_warn:
            print(
                f"手柄未连接：在 {', '.join(self.PATHS)} 都没找到（{last_exc}）。"
                "检查接收器和手柄电源，轮子保持停止，插好后会自动重连。"
            )
            self._next_warn = now + 5.0

    def drop(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1
        self.axis = [0.0] * 8
        self.axis[4] = -1.0
        self.axis[5] = -1.0
        self.axis_seen = [False] * 8
        self.buttons = [False] * 16
        self.button_rb = False
        self._next_open = time.monotonic() + 0.5

    @staticmethod
    def sticks_look_bogus(fwd: float, turn: float, spin: float) -> bool:
        """多轴同时卡在 ±0.5 附近 = 常见错误手柄模式，指令不可信。"""
        halfish = sum(1 for v in (fwd, turn, spin) if abs(abs(v) - 0.5) < 0.06)
        return halfish >= 2

    def poll(self) -> tuple[float, float, float, int, float, bool, bool]:
        """返回（前进，左转，左自转，档位 0/1/2，升降，LT按下，RT按下）。摇杆量推左/推前/推上为正。"""
        self.try_open()
        if self.fd >= 0:
            while True:
                try:
                    blob = os.read(self.fd, 8 * 64)
                except BlockingIOError:
                    break
                except OSError:
                    self.drop()
                    break
                if not blob or len(blob) < 8:
                    self.drop()
                    break
                for off in range(0, len(blob) - 7, 8):
                    _t, value, kind, number = struct.unpack_from("IhBB", blob, off)
                    init = bool(kind & 0x80)
                    kind &= ~0x80
                    if kind == 0x02 and number < 8:
                        self.axis[number] = max(-1.0, min(1.0, value / 32767.0))
                        self.axis_seen[number] = True
                    elif kind == 0x01 and number < 16:
                        self.buttons[number] = bool(value)
                        if not init and value == 1 and number == 0:
                            self.button_a = True
                        if not init and value == 1 and number == 1:
                            self.button_b = True
                        if self.xbox:
                            # Xbox 360：A0 B1 X2 Y3 LB4 RB5。Y 是 3，长按看 buttons[3]。
                            if not init and value == 1 and number == 2:
                                self.button_x = True
                            if not init and value == 1 and number == 3:
                                self.button_y = True
                            if not init and value == 1 and number == 5:
                                self.button_rb = True
                        else:
                            # 北通丝印 X 在 js 2，内核 BTN_X 在 js 3，两个都算。
                            if not init and value == 1 and number in (2, 3):
                                self.button_x = True
                            # Y 键在 js 4。不要把 4 当成 LT。
                            if not init and value == 1 and number == 4:
                                self.button_y = True
                            # 这只北通 js 7 是 RB（BTN_TR），不是右扳机。
                            if not init and value == 1 and number == 7:
                                self.button_rb = True
        # 轴 1 前推在这只北通上已经是负值。再取反会让前推变成后退。
        fwd = self.axis[1]
        turn = -self.axis[0]
        # 北通右摇杆横向是 axis 2、纵向是 axis 3，推上为正（升高）。
        spin = -self.axis[2]
        height = -self.axis[3]
        # 档位：0 普通，1 按 LT/LB 高速。不用 button 4（Y）。
        lt = self.buttons[6] or (
            self.axis_seen[self.LT_AXIS] and self.axis[self.LT_AXIS] > 0.3
        )
        # 右扳机数字全按在 js 9。js 7 是 RB，不能算进扳机。
        rt = self.buttons[9] or self.buttons[5]
        gear = 1 if lt else 0
        if self.fd < 0:
            return 0.0, 0.0, 0.0, 0, 0.0, False, False
        return fwd, turn, spin, gear, height, lt, rt

    @staticmethod
    def _axis_as_trigger(raw: float) -> float:
        """扳机静止是 -1，踩满是 +1。"""
        return max(0.0, min(1.0, (raw + 1.0) * 0.5))

    def rt_level(self) -> float:
        """右扳机。模拟量在轴 4（静止 -32767），数字键在 7 或 5。未见轴事件前当松开。"""
        if self.buttons[9] or self.buttons[5]:
            return 1.0
        if not self.axis_seen[4]:
            return 0.0
        return self._axis_as_trigger(self.axis[4])

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


def main() -> int:
    parser = argparse.ArgumentParser(description="站立姿态下手柄轮行驾驶")
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--pose", default="drive", help="初始姿态名，用 pose_config.yaml 里的 drive")
    parser.add_argument("--vmax", type=float, default=10.0, help="按住 LT 的全速 rad/s。不按只有一半")
    parser.add_argument(
        "--vmax-fast",
        type=float,
        default=10.0,
        help="保留参数。全速以 --vmax 为准，默认半速，按住 LT 才到 --vmax",
    )
    parser.add_argument("--turn", type=float, default=6.0, help="按住 LT 时左摇杆左右转弯的差速上限 rad/s，默认只有一半")
    parser.add_argument("--spin", type=float, default=4.0, help="按住 LT 时右摇杆原地自转的差速上限 rad/s，默认只有一半")
    parser.add_argument("--accel", type=float, default=25.0, help="轮速变化率 rad/s^2。半速大约 0.2 秒加满或停住")
    parser.add_argument(
        "--speed-smooth",
        type=float,
        default=0.04,
        help="轮速指令低通时间常数秒，只抹斜坡两头。0 表示只保留加速度斜坡",
    )
    parser.add_argument("--tqe", type=float, default=1.0, help="关节力矩保护上限 Nm，全程生效")
    parser.add_argument("--wheel-tqe", type=float, default=1.0, help="轮电机力矩保护上限 Nm")
    parser.add_argument("--hip-tqe", type=float, default=1.0, help="自平衡开启时髋 pitch 力矩上限 Nm")
    parser.add_argument(
        "--no-wait-y",
        "--no-wait-space",
        action="store_true",
        dest="no_wait_y",
        help="不等长按 Y，扫描后立刻进入姿态过渡",
    )
    parser.add_argument("--height-rate", type=float, default=0.15, help="升降全行程速率 1/s，右摇杆全推约 7 秒走完")
    parser.add_argument("--swap-wheels", action="store_true", help="交换左右轮（改回 1 号当左轮、6 号当右轮）")
    parser.add_argument("--neck-seconds", type=float, default=1.5, help="结束时脖子回 0 位的过渡秒数")
    parser.add_argument("--no-led", action="store_true", help="不接灯环，手柄 X 无效")
    parser.add_argument("--no-balance", action="store_true", help="关闭 IMU 自平衡负反馈")
    parser.add_argument("--balance-kp", type=float, default=1.0, help="平衡 P：倾角每 1° 出 1° 髋补偿，用来在坡上拉平")
    parser.add_argument("--balance-kd", type=float, default=0.1, help="平衡 D：只抑制真实转动，不跟着晃动加码")
    parser.add_argument("--balance-max", type=float, default=40.0, help="平衡补偿限幅（度）")
    parser.add_argument("--balance-neck", type=float, default=0.45, help="neck pitch 随髋平衡补偿的倍率")
    parser.add_argument(
        "--neck-forward",
        type=float,
        default=110.0,
        help="完全收缩时脖子前伸角度，不会超过站立姿态的脖子角度",
    )
    parser.add_argument("--balance-flip", action="store_true", help="平衡补偿方向反了时整体翻转")
    args = parser.parse_args()

    cfg = pose.load_config(pose.CONFIG_PATH)
    cfg["interface"] = args.iface

    spec = pose.pose_spec(cfg, args.pose)
    joints_cfg = spec.get("joints") or {}
    if not joints_cfg:
        print(f"姿态 {args.pose} 还没有角度。先执行: python3 pose_contrl/pose.py capture {args.pose}", file=sys.stderr)
        return 2
    stand_deg = {int(k): float(v) for k, v in joints_cfg.items()}

    # 升降的伸直点：extended 与 stand 一致，膝 / 髋 pitch 伸直到 0。
    extended_deg: dict[int, float] = {}
    try:
        extended_spec = pose.pose_spec(cfg, "extended")
        extended_deg = {
            int(k): float(v) for k, v in (extended_spec.get("joints") or {}).items()
        }
    except SystemExit:
        print("没有 extended 姿态，升降锁定在收缩位。先把腿摆到物理伸直再采集 extended。")

    lean_left_deg, lean_right_deg = load_lean_targets(cfg)
    print(
        "侧倾目标（yaml）："
        f"左 {[f'{m}:{lean_left_deg[m]:+.1f}°' for m in ROLL_IDS]}  "
        f"右 {[f'{m}:{lean_right_deg[m]:+.1f}°' for m in ROLL_IDS]}"
    )

    pad_wait = Gamepad()
    start_latched = False
    y_down_at: float | None = None
    scan_fails = 0

    def note_start_hold() -> None:
        nonlocal start_latched, y_down_at
        if pad_wait.y_held():
            if y_down_at is None:
                y_down_at = time.monotonic()
            elif not start_latched and time.monotonic() - y_down_at >= START_Y_HOLD_S:
                start_latched = True
                print(
                    f"长按 Y 已确认（{START_Y_HOLD_S:.0f}s）。关节一上线就进入轮行。",
                    flush=True,
                )
        else:
            y_down_at = None

    while True:
        try:
            bus, ids = pose.open_bus(
                cfg,
                on_step=lambda: (pad_wait.poll(), note_start_hold(), note_pad_edges(pad_wait)),
            )
        except SystemExit as exc:
            scan_fails += 1
            if scan_fails % 3 == 0:
                print("关节持续无应答，重新拉起 can0。", flush=True)
                try:
                    subprocess.run(
                        [str(pose.MOTOR_DIR / "setup_can0.sh"), args.iface],
                        timeout=8,
                        check=False,
                    )
                except (OSError, subprocess.SubprocessError) as reset_exc:
                    print(f"拉起 can0 失败：{reset_exc}", flush=True)
            print(f"{exc} 关节还没上线，继续听手柄。", flush=True)
            watch_pad(pad_wait, 0.6, note_start_hold)
            continue
        left_id, right_id = (WHEEL_RIGHT, WHEEL_LEFT) if args.swap_wheels else (WHEEL_LEFT, WHEEL_RIGHT)
        # 13/14 是总线舵机，不在 CAN 扫描里；不能当成站立 CAN 关节卡死。
        bus_servo_ids = {HEAD_YAW_ID, HEAD_ROLL_ID}
        missing_wheels = [w for w in WHEELS if w not in ids]
        missing_stand = [
            mid for mid in stand_deg if mid not in ids and mid not in bus_servo_ids
        ]
        if not missing_wheels and not missing_stand:
            break
        scan_fails += 1
        if missing_wheels:
            print(f"轮电机 {missing_wheels} 没有应答。", flush=True)
        if missing_stand:
            print(f"站立关节 {missing_stand} 没有应答。", flush=True)
        if scan_fails % 3 == 0:
            print("关节持续不齐，重新拉起 can0。", flush=True)
            bus.close()
            try:
                subprocess.run(
                    [str(pose.MOTOR_DIR / "setup_can0.sh"), args.iface],
                    timeout=8,
                    check=False,
                )
            except (OSError, subprocess.SubprocessError) as reset_exc:
                print(f"拉起 can0 失败：{reset_exc}", flush=True)
        else:
            bus.close()
        print("关节还没齐，继续听手柄。长按 Y 会在关节上线后进入。", flush=True)
        watch_pad(pad_wait, 0.6, note_start_hold)
    pad_wait.close()
    hz = max(20.0, float(cfg.get("hz", 50.0)))
    period = 1.0 / hz
    wheel_link = None
    try:
        from wheel_rt import WheelLink

        wheel_link = WheelLink.start(
            {
                "iface": args.iface,
                "left_id": left_id,
                "right_id": right_id,
                "vmax": args.vmax,
                "vmax_fast": args.vmax_fast,
                "turn": args.turn,
                "spin": args.spin,
                "accel": args.accel,
                "smooth": args.speed_smooth,
                "period": period,
                "arm_s": SPEED_ARM_S,
            }
        )
        print(
            "轮速已拆到独立进程。主程序卡住时轮子仍跟摇杆，松杆或按 B 会停。",
            flush=True,
        )
    except Exception as exc:
        print(f"轮速进程没起来，仍由主程序发轮速：{exc}", flush=True)
        wheel_link = None
    print(f"  关节在线 {sorted(ids)}，左轮 {left_id} 号，右轮 {right_id} 号")
    # 扫描刚应答完，先记下角度。等长按 Y 之后总线容易被停止帧堵住，读不全时用这份补。
    boot_deg = pose.read_degrees(bus, ids, retries=2, strict=False)
    if len(boot_deg) < len(ids):
        missed = [mid for mid in ids if mid not in boot_deg]
        print(f"开机位置未齐，缺 {missed}，进姿态前会再读一次。")

    torque_nm = abs(float(args.tqe))
    running = True
    stop_hits = 0
    released = False

    def _stop(*_):
        nonlocal running, stop_hits
        stop_hits += 1
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    hold_ids = [mid for mid in ids if mid not in WHEELS]
    cmd_left = 0.0
    cmd_right = 0.0
    spd_left = 0.0
    spd_right = 0.0
    led = None
    imu = None
    balance = None
    mouth = None
    head = None
    try:
        # 默认卸力：等长按 Y 前不给腿发位置/速度力矩。RB 可先开头部表演。
        bus.disable_all(ids)
        print("当前为卸力状态（停止模式），可手动摆姿。")

        led = LedRing()
        if not args.no_led:
            led.start()
        if not args.no_balance:
            imu = BodyImu()
            if imu.ok:
                balance = Balance(
                    imu,
                    args.balance_kp,
                    args.balance_kd,
                    args.balance_max,
                    args.balance_neck,
                    args.balance_flip,
                )
                print(
                    f"平衡估计：陀螺积分 + 加速度 {Balance.ACC_TAU_S:.1f}s 修正，"
                    f"kp={args.balance_kp:.2f} kd={args.balance_kd:.2f} °/(°/s) 限幅 ±{args.balance_max:.0f}°。"
                    "自平衡默认关，短按 Y 打开，再按 Y 关掉。"
                )
        # 卸力等待时还不出力。进入轮行后自平衡仍默认关，短按 Y 才开。
        balance_on = False
        mouth = Mouth()

        entered = False
        while running:
            if start_latched and not entered:
                print("扫描时长按的 Y 生效，开始进入轮行姿态。", flush=True)
                start_latched = False
            elif (not args.no_wait_y) or entered:
                print(
                    f"已卸力。力矩保护 {torque_nm:.1f} N·m。"
                    f"RB 可开头部表演（腿保持卸力）；"
                    f"扶稳后长按手柄 Y {START_Y_HOLD_S:.0f} 秒才上力矩进入轮行姿态；"
                    "Ctrl+C 退出程序。"
                )
                if not wait_for_y(
                    lambda: running,
                    bus=bus,
                    ids=ids,
                    stand_deg=stand_deg,
                    torque_nm=torque_nm,
                    period=period,
                    mouth=mouth,
                    led=led,
                    pad=wheel_link.view if wheel_link is not None else None,
                ):
                    print("已取消，保持卸力退出。")
                    bus.disable_all(ids)
                    return 0
                if not running:
                    print("已取消，保持卸力退出。")
                    bus.disable_all(ids)
                    return 0
            entered = True
            released = False
            balance_on = False

            # 卸力后先上力矩并切位置模式，再读角度；否则回包经常读不到。
            for mid in hold_ids:
                if mid not in bus.motors:
                    continue
                try:
                    bus.set_mode(mid, MODE_POS_VEL_TQE)
                    bus.enable(mid)
                    bus.set_torque_limit(mid, torque_nm)
                except OSError:
                    pass
            time.sleep(0.05)
            # 先逐台读位置，再停轮。先停轮会连发停止帧，把腿的状态回包冲掉。
            fresh = pose.read_degrees(bus, hold_ids, retries=5, strict=False)
            # 必须读到实测角才站立。猜起点会“指令成功、腿不动”，像电机掉线。
            missing_pos = [mid for mid in hold_ids if mid not in fresh]
            if missing_pos:
                print(
                    f"关节掉线/读角失败: {missing_pos}（{len(fresh)}/{len(hold_ids)}）。"
                    "保持卸力，请检查电机供电和 CAN，再长按 Y。",
                    flush=True,
                )
                continue
            start_deg = dict(fresh)
            if any(mid not in fresh for mid in hold_ids if mid in boot_deg):
                pass
            print(f"已读到全部 {len(fresh)} 个关节角度，开始往站立目标走。", flush=True)
            # 腿、头俯仰、脖子都走到 drive/stand 目标角。轮子失能。
            leg_hold = [mid for mid in hold_ids if mid not in (HEAD_PITCH_ID, NECK_PITCH_ID)]
            head_hold = [
                mid for mid in (HEAD_PITCH_ID, NECK_PITCH_ID) if mid in start_deg and mid in bus.motors
            ]
            for mid in leg_hold + head_hold:
                bus.set_torque_limit(mid, torque_nm)
            for wid in WHEELS:
                bus.disable(wid)
            print("姿态阶段轮电机（1、6 号）保持失能，不发指令。")
            print(
                f"头俯仰收到 {stand_deg.get(HEAD_PITCH_ID, 0.0):.1f}°，"
                f"脖子收到 {stand_deg.get(NECK_PITCH_ID, 0.0):.1f}°。按 RB 才表演。"
            )
            time.sleep(0.02)
            duration = max(0.5, float(cfg.get("transition_s", 3.0)))
            vel_cap = max(1.5, abs(float(cfg.get("vel_limit", 1.0))))
            print(f"进入轮行姿态 {args.pose}，过渡 {duration:.1f}s，力矩上限 {torque_nm:.1f} N·m ...")
            print("各关节并行插值到站立目标角，互不等待，结束时保持目标角。")
            print("右摇杆只升降腿。")
            if wheel_link is not None:
                wheel_link.set_quiet(True)
            settle_deg = {mid: float(start_deg[mid]) for mid in leg_hold + head_hold}

            def _slew_to_stand(seconds: float, goals: dict[int, float]) -> None:
                """各关节从起点平滑插值到站立目标，直接发目标轨迹，不再用超前钳位卡半程。"""
                if not goals:
                    return
                ids_move = list(goals)
                span = max(abs(goals[mid] - start_deg.get(mid, goals[mid])) for mid in goals)
                # 行程大时自动加长，避免 3s 内冲不完。
                need = max(seconds, span / 40.0)
                if need > seconds + 0.05:
                    print(f"最大关节行程 {span:.1f}°，过渡延长到 {need:.1f}s", flush=True)
                    seconds = need
                t0 = time.monotonic()
                while running:
                    now = time.monotonic()
                    u = (now - t0) / seconds
                    s = pose.smootherstep(min(1.0, max(0.0, u)))
                    cmd = {
                        mid: float(start_deg.get(mid, goal)) + (goal - float(start_deg.get(mid, goal))) * s
                        for mid, goal in goals.items()
                    }
                    settle_deg.update(cmd)
                    pose.command_position(
                        bus, ids_move, cmd, torque_nm, vel_limit=vel_cap, strict=False
                    )
                    bus.collect(timeout=min(0.004, period * 0.3))
                    if u >= 1.0:
                        break
                    spent = time.monotonic() - now
                    if spent < period:
                        time.sleep(period - spent)
                # 结束一律落到站立目标角并短时保持，不再停在半程。
                settle_deg.update(goals)
                hold_t0 = time.monotonic()
                while running and time.monotonic() - hold_t0 < 0.6:
                    pose.command_position(
                        bus, ids_move, goals, torque_nm, vel_limit=vel_cap, strict=False
                    )
                    bus.collect(timeout=0.002)
                    time.sleep(period)
                print("各关节已指令到站立目标角。", flush=True)

            try:
                all_goals = {
                    mid: float(stand_deg[mid])
                    for mid in leg_hold
                    if mid in start_deg and mid in stand_deg
                }
                for mid in (HEAD_PITCH_ID, NECK_PITCH_ID):
                    if mid in head_hold and mid in stand_deg:
                        all_goals[mid] = float(stand_deg[mid])
                _slew_to_stand(duration, all_goals)
            finally:
                # 先别放轮速进程。它在 drive 标志没置上时会连发停止帧，把刚切的速度模式打掉。
                pass
            if not running:
                print("站立过渡被打断，保持当前位置退出。")
                return 0
            print("已站稳。下面 1 号和 6 号切速度控制，其余关节保持站立角。")

            # 必须先切到速度模式（0x0B）。在位置模式下发速度帧，
            # 位置字 0x8000 会被当成 -20.6 rad 的位置目标，轮子会自己全速跑。
            # 轮电机通讯超时 300 ms：程序退出或断连后轮子自己停。
            for wid in WHEELS:
                bus.set_mode(wid, MODE_VELOCITY)
                bus.set_timeout_ms(wid, 300)
            time.sleep(0.05)

            # 接管检查：连续发 0 速 0.6 秒，轮子必须停住，否则不进驾驶。
            pad = None
            takeover_ok = False
            check_t0 = time.monotonic()
            while running and time.monotonic() - check_t0 < 0.6:
                pose.command_position(
                    bus, list(settle_deg), settle_deg, torque_nm, vel_limit=0.6, strict=False
                )
                for wid in WHEELS:
                    send_speed(bus, bus.motors[wid], 0.0, args.wheel_tqe)
                bus.read_status(left_id)
                bus.read_status(right_id)
                bus.collect(timeout=0.002)
                time.sleep(period)
            fb_l = bus.motors[left_id].state.velocity * wheel_sign(left_id)
            fb_r = bus.motors[right_id].state.velocity * wheel_sign(right_id)
            if abs(fb_l) <= 1.0 and abs(fb_r) <= 1.0:
                takeover_ok = True
                print(f"轮子已停住（反馈 左{fb_l:+.2f} 右{fb_r:+.2f} rad/s），进入驾驶。")
            else:
                print(
                    f"轮子没有停住：反馈 左{fb_l:+.2f} 右{fb_r:+.2f} rad/s。"
                    "取消驾驶，走结束流程。",
                    file=sys.stderr,
                )

            pad = wheel_link.view if wheel_link is not None else Gamepad()
            volume = DuckVolume(mouth.speaker)
            mouth_level = 0.0
            mouth_was_down = False
            mouth_off_at = 0.0
            rt_down_at = 0.0
            long_quack_sent = False
            roll_u = 0.0
            roll_held = 0
            roll_scale_prev = 0.5
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            log_path = LOG_DIR / f"drive_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            log_f = log_path.open("w", newline="", encoding="utf-8", buffering=1)
            prune_csv_logs(LOG_DIR, "drive_", 10)
            writer = csv.writer(log_f)
            writer.writerow(
                [
                    "t_s", "dt_s", "loop_ms", "fwd", "turn", "spin", "gear",
                    "height_stick", "height_u", "height_cap",
                    "cmd_left_rad_s", "cmd_right_rad_s",
                    "fb_left_rad_s", "fb_right_rad_s", "torque_left_nm", "torque_right_nm",
                    "voltage_v", "battery_pct", "lean_deg", "balance_hip_deg", "balance_on",
                    "can_tx", "can_rx", "can_tx_err", "can_rx_err", "can_tx_drop", "can_rx_drop",
                    "can_send_fail",
                ]
            )
            pose_ids = [
                mid for mid in hold_ids if mid not in LIFT_IDS and mid not in NECK_IDS
            ]
            lift_ids = [mid for mid in LIFT_IDS if mid in ids]
            neck_ids = [mid for mid in (HEAD_PITCH_ID, NECK_PITCH_ID) if mid in ids and mid in stand_deg]
            if head is not None:
                head.release()
            head = HeadLook(mouth, stand_deg)
            head.hold_current(
                settle_deg.get(HEAD_PITCH_ID, stand_deg.get(HEAD_PITCH_ID, 0.0)),
                settle_deg.get(NECK_PITCH_ID, start_deg.get(NECK_PITCH_ID, 0.0)),
            )
            # drive yaml 的 13/14：进入轮行后立刻收到默认 yaw/roll。
            head.center_yaw(release_torque=False)
            # 升降进度 u：0 是 drive 收缩位（最低），1 是 extended 伸直位（最高）。
            # 升降关节在两组实测角度之间逐关节插值，不拟合数学 0 位。
            lift_ok = all(mid in extended_deg for mid in lift_ids)
            height_u = 0.0
            print(
                "开始驾驶。左摇杆上下前进后退，左摇杆左右转弯，右摇杆左右自转，右摇杆上下只升降腿。"
                f"前 {SPEED_ARM_S:.0f}s 不发轮速。"
                f"默认半速 ±{args.vmax * 0.5:.0f} rad/s，按住 LT 全速 ±{args.vmax:.0f} rad/s。"
                f"扳机张嘴（上限 {MOUTH_OPEN_MAX_DEG:.0f}°）并鸭叫。RB 开关头部张望（默认关）。"
                "十字键上下调音量，左右侧倾（默认半幅，LT 满幅）。"
                f"平时力矩 {torque_nm:.1f} N·m，自平衡默认关，短按 Y 才开，髋 {args.hip_tqe:.1f} N·m。"
                "倒地后按 LB 跑起身（启用前只推理）；站立后按 A 跑前左翻滚；再按同键退出。"
                "B 键卸力停下，长按 Y 再进入。Ctrl+C 退出程序。"
            )
            drive_t0 = time.monotonic()
            speed_armed = False
            next_print = drive_t0
            next_status = drive_t0
            next_miss = drive_t0
            prev_t = drive_t0
            boost_prev = 0
            hip_tqe_sent = torque_nm
            hip_hold = 0.0
            prev_lean = 0.0
            hip_frozen = False
            jump_t0 = None
            lift_deg = {mid: stand_deg[mid] for mid in lift_ids}
            gear_names = ("半速", "全速")
            gear_caps = (args.vmax * 0.5, args.vmax)
            global diag
            diag = DriveDiag(LOG_DIR / f"diag_{time.strftime('%Y%m%d_%H%M%S')}.log")
            try:
                from play import sink_status
                diag.event("喇叭 " + sink_status())
            except Exception as exc:
                diag.event(f"喇叭状态读不到 {exc}")
            diag.event("轮速在独立进程。主循环停住时摇杆和 B 仍由轮速进程处理。")
            print(f"排查日志 {diag.path}", flush=True)
            if wheel_link is not None and takeover_ok:
                wheel_link.clear_estop()
                wheel_link.set_force_zero(False)
                wheel_link.set_drive(True)
                # 轮子只由主进程发。轮速进程再发速度或停止帧，会把 1 号打回 0。
                wheel_link.set_quiet(True)
            getup = GetupPolicy()
            roulade = RouladePolicy()
            getup_quiet = False
            getup_stream = False
            lb_prev = False
            roulade_was_active = False

            def set_getup_stream(on: bool) -> None:
                """起身/翻滚时让关节按 20ms 回状态。平时关掉，避免回包把轮速挤掉。"""
                for mid in ids:
                    try:
                        bus.set_timeout_ms(mid, 20 if on else 0)
                    except OSError:
                        pass
            print(getup.status_line(), flush=True)
            print(roulade.status_line(), flush=True)
            # 角度没变就不要 50Hz 重发。10 个关节每拍都发，总线大约 600 帧/秒，
            # 轮子的速度 0 会被挤掉，电机就一直保持上一档转速。
            pose_hold_cmd: dict[int, float] = {}
            pose_hold_t: dict[int, float] = {}
            wheel_hold: dict[int, float] = {
                wid: float(bus.motors[wid].state.position)
                for wid in (left_id, right_id)
                if wid in bus.motors
            }

            def send_held(joint_ids, degrees, torque, vel) -> list[int]:
                now_send = time.monotonic()
                due: list[int] = []
                for mid in joint_ids:
                    if mid not in degrees:
                        continue
                    target = float(degrees[mid])
                    prev_ang = pose_hold_cmd.get(mid)
                    age = now_send - pose_hold_t.get(mid, 0.0)
                    if prev_ang is None or abs(target - prev_ang) >= 0.05 or age >= 0.10:
                        due.append(mid)
                if not due:
                    return []
                missed_ids = pose.command_position(
                    bus, due, degrees, torque, vel_limit=vel, strict=False
                )
                failed = set(missed_ids)
                for mid in due:
                    if mid in failed:
                        continue
                    pose_hold_cmd[mid] = float(degrees[mid])
                    pose_hold_t[mid] = now_send
                return missed_ids

            can_now = can_counters()
            next_can = 0.0
            try:
                while running and takeover_ok:
                    diag.mark("poll")
                    loop_t = time.monotonic()
                    # 用真实循环间隔算斜坡，循环被拖慢时指令也不会滞后。
                    dt_real = max(0.001, min(0.1, loop_t - prev_t))
                    prev_t = loop_t
                    fwd_s, turn_s, spin_s, boost, height_s, lt_on, rt_on = pad.poll()
                    # 错误手柄模式：多轴同时卡在 ±0.5，整帧指令作废。
                    pad_bogus = Gamepad.sticks_look_bogus(fwd_s, turn_s, spin_s)
                    if pad_bogus:
                        if not pad._bogus_warned:
                            print(
                                "手柄模式异常（摇杆同时卡在 ±0.5），本帧指令不执行。"
                                "请切到 PC/XInput 模式并回中摇杆。",
                                flush=True,
                            )
                            pad._bogus_warned = True
                        fwd_s = turn_s = spin_s = height_s = 0.0
                        boost = 0
                        lt_on = False
                        rt_on = False
                    elif pad._bogus_warned:
                        print("手柄摇杆已恢复正常。", flush=True)
                        pad._bogus_warned = False

                    speed_ready = (loop_t - drive_t0) >= SPEED_ARM_S
                    if speed_ready and not speed_armed:
                        speed_armed = True
                        print(f"轮速已解锁（启动已满 {SPEED_ARM_S:.0f}s）。", flush=True)
                    if not speed_ready or pad_bogus:
                        fwd_s = turn_s = spin_s = 0.0

                    hat_x = pad.axis[6] if len(pad.axis) > 6 else 0.0
                    hat_y = pad.axis[7] if len(pad.axis) > 7 else 0.0
                    if not pad_bogus and volume.apply_hat(hat_y, loop_t):
                        print(f"音量 {volume.percent():.0f}%", flush=True)
                    roll_dir = 0 if pad_bogus else (1 if hat_x >= 0.5 else -1 if hat_x <= -0.5 else 0)
                    # 默认半幅侧倾；按住 LT 才到 yaml 满幅。
                    roll_scale = 1.0 if lt_on else 0.5
                    roll_target = float(roll_dir) * roll_scale
                    lean_level = "满幅" if lt_on else "半幅"
                    if roll_dir != roll_held:
                        roll_held = roll_dir
                        if roll_dir == 0:
                            print("侧倾回中。", flush=True)
                        else:
                            side = "向右" if roll_dir > 0 else "向左"
                            print(f"侧倾：{side}（{lean_level}）。", flush=True)
                    elif roll_dir != 0 and roll_scale != roll_scale_prev:
                        print(f"侧倾改为{lean_level}。", flush=True)
                    roll_scale_prev = roll_scale
                    # roll_u∈[-1,1]：-1 左倾、+1 右倾；速率按侧倾目标角峰值换算成 °/s。
                    lean_span = max(
                        abs(lean_right_deg.get(mid, 20.0) - stand_deg.get(mid, 0.0))
                        for mid in ROLL_IDS
                    )
                    lean_span = max(lean_span, 1.0)
                    roll_u = ramp(roll_u, roll_target, ROLL_RATE_DEG_S / lean_span, dt_real)
                    if pad.button_rb and head is not None and not pad_bogus:
                        pad.button_rb = False
                        head.toggle()
                    rt = 0.0 if pad_bogus else max(pad.rt_level(), 1.0 if rt_on else 0.0)
                    # 张望自己管嘴。这段时间右扳机不再改嘴，避免两路抢舵机。
                    if head is not None and head.active():
                        mouth_was_down = False
                    elif rt >= 0.35:
                        if not mouth_was_down:
                            mouth_off_at = 0.0
                            mouth.set_level(1.0)
                            mouth.quack("short")
                            mouth_level = 1.0
                            mouth_was_down = True
                            rt_down_at = loop_t
                            long_quack_sent = False
                            print("右扳机：张嘴，短叫。", flush=True)
                        elif not long_quack_sent and loop_t - rt_down_at >= 3.0:
                            if mouth.quack("long"):
                                long_quack_sent = True
                                print("右扳机按住 3 秒：长鸣。", flush=True)
                    elif rt < 0.2 and mouth_was_down:
                        mouth.set_level(0.0)
                        mouth_level = 0.0
                        mouth_was_down = False
                        mouth_off_at = loop_t + 0.35
                    if (
                        mouth_off_at > 0.0
                        and loop_t >= mouth_off_at
                        and not mouth_was_down
                        and not (head is not None and head.active())
                    ):
                        mouth.torque(False)
                        mouth_off_at = 0.0
                    gear_now = int(boost)
                    if pad.button_b or (wheel_link is not None and wheel_link.estop()):
                        if wheel_link is not None:
                            wheel_link.set_drive(False)
                        pad.button_b = False
                        print("B 键：卸力停下。到位后长按 Y 再进入。", flush=True)
                        break
                    if pad_bogus:
                        # 错误模式边沿一律丢掉，只保留 B 紧急停车。
                        pad.button_a = False
                        pad.button_x = False
                        pad.button_y = False
                        pad.button_rb = False
                    if pad.button_x:
                        pad.button_x = False
                        print(f"灯效：{led.cycle()}", flush=True)
                    led.drain()
                    # A 边沿在下面和翻滚策略一起处理，这里只清标志避免误进起跳。
                    a_edge = False
                    if pad.button_a:
                        pad.button_a = False
                        a_edge = True
                    if pad.button_y:
                        pad.button_y = False
                        if balance is not None:
                            balance_on = not balance_on
                            print(
                                "Y：进入自平衡。" if balance_on else "Y：退出自平衡，补偿平滑回零。",
                                flush=True,
                            )
                    if gear_now != boost_prev:
                        print(
                            f"{gear_names[gear_now]}档：速度上限 ±{gear_caps[gear_now]:.0f} rad/s",
                            flush=True,
                        )
                        boost_prev = gear_now
                    jump_u = None
                    if jump_t0 is not None:
                        jumped = loop_t - jump_t0
                        if jumped < JUMP_HALF_S:
                            jump_u = jumped / JUMP_HALF_S
                        elif jumped < 2.0 * JUMP_HALF_S:
                            jump_u = 1.0 - (jumped - JUMP_HALF_S) / JUMP_HALF_S
                        else:
                            jump_t0 = None
                            height_u = 0.0
                            print("起跳结束，腿回到收缩。", flush=True)

                    if wheel_link is not None:
                        wheel_link.set_force_zero(jump_u is not None)
                        spd_left, spd_right = wheel_link.commands()
                        cmd_left, cmd_right = spd_left, spd_right
                    else:
                        vmax_now = gear_caps[gear_now]
                        scale = 0.5 if gear_now == 0 else 1.0
                        tgt_left, tgt_right = wheel_targets(
                            fwd_s, turn_s, spin_s, vmax_now,
                            args.turn * scale, args.spin * scale,
                        )
                        cmd_left = ramp(cmd_left, tgt_left, args.accel, dt_real)
                        cmd_right = ramp(cmd_right, tgt_right, args.accel, dt_real)
                        spd_left = lowpass(spd_left, cmd_left, args.speed_smooth, dt_real)
                        spd_right = lowpass(spd_right, cmd_right, args.speed_smooth, dt_real)
                        if jump_u is not None:
                            cmd_left = spd_left = 0.0
                            cmd_right = spd_right = 0.0

                    # 右摇杆上推升高（u 增大、走向伸直点），下拉降低（走向收缩点）。
                    if lift_ok and jump_u is None:
                        height_u = max(
                            0.0,
                            min(1.0, height_u + deadzone(height_s) * args.height_rate * dt_real),
                        )
                    # 高度只跟右摇杆。扳机留给嘴舵机，不再把身子压下去。
                    height_cap = 1.0

                    # 按 Y 后立即实时平衡，静止、坡上、行驶都出力。再按 Y 才平滑回零。
                    balance_active = balance_on
                    hip_tqe_now = args.hip_tqe if balance_active else torque_nm
                    if hip_tqe_now != hip_tqe_sent:
                        for hid in HIP_SIGN:
                            if hid in bus.motors:
                                bus.set_torque_limit(hid, hip_tqe_now)
                        hip_tqe_sent = hip_tqe_now
                        print(f"髋力矩上限 {hip_tqe_now:.1f} N·m", flush=True)
                    if balance is not None:
                        lean_deg, d_hip, d_neck = balance.update(dt_real, balance_active)
                    else:
                        lean_deg, d_hip, d_neck = 0.0, 0.0, 0.0
                    hip_torque = 0.0
                    for hid in HIP_SIGN:
                        if hid in bus.motors:
                            hip_torque = max(hip_torque, abs(bus.motors[hid].state.torque))
                    # 力矩已经顶住、倾角却没减小：停住补偿角，避免继续加角度造成晃动。
                    hip_sat = balance_active and hip_torque >= 0.85 * hip_tqe_now
                    lean_growing = abs(lean_deg) >= abs(prev_lean) - 0.3
                    if hip_sat and lean_growing and abs(d_hip) > hip_hold:
                        d_hip = math.copysign(hip_hold, d_hip)
                        if balance is not None:
                            balance.delta = d_hip
                        if not hip_frozen:
                            print(
                                f"髋力矩 {hip_torque:.2f} N·m 已顶住，倾角 {lean_deg:+.1f}° 未减小，补偿停在 {d_hip:+.1f}°",
                                flush=True,
                            )
                            hip_frozen = True
                    else:
                        hip_hold = abs(d_hip)
                        hip_frozen = False
                    prev_lean = lean_deg

                    lb_now = pad.lb_held()
                    lb_rise = lb_now and not lb_prev
                    lb_prev = lb_now
                    a_rise = a_edge
                    getup_cmd = None
                    roulade_cmd = None
                    # 起身与翻滚互斥：一个在跑时忽略另一个的触发。
                    if jump_u is None and not roulade.active and balance is not None and getup.ready:
                        if getup.active or lb_rise:
                            if not getup_stream:
                                set_getup_stream(True)
                                getup_stream = True
                            servo_now = (
                                head.read_yaw_roll()
                                if head is not None
                                else {"yaw": 0.0, "roll": 0.0}
                            )
                        else:
                            servo_now = (
                                {"yaw": float(head.fb.get("yaw", 0.0)), "roll": float(head.fb.get("roll", 0.0))}
                                if head is not None
                                else {"yaw": 0.0, "roll": 0.0}
                            )
                        getup_cmd = getup.update(
                            dt_real,
                            balance.gravity,
                            balance.gyro,
                            bus,
                            servo_now,
                            arm=lb_rise,
                        )
                    elif jump_u is None and not roulade.active and lb_rise and not getup.ready:
                        print(getup.status_line(), flush=True)
                    elif jump_u is None and not roulade.active and lb_rise and balance is None:
                        print("没有 IMU，起身策略不能跑。", flush=True)
                    if jump_u is None and not getup.active and (a_rise or roulade.active):
                        if a_rise and not roulade.ready:
                            print(roulade.status_line(), flush=True)
                        elif balance is None:
                            if a_rise:
                                print("没有 IMU，前左翻滚不能跑。", flush=True)
                        else:
                            if not getup_stream:
                                set_getup_stream(True)
                                getup_stream = True
                            servo_now = (
                                head.read_yaw_roll()
                                if head is not None
                                else {"yaw": 0.0, "roll": 0.0}
                            )
                            roulade_cmd = roulade.update(
                                dt_real,
                                balance.gravity,
                                balance.gyro,
                                bus,
                                servo_now,
                                arm=a_rise,
                            )
                    skill_cmd = getup_cmd if getup_cmd is not None else roulade_cmd
                    skill_active = getup.active or roulade.active
                    skill_servo = (
                        getup.servo_deg if getup_cmd is not None else roulade.servo_deg
                    )
                    skill_tqe = (
                        GetupPolicy.TORQUE_NM
                        if getup_cmd is not None
                        else (RouladePolicy.TORQUE_NM if roulade_cmd is not None else torque_nm)
                    )
                    if getup_stream and not skill_active:
                        set_getup_stream(False)
                        getup_stream = False
                    if wheel_link is not None:
                        # 只有倒地起身锁轮。前左翻滚保留手柄轮行，方便给前进速度。
                        if getup_cmd is not None:
                            if not getup_quiet:
                                wheel_link.set_quiet(True)
                                wheel_link.set_force_zero(True)
                                getup_quiet = True
                        elif getup_quiet and not getup.active:
                            wheel_link.set_quiet(True)
                            if jump_u is None:
                                wheel_link.set_force_zero(False)
                            getup_quiet = False
                            if head is not None:
                                head.return_to_drive()
                    # 翻滚刚结束：轮子本来就跟手柄，只把头收回默认位。
                    if roulade_was_active and not roulade.active and head is not None:
                        head.return_to_drive()
                    roulade_was_active = roulade.active

                    pose_cmd = stand_deg
                    lean_tgt: dict[int, float] = {}
                    lean_a = abs(roll_u)
                    if lean_a > 0.02:
                        pose_cmd = dict(stand_deg)
                        lean_tgt = lean_right_deg if roll_u >= 0.0 else lean_left_deg
                        for mid in ROLL_IDS:
                            if mid not in pose_cmd:
                                continue
                            base = stand_deg.get(mid, 0.0)
                            pose_cmd[mid] = base + (lean_tgt.get(mid, base) - base) * lean_a
                    diag.snap = (fwd_s, spd_left, spd_right)
                    # 速度模式 0x1C 不带力矩，1 号几乎不出力，6 号也跟不上摇杆。
                    # 用和腿一样的位置帧追一个沿摇杆方向前进的目标，力矩 3 N·m。
                    diag.mark("wheels")
                    missed: list[int] = []
                    if getup_cmd is not None:
                        wheel_spd = ((left_id, 0.0), (right_id, 0.0))
                    else:
                        wheel_spd = ((left_id, spd_left), (right_id, spd_right))
                    for wid, spd in wheel_spd:
                        motor = bus.motors.get(wid)
                        if motor is None:
                            continue
                        vel = float(spd) * wheel_sign(wid)
                        held, vlim = wheel_chase(motor, vel)
                        wheel_hold[wid] = held
                        try:
                            bus.command_pos_vel_tqe(motor, held, vlim, 3.0, reply=False)
                        except OSError:
                            missed.append(wid)
                    bus.pump()
                    diag.mark("pose")
                    if head is not None and skill_cmd is not None:
                        head.track_yaw_roll(skill_servo["yaw"], skill_servo["roll"])
                        neck_cmd = head.can_deg()
                    elif head is not None:
                        head.tick(dt_real)
                        neck_cmd = head.can_deg()
                    else:
                        neck_cmd = {
                            mid: float(start_deg.get(mid, stand_deg.get(mid, 0.0)))
                            for mid in neck_ids
                        }
                    if skill_cmd:
                        neck_cmd = dict(neck_cmd)
                        for mid in neck_ids:
                            if mid in skill_cmd:
                                neck_cmd[mid] = skill_cmd[mid]
                    leg_u = jump_u if jump_u is not None else height_u
                    lift_deg = {
                        mid: stand_deg[mid] + (extended_deg[mid] - stand_deg[mid]) * leg_u
                        for mid in lift_ids
                    }
                    # 侧倾时抬起侧的膝和髋 pitch 走向 yaml 里的伸直角，不再只动 roll。
                    if lean_tgt and jump_u is None:
                        for mid in lift_ids:
                            if mid not in lean_tgt:
                                continue
                            lift_deg[mid] = lift_deg[mid] + (lean_tgt[mid] - lift_deg[mid]) * lean_a
                    for hid, sign in HIP_SIGN.items():
                        if hid in lift_deg and skill_cmd is None:
                            lift_deg[hid] += sign * d_hip
                    if skill_cmd:
                        pose_cmd = dict(pose_cmd)
                        for mid, deg in skill_cmd.items():
                            if mid in pose_cmd or mid in pose_ids:
                                pose_cmd[mid] = deg
                            if mid in lift_deg:
                                lift_deg[mid] = deg
                    body_tqe = skill_tqe
                    # 12 号用 2 N·m 时这台电机不跟踪。起身仍给腿 2 N·m，脖子和头俯仰用平时能带动的力矩，
                    # 并且排在腿前面发，避免队列被腿的位置帧占满后 12 号收不到。
                    if skill_cmd and neck_ids:
                        bus.can.flush_rx(48)
                        neck_tqe = skill_tqe if getup_cmd is not None else torque_nm
                        neck_miss = pose.command_position(
                            bus,
                            neck_ids,
                            neck_cmd,
                            neck_tqe,
                            vel_limit=6.0,
                            strict=False,
                        )
                        if neck_miss:
                            bus.can.flush_rx(48)
                            neck_miss = pose.command_position(
                                bus,
                                neck_miss,
                                neck_cmd,
                                neck_tqe,
                                vel_limit=6.0,
                                strict=False,
                            )
                        sent_neck = [mid for mid in neck_ids if mid not in neck_miss]
                        now_neck = time.monotonic()
                        for mid in sent_neck:
                            pose_hold_cmd[mid] = float(neck_cmd[mid])
                            pose_hold_t[mid] = now_neck
                        missed += neck_miss
                    missed += send_held(pose_ids, pose_cmd, body_tqe, 6.0)
                    diag.mark("lift")
                    knee_ids = [mid for mid in lift_ids if mid not in HIP_SIGN]
                    hip_ids = [mid for mid in lift_ids if mid in HIP_SIGN]
                    if jump_u is not None:
                        knee_tqe = JUMP_TQE_NM
                        hip_cmd_tqe = JUMP_TQE_NM
                        lift_vel = JUMP_VEL_RAD_S
                    elif skill_cmd is not None:
                        knee_tqe = skill_tqe
                        hip_cmd_tqe = skill_tqe
                        lift_vel = 6.0
                    else:
                        knee_tqe = torque_nm
                        hip_cmd_tqe = (
                            hip_tqe_now if balance_active else torque_nm
                        )
                        lift_vel = 6.0
                    missed += send_held(knee_ids, lift_deg, knee_tqe, lift_vel)
                    missed += send_held(hip_ids, lift_deg, hip_cmd_tqe, lift_vel)
                    diag.mark("head")
                    diag.mark("neck")
                    if neck_ids and skill_cmd is None:
                        neck_vel = max(1.2, math.radians(head.rate) * 1.4) if head is not None else 2.0
                        missed += send_held(neck_ids, neck_cmd, torque_nm, neck_vel)
                    if missed:
                        diag.can_send_fail += len(missed)
                        if loop_t >= next_miss:
                            note(
                                f"本拍没发出的关节 {sorted(set(missed))} "
                                f"杆{fwd_s:+.2f} 轮指令 左{spd_left:+.2f} 右{spd_right:+.2f}"
                            )
                            next_miss = loop_t + 0.5

                    # 状态查询不占控制拍。回包由每拍的 pump 收走，循环不再干等。
                    diag.mark("status")
                    if loop_t >= next_status:
                        try:
                            bus.read_status(left_id)
                            bus.read_status(right_id)
                        except OSError:
                            missed.extend((left_id, right_id))
                        next_status = loop_t + 0.02
                    bus.pump()

                    lm = bus.motors[left_id]
                    rm = bus.motors[right_id]
                    fb_left = lm.state.velocity * wheel_sign(left_id)
                    fb_right = rm.state.velocity * wheel_sign(right_id)
                    tor_left = lm.state.torque * wheel_sign(left_id)
                    tor_right = rm.state.torque * wheel_sign(right_id)
                    hip_now = 0.0
                    for hid in HIP_SIGN:
                        if hid in bus.motors:
                            hip_now = max(hip_now, abs(bus.motors[hid].state.torque))
                    torque_space = max(args.hip_tqe, args.wheel_tqe, 0.2)
                    torque_ratio = max(abs(tor_left), abs(tor_right), hip_now) / torque_space
                    if led is not None:
                        led.set_torque_level(torque_ratio)
                    volts = bus.motors[WHEEL_LEFT].state.voltage
                    elapsed = loop_t - drive_t0
                    loop_ms = (time.monotonic() - loop_t) * 1000.0
                    if loop_t >= next_can:
                        can_now = can_counters()
                        next_can = loop_t + 0.2
                    diag.mark("log")
                    writer.writerow(
                        [
                            f"{elapsed:.3f}", f"{dt_real:.4f}", f"{loop_ms:.1f}",
                            f"{fwd_s:.3f}", f"{turn_s:.3f}", f"{spin_s:.3f}",
                            str(gear_now),
                            f"{height_s:.3f}", f"{height_u:.4f}", f"{height_cap:.4f}",
                            f"{spd_left:.3f}", f"{spd_right:.3f}",
                            f"{fb_left:.3f}", f"{fb_right:.3f}",
                            f"{tor_left:.4f}", f"{tor_right:.4f}",
                            f"{volts:.2f}", f"{battery_percent(volts):.1f}",
                            f"{lean_deg:.3f}", f"{d_hip:.3f}", "1" if balance_active else "0",
                            can_now["tx_packets"], can_now["rx_packets"],
                            can_now["tx_errors"], can_now["rx_errors"],
                            can_now["tx_dropped"], can_now["rx_dropped"],
                            diag.can_send_fail,
                        ]
                    )
                    if dt_real >= 0.04:
                        log_f.flush()

                    if loop_t >= next_print:
                        left_st = bus.motors[WHEEL_LEFT].state
                        volts = left_st.voltage
                        temp_c = left_st.temperature
                        volt_txt = (
                            f"电压 {volts:.1f} V 电量 {battery_text(volts)}"
                            if volts >= 5.0
                            else "电压 --"
                        )
                        temp_txt = f"温度 {temp_c:.1f}°C" if temp_c > 1.0 else "温度 --"
                        print(
                            f"t={elapsed:5.1f}s  杆 前{fwd_s:+.2f} 转{turn_s:+.2f} 自{spin_s:+.2f}  "
                            f"档{gear_names[gear_now]}  升降 {height_u:4.2f}/≤{height_cap:4.2f}  "
                            f"前倾 {lean_deg:+5.1f}° 补偿 {d_hip:+5.2f}° 侧倾 {roll_u:+4.2f} "
                            f"音量 {volume.percent():.0f}% 髋力矩 {hip_torque:4.2f}/{hip_tqe_now:.1f} "
                            f"{'髋力矩顶住' if hip_frozen else ''} "
                            f"颈令 {neck_cmd.get(NECK_PITCH_ID, 0.0):+5.1f}° "
                            f"颈测 {_meas_deg_txt(bus, NECK_PITCH_ID, loop_t)}° "
                            f"头 {neck_cmd.get(HEAD_PITCH_ID, 0.0):+5.1f}° "
                            f"张望{'开' if head is not None and head.active() else '关'} "
                            f"自平衡{'开' if balance_active else '关'}  "
                            f"轮指令 左{spd_left:+6.2f} 右{spd_right:+6.2f}  "
                            f"反馈 左{fb_left:+6.2f} 右{fb_right:+6.2f}  "
                            f"{volt_txt}  {temp_txt}  灯 {led.label}  "
                            f"力矩 左{yellow_nm(tor_left)} 右{yellow_nm(tor_right)}",
                            flush=True,
                        )
                        next_print = loop_t + 0.5

                    diag.mark("sleep")
                    spent = time.monotonic() - loop_t
                    if spent < period:
                        time.sleep(period - spent)
            finally:
                if getup_stream:
                    set_getup_stream(False)
                    getup_stream = False
                if wheel_link is not None:
                    wheel_link.set_drive(False)
                    wheel_link.set_force_zero(False)
                    wheel_link.clear_estop()
                log_f.flush()
                log_f.close()
                print(f"驾驶日志 {log_path}")
                if diag is not None:
                    diag.event("驾驶循环结束")
                    diag.close()
                    diag = None

            if head is not None:
                head.center_yaw(release_torque=False)
            # 轮子只停转、卸力，绝不切回位置模式。
            # 速度模式下编码器会累到上千度，再按卸力姿态去追位置就会空转好多圈。
            print("停车：轮电机速度归零并卸力，不发位置指令。", flush=True)
            for _ in range(6):
                for wid in WHEELS:
                    if wid in bus.motors:
                        send_speed(bus, bus.motors[wid], 0.0, 0.0)
                bus.collect(timeout=0.002)
                time.sleep(0.02)
            for wid in WHEELS:
                if wid in bus.motors:
                    bus.disable(wid)
            body_ids = [mid for mid in ids if mid not in WHEELS]

            unload_deg = pose.unload_target(cfg, body_ids)
            arrived = False
            keep_going = lambda: stop_hits < 2
            if unload_deg is not None:
                print("卸力：腿和脖子先到卸力姿态，确认到位后才卸力。轮子保持停止。", flush=True)
                try:
                    for mid in body_ids:
                        bus.set_mode(mid, MODE_POS_VEL_TQE)
                    time.sleep(0.05)
                    roll_ids = [mid for mid in ROLL_IDS if mid in body_ids and mid in unload_deg]
                    roll_now = pose.read_degrees(bus, roll_ids, retries=2, strict=False) if roll_ids else {}
                    roll_far = [
                        mid
                        for mid in roll_ids
                        if mid not in roll_now or abs(roll_now[mid] - unload_deg[mid]) > 2.0
                    ]
                    if roll_far:
                        peak = max(abs(roll_now.get(mid, unload_deg[mid]) - unload_deg[mid]) for mid in roll_ids)
                        print(
                            f"先收髋 roll {roll_far} 到卸力角（最大还差 {peak:.1f}°），再收腿。"
                            "一起收时 roll 会被腿压住，到不了位。",
                            flush=True,
                        )
                        pose.move_to_pose(
                            bus,
                            cfg,
                            roll_ids,
                            {mid: unload_deg[mid] for mid in roll_ids},
                            keep_going,
                            label="卸力髋 roll",
                            vel_limit=2.5,
                            duration_s=max(0.6, peak / 40.0),
                        )
                        pose.hold_until_reached(
                            bus,
                            roll_ids,
                            {mid: unload_deg[mid] for mid in roll_ids},
                            keep_going,
                            torque=abs(float(cfg.get("torque_nm", torque_nm))),
                            vel_limit=2.5,
                            tol_deg=2.0,
                            label="卸力髋 roll",
                        )
                    pose.move_to_pose(
                        bus,
                        cfg,
                        body_ids,
                        unload_deg,
                        keep_going,
                        label="卸力姿态",
                        vel_limit=2.0,
                    )
                except (RuntimeError, OSError) as exc:
                    print(f"过渡读数失败（{exc}），改为直接保持卸力目标角。", flush=True)
                arrived = pose.hold_until_reached(
                    bus,
                    body_ids,
                    unload_deg,
                    keep_going,
                    torque=abs(float(cfg.get("torque_nm", torque_nm))),
                    vel_limit=max(1.5, abs(float(cfg.get("vel_limit", 1.0)))),
                    tol_deg=2.0,
                    tol_by_id={7: 5.0},
                    stall_s=2.0,
                    label="卸力姿态",
                )
            else:
                print(
                    "还没有卸力姿态。可先摆好再: python3 pose_contrl/pose.py capture unload",
                    flush=True,
                )

            if unload_deg is not None and not arrived:
                print("已放弃等待卸力姿态，改为直接卸力。", flush=True)
            print("卸力：腿、脖子、头一起切停止模式。", flush=True)
            if head is not None:
                head.release()
            if mouth is not None:
                mouth.torque(False)
            left = confirm_all_released(bus, ids, WHEELS, lambda: stop_hits >= 2)
            released = not left
            if pad is not None and wheel_link is None:
                pad.close()
                pad = None
            if not running:
                return 0
            if head is not None:
                head = None
            if mouth is not None:
                mouth.release()
                mouth.torque(False)
            print(
                f"已卸力。长按手柄 Y {START_Y_HOLD_S:.0f} 秒再进入驾驶。Ctrl+C 退出程序。",
                flush=True,
            )
    finally:
        if wheel_link is not None:
            wheel_link.close()
            wheel_link = None
        if not released:
            try:
                left = confirm_all_released(bus, ids, WHEELS, lambda: stop_hits >= 2)
                released = not left
                if left:
                    print(f"退出时仍有关节未卸力: {left}", flush=True)
            except OSError as exc:
                print(f"卸力确认时总线异常: {exc}", flush=True)
        if imu is not None:
            imu.close()
        if led is not None:
            led.close()
        if head is not None:
            head.release()
        if mouth is not None:
            mouth.close()
        bus.close()


if __name__ == "__main__":
    raise SystemExit(main())
