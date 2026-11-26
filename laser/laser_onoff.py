#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""激光灯简单开关：GPIO_106 全亮(100%) / 关闭。

用法：
  sudo python3 laser_onoff.py on
  sudo python3 laser_onoff.py off
  sudo python3 laser_onoff.py hold-on   # 前台占住 GPIO 直到收到信号
"""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time

CHIP = "4"
LINE = "106"
FAN_UNBIND = "/sys/bus/platform/drivers/gpio-fan/unbind"
FAN_NAME = "soc@0:gpio-fan"


def ensure_root() -> None:
    if os.geteuid() == 0:
        return
    os.execvp("sudo", ["sudo", "-n", "-E", sys.executable, os.path.abspath(__file__), *sys.argv[1:]])


def release_fan() -> None:
    path = "/sys/bus/platform/drivers/gpio-fan/" + FAN_NAME
    if not os.path.exists(path):
        return
    try:
        with open(FAN_UNBIND, "w", encoding="utf-8") as fh:
            fh.write(FAN_NAME)
    except OSError:
        pass


def stop_holders() -> None:
    for name in ("laser_sine_pwm", "gpioset"):
        subprocess.run(
            ["pkill", "-x", name],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    # 只杀掉占着本脚的 gpioset；上面 pkill 偏粗，再补一次精确匹配
    try:
        out = subprocess.check_output(["pgrep", "-af", "gpioset"], text=True)
    except subprocess.CalledProcessError:
        return
    for line in out.splitlines():
        if f"{CHIP} {LINE}=" in line or f"gpiochip{CHIP} {LINE}=" in line or f"{LINE}=1" in line or f"{LINE}=0" in line:
            try:
                pid = int(line.split(None, 1)[0])
                if pid != os.getpid():
                    os.kill(pid, signal.SIGTERM)
            except (ValueError, ProcessLookupError, PermissionError):
                pass


def set_level(value: int) -> None:
    release_fan()
    stop_holders()
    time.sleep(0.05)
    # -m signal：占住管脚直到进程收到信号退出
    cmd = ["gpioset", "-m", "signal", CHIP, f"{LINE}={int(bool(value))}"]
    if value:
        # 前台 hold，由调用方管理生命周期
        os.execvp(cmd[0], cmd)
    # off：瞬时拉低后退出；用 time 模式保持片刻再退出也可
    subprocess.run(
        ["gpioset", "-m", "time", "-s", "0.05", CHIP, f"{LINE}=0"],
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="激光灯 GPIO 开关")
    parser.add_argument("action", choices=("on", "off", "hold-on"))
    args = parser.parse_args()
    ensure_root()
    release_fan()
    if args.action in ("on", "hold-on"):
        stop_holders()
        time.sleep(0.02)
        os.execvp("gpioset", ["gpioset", "-m", "signal", CHIP, f"{LINE}=1"])
    stop_holders()
    time.sleep(0.02)
    subprocess.run(
        ["gpioset", "-m", "time", "-s", "0.05", CHIP, f"{LINE}=0"],
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
