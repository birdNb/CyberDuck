#!/usr/bin/env bash
# 激光灯正弦软 PWM：GPIO_106（原风扇脚），亮度 0..100，默认周期 3 s
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"
BIN="$DIR/laser_sine_pwm"
CHIP="${1:-/dev/gpiochip4}"
LINE="${2:-106}"
PERIOD_S="${3:-3}"
PWM_HZ="${4:-200}"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

# 释放内核 gpio-fan，避免占用 GPIO_106
if [[ -e /sys/bus/platform/drivers/gpio-fan/soc@0:gpio-fan ]]; then
  echo 'soc@0:gpio-fan' > /sys/bus/platform/drivers/gpio-fan/unbind
fi

pkill -x laser_sine_pwm 2>/dev/null || true
gcc -O2 -o "$BIN" "$DIR/laser_sine_pwm.c" -lm
exec "$BIN" "$CHIP" "$LINE" "$PERIOD_S" "$PWM_HZ"
