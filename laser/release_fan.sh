#!/usr/bin/env bash
# 释放内核 gpio-fan，避免占用 GPIO_106（激光脚）
set -euo pipefail
NAME='soc@0:gpio-fan'
if [[ -e "/sys/bus/platform/drivers/gpio-fan/${NAME}" ]]; then
  echo "${NAME}" > /sys/bus/platform/drivers/gpio-fan/unbind
fi
