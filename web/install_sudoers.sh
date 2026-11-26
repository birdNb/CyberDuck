#!/usr/bin/env bash
# 给 aidlux 配置免密 sudo，专用于驾驶舱激光 / 灯环 GPIO。
set -euo pipefail
TARGET="/etc/sudoers.d/microduck-web"
USER_NAME="${SUDO_USER:-aidlux}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -n "$0" "$@"
fi

cat >"$TARGET" <<EOF
# CyberDuck web 外设：激光 / 灯环 / GPIO
${USER_NAME} ALL=(root) NOPASSWD: /usr/bin/gpioset, /usr/bin/gpioget, /usr/bin/pkill, /usr/bin/kill, /usr/sbin/insmod, /sbin/insmod
${USER_NAME} ALL=(root) NOPASSWD: /usr/bin/python3 ${REPO}/LED_Ring/white_flow.py *
${USER_NAME} ALL=(root) NOPASSWD: /usr/bin/python3 ${REPO}/laser/laser_onoff.py *
${USER_NAME} ALL=(root) NOPASSWD: /bin/bash ${REPO}/laser/start.sh *
${USER_NAME} ALL=(root) NOPASSWD: /bin/bash ${REPO}/laser/release_fan.sh
${USER_NAME} ALL=(root) NOPASSWD: /sbin/insmod ${REPO}/LED_Ring/ws2812_tlmm.ko, /usr/sbin/insmod ${REPO}/LED_Ring/ws2812_tlmm.ko
EOF
chmod 440 "$TARGET"
visudo -cf "$TARGET"
echo "已写入 $TARGET"
sudo -n -u "$USER_NAME" sudo -n true && echo "免密 sudo 可用"
