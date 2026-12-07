#!/usr/bin/env bash
# 安装灯环 5V 供电和开机灯效。路径按脚本所在目录写入。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd -P)"
UNIT_5V_DST="/etc/systemd/system/led-5v.service"
UNIT_DST="/etc/systemd/system/led-boot.service"
# 板上已有 a1mini-5v-enable 拉高 gpiochip4 39。再装一份会抢同一根线。
POWER_UNIT="led-5v.service"
if systemctl cat a1mini-5v-enable.service >/dev/null 2>&1; then
  POWER_UNIT="a1mini-5v-enable.service"
fi

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

if [[ "${POWER_UNIT}" == "led-5v.service" ]]; then
  install -m 644 "${DIR}/led-5v.service" "${UNIT_5V_DST}"
  systemctl enable led-5v.service
  systemctl restart led-5v.service
else
  systemctl disable --now led-5v.service >/dev/null 2>&1 || true
  systemctl reset-failed a1mini-5v-enable.service >/dev/null 2>&1 || true
  systemctl enable a1mini-5v-enable.service
  systemctl restart a1mini-5v-enable.service
fi

cat >"${UNIT_DST}" <<EOF
[Unit]
Description=cyberDuck LED ring (PIN_22 comet)
After=multi-user.target ${POWER_UNIT}
Wants=${POWER_UNIT}

[Service]
Type=simple
User=root
Group=root
WorkingDirectory=${DIR}
Environment=PYTHONUNBUFFERED=1

ExecStartPre=/bin/sh -c "lsmod | grep -q '^ws2812_tlmm ' || insmod ${DIR}/ws2812_tlmm.ko"
ExecStart=/usr/bin/python3 -u ${DIR}/white_flow.py --effect comet --chip 4 --line 57 --no-sudo
Restart=on-failure
RestartSec=1
KillMode=mixed
TimeoutStopSec=3
StandardOutput=journal
StandardError=journal
SyslogIdentifier=led-boot

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable "${POWER_UNIT}" led-boot.service
systemctl restart "${POWER_UNIT}"
systemctl restart led-boot.service
systemctl --no-pager --full status "${POWER_UNIT}" led-boot.service || true
echo "OK: ${POWER_UNIT} 与 led-boot.service 已安装并启动"
echo "  灯环目录=${DIR}"
echo "下次开机先由 ${POWER_UNIT} 拉高灯环 5V，再点亮 PIN_22 彗星流水灯。"
echo "轮行伴随程序起来后会接管灯环，手柄 X 仍可切换灯效。"
