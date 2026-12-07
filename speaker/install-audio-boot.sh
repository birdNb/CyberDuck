#!/bin/bash
# 安装音频开机启动，并排在驾驶服务前面。
# 按脚本真实目录写 unit，避免写死 cyberDuck / microDuckPro。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd -P)"
AUDIO_BOOT_SH="${DIR}/audio-boot.sh"
UNIT_DST="/etc/systemd/system/audio-boot.service"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

chmod 755 "${AUDIO_BOOT_SH}"
cat >"${UNIT_DST}" <<EOF
[Unit]
Description=cyberDuck audio (PipeWire for aidlux)
After=multi-user.target sound.target
Before=wheel-drive.service

[Service]
Type=oneshot
RemainAfterExit=yes
User=root
Group=root
ExecStart=${AUDIO_BOOT_SH}
TimeoutStartSec=90
StandardOutput=journal
StandardError=journal
SyslogIdentifier=audio-boot

[Install]
WantedBy=multi-user.target
EOF

if command -v loginctl >/dev/null 2>&1; then
  loginctl enable-linger aidlux || true
fi

systemctl daemon-reload
systemctl enable audio-boot.service
systemctl restart audio-boot.service
systemctl --no-pager --full status audio-boot.service || true
echo "OK: audio-boot.service 已安装。"
echo "  ExecStart=${AUDIO_BOOT_SH}"
echo "下次开机先拉 PipeWire，再起 wheel-drive。"
