#!/bin/bash
# 安装音频开机启动，并排在驾驶服务前面。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"
AUDIO_BOOT_SH="${DIR}/audio-boot.sh"
UNIT_SRC="${DIR}/audio-boot.service"
UNIT_DST="/etc/systemd/system/audio-boot.service"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

chmod 755 "${AUDIO_BOOT_SH}"
sed -e "s|@AUDIO_BOOT_SH@|${AUDIO_BOOT_SH}|g" "${UNIT_SRC}" >"${UNIT_DST}"

if command -v loginctl >/dev/null 2>&1; then
  loginctl enable-linger aidlux || true
fi

systemctl daemon-reload
systemctl enable audio-boot.service
systemctl start audio-boot.service
systemctl --no-pager --full status audio-boot.service || true
echo "OK: audio-boot.service 已安装。"
echo "  ExecStart=${AUDIO_BOOT_SH}"
echo "下次开机先拉 PipeWire，再起 wheel-drive。"
