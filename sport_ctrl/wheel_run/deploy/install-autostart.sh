#!/bin/bash
# 安装轮行驾驶开机自启。已有手动运行的进程时不重复拉起。
# 安装时按实际目录写入 unit，避免硬编码旧路径导致开机找不到脚本。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"
COMMON="$(cd "${DIR}/../../.." && pwd)"
BOOT_SH="${DIR}/wheel-drive-boot.sh"
UNIT_SRC="${DIR}/wheel-drive.service"
UNIT_DST="/etc/systemd/system/wheel-drive.service"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

if [[ ! -f "${BOOT_SH}" ]]; then
  echo "[error] 找不到启动脚本: ${BOOT_SH}" >&2
  exit 1
fi
if [[ ! -x "${COMMON}/build/hardware/control/cyberduck-v2/cpp/wheel_drive" ]]; then
  echo "[warn] 尚未编译 wheel_drive，开机服务装上后仍会失败，请先编译。" >&2
fi

# 先装音频：开机没登录时 PipeWire 不会自己起来。
AUDIO_INSTALL="$(cd "${DIR}/../../../apps/speaker" && pwd)/install-audio-boot.sh"
if [[ -x "${AUDIO_INSTALL}" ]]; then
  "${AUDIO_INSTALL}"
elif [[ -f "${AUDIO_INSTALL}" ]]; then
  bash "${AUDIO_INSTALL}"
fi

chmod 755 "${BOOT_SH}"
sed \
  -e "s|@BOOT_SH@|${BOOT_SH}|g" \
  -e "s|@COMMON@|${COMMON}|g" \
  "${UNIT_SRC}" >"${UNIT_DST}"

systemctl daemon-reload
systemctl enable wheel-drive.service

if pgrep -f 'wheel_drive(\.py)?$' >/dev/null 2>&1 || pgrep -f '/cpp/wheel_drive' >/dev/null 2>&1; then
  echo "已有手动运行的驾驶程序，这次只设置开机自启，不重复拉起。"
else
  systemctl restart wheel-drive.service
fi

systemctl --no-pager --full status wheel-drive.service || true
echo ""
echo "已写入: ${UNIT_DST}"
echo "  ExecStart=${BOOT_SH}"
echo "  WorkingDirectory=${COMMON}"
echo "下次开机自动运行。起来后仍是卸力，长按 Y 才上力矩。"
echo "排查: journalctl -u wheel-drive -b --no-pager"
