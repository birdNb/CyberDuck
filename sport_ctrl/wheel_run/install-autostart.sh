#!/bin/bash
# 安装轮行驾驶开机自启。已有手动运行的进程时不重复拉起。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd -P)"
ROOT="$(cd "${DIR}/../.." && pwd -P)"
UNIT_DST="/etc/systemd/system/wheel-drive.service"

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -E "$0" "$@"
fi

# 先装音频：开机没登录时 PipeWire 不会自己起来。音频失败不阻断轮行。
AUDIO_INSTALL="${ROOT}/speaker/install-audio-boot.sh"
if [[ -x "${AUDIO_INSTALL}" ]]; then
  "${AUDIO_INSTALL}" || echo "警告：音频开机服务安装失败，继续装轮行。" >&2
elif [[ -f "${AUDIO_INSTALL}" ]]; then
  bash "${AUDIO_INSTALL}" || echo "警告：音频开机服务安装失败，继续装轮行。" >&2
fi

chmod 755 "${DIR}/wheel-drive-boot.sh"
chmod 755 "${ROOT}/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive" || true
# 单元里的仓库路径按本次安装的真实目录写，避免软链接名和旧仓库名对不上。
sed -e "s|/home/aidlux/cyberDuck|${ROOT}|g" -e "s|/home/aidlux/microDuckPro|${ROOT}|g" \
  "${DIR}/wheel-drive.service" >"${UNIT_DST}"
chmod 644 "${UNIT_DST}"
systemctl daemon-reload
systemctl enable wheel-drive.service

if systemctl is-active --quiet wheel-drive.service; then
  echo "轮行服务正在运行；执行 sudo systemctl restart wheel-drive.service 应用新配置。"
elif pgrep -f 'wheel_run/(wheel_drive\.py|cpp/wheel_drive)|/wheel_drive --' >/dev/null 2>&1; then
  echo "已有手动运行的驾驶程序，这次只设置开机自启，不重复拉起。"
else
  systemctl start wheel-drive.service
fi

systemctl --no-pager --full status wheel-drive.service || true
echo "下次开机自动运行 wheel_drive。起来后仍是卸力，长按 Y 才上力矩。"
echo "激光默认关闭；按住北通左手下方指键 M1（WHEEL_LASER_BTN，默认 js15）开启。"
