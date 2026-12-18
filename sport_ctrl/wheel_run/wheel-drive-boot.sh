#!/bin/bash
# 每次启动都强制关闭再打开 PCAN，清掉 USB 侧残留缓冲。
# 程序起来后仍卸力，要长按 Y 才上力矩。
set -u
# 跟随脚本真实位置，cyberDuck 软链接和 microDuckPro 本体都能开机找到。
HERE="$(cd "$(dirname "$0")" && pwd -P)"
ROOT="$(cd "${HERE}/../.." && pwd -P)"
MOTOR="${ROOT}/motor"
IFACE="can0"
BIN="${ROOT}/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive"
LATERAL_RIGHT_CLIP="${ROOT}/sport_ctrl/pose_contrl/play_twin/csv_file/vy_n004_joints.csv"

# 同盘改目录名，保留历史。新旧目录同时存在时不覆盖任何日志。
legacy_logs="${HERE}/logs"
diagnostic_logs="${ROOT}/sport_ctrl/logs/diagnostics"
if [[ -d "${legacy_logs}" && ! -e "${diagnostic_logs}" ]]; then
  mkdir -p -- "${diagnostic_logs%/*}" &&
    mv -nT -- "${legacy_logs}" "${diagnostic_logs}" ||
    echo "未能迁移历史轮行日志：${legacy_logs}" >&2
fi
legacy_health="${diagnostic_logs%/*}/health.csv"
if [[ -f "${legacy_health}" ]]; then
  mkdir -p -- "${diagnostic_logs}" &&
    mv -nT -- "${legacy_health}" "${diagnostic_logs}/health_legacy.csv" ||
    echo "未能归档旧健康日志：${legacy_health}" >&2
fi

echo "强制重建 ${IFACE}（先 down 再 up）…"
ok=0
for _ in $(seq 1 30); do
  if "${MOTOR}/setup_can0.sh" "${IFACE}"; then
    ok=1
    break
  fi
  sleep 1
done

if [[ "${ok}" -ne 1 ]] || ! ip -details link show "${IFACE}" 2>/dev/null | grep -q "state UP"; then
  echo "can0 没起来，仍启动驾驶程序，关节上线后会自己重扫。" >&2
else
  echo "OK: ${IFACE} 已强制拉起"
fi

# 给 PCAN-USB / 电机一点时间消化缓冲，再扫总线、发指令。
echo "等待 2 秒再启动驾驶程序…"
sleep 2
exec "${BIN}" --config "${ROOT}/sport_ctrl/pose_contrl/pose_config.yaml" --wheel-hz 100 --body-hz 100 \
  --lateral-right-clip "${LATERAL_RIGHT_CLIP}" --can-log-id 9
