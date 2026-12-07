#!/bin/bash
# 以板端行为为准：每次启动强制 down/up PCAN，清 USB 侧残留缓冲。
# 程序起来后仍卸力，要长按 Y 才上力矩。
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
COMMON="$(cd "${HERE}/../../.." && pwd)"

ROBOT="${CYBERDUCK_ROBOT:-cyberduck-v2}"
if [[ -n "${CYBERDUCK_PROFILE:-}" ]]; then
  PROFILE="${CYBERDUCK_PROFILE}"
elif [[ -d "${COMMON}/cyberduck-v2/config" ]]; then
  PROFILE="${COMMON}/cyberduck-v2"
elif [[ -d "${COMMON}/../cyberduck-v2/config" ]]; then
  PROFILE="$(cd "${COMMON}/../cyberduck-v2" && pwd)"
else
  PROFILE="${COMMON}/../${ROBOT}"
fi

export CYBERDUCK_ROBOT="${ROBOT}"
export CYBERDUCK_PROFILE="${PROFILE}"
export CYBERDUCK_COMMON="${COMMON}"

MOTOR="${COMMON}/drivers/motor"
IFACE="can0"

# 强制重建 can0（与板端 wheel-drive-boot.sh 一致）。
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

# 给电机一点时间再扫。
sleep 2
exec "${COMMON}/build/hardware/control/cyberduck-v2/cpp/wheel_drive" \
  --config "${PROFILE}/config/pose_config.yaml" --wheel-hz 50 --body-hz 50
