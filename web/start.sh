#!/usr/bin/env bash
# Web 控制端：./start.sh 打开，./start.sh stop 关闭
# 注意：板子上 80/8080/38080 已被 Aid/nginx/filebrowser 占用，默认用 8090。
set -euo pipefail
cd "$(dirname "$0")"

export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export GST_INSTALL_PLUGINS_HELPER="${GST_INSTALL_PLUGINS_HELPER:-/bin/true}"
export PYTHONUNBUFFERED=1

PID_FILE="/tmp/microduck-web.pid"
LOG_FILE="$(pwd)/web.log"
PORT="${PORT:-8090}"
WIDTH="${WIDTH:-1280}"
HEIGHT="${HEIGHT:-960}"
FPS="${FPS:-15}"

usage() {
  cat <<EOF
用法: $(basename "$0") [start|stop|restart|status]

  start     后台启动 Web 驾驶舱（默认端口 ${PORT}）
  stop      关闭
  restart   重启
  status    查看是否在运行

浏览器请打开: http://<板子IP>:${PORT}/
不要只打开裸 IP（那是 Aid / 文件管理，不是驾驶舱）。
EOF
}

stream_pid() {
  if [[ -f "$PID_FILE" ]]; then
    cat "$PID_FILE"
  fi
}

is_running() {
  local pid
  pid="$(stream_pid)"
  [[ -n "${pid:-}" ]] && kill -0 "$pid" 2>/dev/null
}

port_owned_by_us() {
  local pid
  pid="$(stream_pid)"
  [[ -n "${pid:-}" ]] || return 1
  ss -tlnp 2>/dev/null | grep -E ":${PORT}\\b" | grep -q "pid=${pid},"
}

print_urls() {
  echo "  本机:   http://127.0.0.1:${PORT}/"
  hostname -I 2>/dev/null | tr ' ' '\n' | awk 'NF && $0 !~ /^127\./ {print "  局域网: http://"$1":'"${PORT}"'/"}'
}

cmd_start() {
  if is_running && port_owned_by_us; then
    echo "Web 驾驶舱已在运行 (pid $(stream_pid))  端口 ${PORT}"
    print_urls
    return 0
  fi
  if is_running; then
    echo "发现旧进程未正确监听，正在重启…"
    cmd_stop
  fi
  if ss -tlnH "sport = :${PORT}" 2>/dev/null | grep -q .; then
    echo "端口 ${PORT} 已被占用，请换 PORT=xxxx ./start.sh" >&2
    ss -tlnp "sport = :${PORT}" 2>/dev/null || true
    return 1
  fi
  rm -f "$PID_FILE"
  : >"$LOG_FILE"
  nohup python3 -u server.py --port "$PORT" --width "$WIDTH" --height "$HEIGHT" --fps "$FPS" >>"$LOG_FILE" 2>&1 &
  echo $! >"$PID_FILE"
  for _ in $(seq 1 40); do
    if is_running && port_owned_by_us; then
      echo "已启动 CyberDuck 驾驶舱 (pid $(stream_pid))"
      print_urls
      echo "手机浏览器务必打开带端口的地址（不要只开裸 IP）。"
      echo "关闭: $(pwd)/start.sh stop"
      return 0
    fi
    sleep 0.25
  done
  echo "启动失败，见 $LOG_FILE" >&2
  tail -n 40 "$LOG_FILE" || true
  cmd_stop || true
  return 1
}

cmd_stop() {
  local pid
  pid="$(stream_pid)"
  if [[ -n "${pid:-}" ]]; then
    kill "$pid" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.15
    done
    kill -9 "$pid" 2>/dev/null || true
  fi
  pkill -f '[p]ython3 -u server.py --port' 2>/dev/null || true
  rm -f "$PID_FILE"
  echo "已关闭 Web 驾驶舱"
}

cmd_status() {
  if is_running && port_owned_by_us; then
    echo "运行中 (pid $(stream_pid))  端口 ${PORT}"
    print_urls
  elif is_running; then
    echo "进程在，但未占用端口 ${PORT}（异常）"
    return 1
  else
    echo "未运行"
    return 1
  fi
}

case "${1:-start}" in
  start) cmd_start ;;
  stop) cmd_stop ;;
  restart) cmd_stop; cmd_start ;;
  status) cmd_status ;;
  -h|--help|help) usage ;;
  *)
    usage
    exit 1
    ;;
esac
