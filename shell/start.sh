#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PIDFILE="/tmp/robot_ljh.pid"
OLD_ROOT_PIDFILE="$ROOT/run.pid"

# 彻底清理现有后台进程及遗留相机采集进程
pkill -9 -f "uvicorn (main|so101.main):app" 2>/dev/null || true
pkill -f "gst-launch-1.0.*v4l2src" 2>/dev/null || true
rm -f "$PIDFILE" "$OLD_ROOT_PIDFILE"
sleep 0.5

cd "$ROOT/backend"
read -r APP_HOST APP_PORT APP_LOG_LEVEL < <(
  PYTHONPATH="$ROOT/backend/src" "$ROOT/.venv/bin/python" -c \
    "from so101.core.app_config import get_app_config; c = get_app_config().app; print(c.host, c.port, c.log_level)" \
    2>/dev/null || echo "0.0.0.0 8000 info"
)
setsid "$ROOT/.venv/bin/python" -m uvicorn so101.main:app --app-dir "$ROOT/backend/src" --host "$APP_HOST" --port "$APP_PORT" --log-level "$APP_LOG_LEVEL" > /tmp/robot_ljh.log 2>&1 &
echo $! > "$PIDFILE"
echo "started pid=$(cat "$PIDFILE") on ${APP_HOST}:${APP_PORT}"
