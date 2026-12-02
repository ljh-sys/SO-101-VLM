#!/usr/bin/env bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PIDFILE="/tmp/so101-vlm.pid"
LEGACY_PIDFILE="/tmp/robot_ljh.pid"
OLD_ROOT_PIDFILE="$ROOT/run.pid"

STOPPED=false

for f in "$PIDFILE" "$LEGACY_PIDFILE" "$OLD_ROOT_PIDFILE"; do
  if [ -f "$f" ]; then
    PID="$(cat "$f" 2>/dev/null || true)"
    if [ -n "$PID" ]; then
      kill -9 "$PID" 2>/dev/null || true
      STOPPED=true
    fi
    rm -f "$f"
  fi
done

pkill -9 -f "uvicorn (main|so101.main):app" 2>/dev/null && STOPPED=true || true

if [ "$STOPPED" = true ]; then
  echo "服务已停止"
else
  echo "服务未在运行"
fi
