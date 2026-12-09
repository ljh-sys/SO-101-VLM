#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PIDFILE="/tmp/so101-vlm.pid"
LEGACY_PIDFILE="/tmp/robot_ljh.pid"
OLD_ROOT_PIDFILE="$ROOT/run.pid"
APP_LOGFILE="${SO101_LOG_FILE-/tmp/so101-vlm.log}"
UVICORN_LOGFILE="${APP_LOGFILE:-/tmp/so101-vlm.log}.uvicorn"

# 启动前预检：给出明确可操作提示，避免静默失败
if [[ ! -x "$ROOT/.venv/bin/python" ]]; then
  echo "[start] 错误：未找到 Python 虚拟环境 ($ROOT/.venv)，请先执行：./shell/setup.sh" >&2
  exit 1
fi
if [[ ! -f "$ROOT/frontend/dist/index.html" ]]; then
  echo "[start] 错误：未找到前端构建产物 ($ROOT/frontend/dist/index.html)，请先执行：./shell/setup.sh" >&2
  exit 1
fi
if [[ ! -f "$ROOT/.env" ]]; then
  echo "[start] 错误：未找到 $ROOT/.env，请先执行 ./shell/setup.sh 或复制 .env.example 为 .env 并填写 SO101_DATABASE_URL" >&2
  exit 1
fi
if grep -Eq '^SO101_DATABASE_URL=.*(<password>|<db-host>)' "$ROOT/.env" || ! grep -Eq '^SO101_DATABASE_URL=postgres' "$ROOT/.env"; then
  echo "[start] 错误：$ROOT/.env 中的 SO101_DATABASE_URL 尚未填写真实的 PostgreSQL 连接串" >&2
  exit 1
fi

# 彻底清理现有后台进程及遗留相机采集进程
pkill -9 -f "uvicorn (main|so101.main):app" 2>/dev/null || true
pkill -f "gst-launch-1.0.*v4l2src" 2>/dev/null || true
rm -f "$PIDFILE" "$LEGACY_PIDFILE" "$OLD_ROOT_PIDFILE"
sleep 0.5

cd "$ROOT/backend"
read -r APP_HOST APP_PORT APP_LOG_LEVEL < <(
  PYTHONPATH="$ROOT/backend/src" "$ROOT/.venv/bin/python" -c \
    "from so101.core.app_config import get_app_config; c = get_app_config().app; print(c.host, c.port, c.log_level)" \
    2>/dev/null || echo "0.0.0.0 8000 info"
)
# 应用日志由 RotatingFileHandler 追加与轮转，Uvicorn 启动及访问日志独立写入 .uvicorn 文件
setsid "$ROOT/.venv/bin/python" -m uvicorn so101.main:app --app-dir "$ROOT/backend/src" --host "$APP_HOST" --port "$APP_PORT" --log-level "$APP_LOG_LEVEL" > "$UVICORN_LOGFILE" 2>&1 &
echo $! > "$PIDFILE"
echo "started pid=$(cat "$PIDFILE") on ${APP_HOST}:${APP_PORT} (app log: ${APP_LOGFILE:-disabled}, uvicorn: ${UVICORN_LOGFILE})"
