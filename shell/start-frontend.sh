#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

# 清理占用 5173 端口的旧 Vite 进程，支持一键重启
pkill -9 -f "$ROOT/frontend/node_modules/.bin/vite" 2>/dev/null || true
fuser -k 5173/tcp 2>/dev/null || true
sleep 0.3

export PATH="$ROOT/.toolchain/node-v24.22.3-linux-x64/bin:$PATH"
cd "$ROOT/frontend"
exec npm run dev
