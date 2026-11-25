#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if ss -ltn 2>/dev/null | grep -q ':5173 '; then
  echo "端口 5173 已被占用,请先停止占用进程或直接访问 http://192.168.159.100:5173/"
  exit 0
fi
export PATH="$ROOT/.toolchain/node-v24.22.3-linux-x64/bin:$PATH"
cd "$ROOT/frontend"
exec npm run dev
