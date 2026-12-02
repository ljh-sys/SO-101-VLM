#!/usr/bin/env bash
# SO-101-VLM 一键初始化脚本：创建 Python 虚拟环境、安装依赖、构建前端、生成 .env 与随机主密钥
#
# 用法：
#   ./shell/setup.sh                 # 标准安装（轻量快速，含完整控制台/VLM/数采/云存储）
#   ./shell/setup.sh --with-policy   # 额外安装本地 ACT 策略推理依赖（torch / torchvision / safetensors）
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WITH_POLICY=false

for arg in "$@"; do
  case "$arg" in
    --with-policy)
      WITH_POLICY=true
      ;;
    -h|--help)
      sed -n '2,8p' "$0"
      exit 0
      ;;
    *)
      echo "[setup] 未知参数: $arg（支持 --with-policy）" >&2
      exit 1
      ;;
  esac
done

# 1. 选择 Python 3.12+
PYTHON_BIN=""
for candidate in python3.12 python3; do
  if command -v "$candidate" >/dev/null 2>&1; then
    if "$candidate" -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 12) else 1)' 2>/dev/null; then
      PYTHON_BIN="$candidate"
      break
    fi
  fi
done
if [[ -z "$PYTHON_BIN" ]]; then
  echo "[setup] 错误：需要 Python 3.12 及以上版本，请先安装 python3.12。" >&2
  exit 1
fi

# 2. 创建虚拟环境并安装后端依赖
if [[ ! -x "$ROOT/.venv/bin/python" ]]; then
  echo "[setup] 正在创建 Python 虚拟环境 ($PYTHON_BIN)..."
  "$PYTHON_BIN" -m venv "$ROOT/.venv"
fi

echo "[setup] 正在安装后端依赖..."
"$ROOT/.venv/bin/python" -m pip install --upgrade pip >/dev/null
if [[ "$WITH_POLICY" == true ]]; then
  "$ROOT/.venv/bin/python" -m pip install -e "$ROOT/backend[policy]"
else
  "$ROOT/.venv/bin/python" -m pip install -e "$ROOT/backend"
fi

# 3. 构建前端静态产物
if ! command -v npm >/dev/null 2>&1; then
  echo "[setup] 错误：未检测到 npm（建议 Node.js 20+ / 24），请先安装 Node.js 后重试。" >&2
  exit 1
fi

echo "[setup] 正在安装前端依赖并构建 frontend/dist..."
if [[ -f "$ROOT/frontend/package-lock.json" ]]; then
  npm --prefix "$ROOT/frontend" ci
else
  npm --prefix "$ROOT/frontend" install
fi
npm --prefix "$ROOT/frontend" run build

# 4. 生成 .env 并自动写入固定随机 SO101_AUTH_SECRET
ENV_FILE="$ROOT/.env"
if [[ ! -f "$ENV_FILE" ]]; then
  cp "$ROOT/.env.example" "$ENV_FILE"
  echo "[setup] 已从 .env.example 生成 $ENV_FILE"
fi

"$ROOT/.venv/bin/python" - "$ENV_FILE" <<'PY'
import re
import secrets
import sys
from pathlib import Path

env_path = Path(sys.argv[1])
text = env_path.read_text(encoding="utf-8")
m = re.search(r"^SO101_AUTH_SECRET=(.*)$", text, flags=re.MULTILINE)
val = m.group(1).strip().strip("\"'") if m else ""
if len(val) < 16 or val.lower().startswith("change-me"):
    new_secret = secrets.token_hex(32)
    if m:
        text = re.sub(
            r"^SO101_AUTH_SECRET=.*$",
            f"SO101_AUTH_SECRET={new_secret}",
            text,
            count=1,
            flags=re.MULTILINE,
        )
    else:
        if text and not text.endswith("\n"):
            text += "\n"
        text += f"SO101_AUTH_SECRET={new_secret}\n"
    env_path.write_text(text, encoding="utf-8")
    print("[setup] 已为 .env 自动生成固定的 64 位随机 SO101_AUTH_SECRET")
PY

echo ""
echo "======================================================================"
echo "[setup] 初始化完成！"
if grep -Eq '^SO101_DATABASE_URL=.*(<password>|<db-host>)' "$ENV_FILE" || ! grep -Eq '^SO101_DATABASE_URL=postgres' "$ENV_FILE"; then
  echo "下一步："
  echo "  1) 若尚无 PostgreSQL 16，可先一键起库（自动执行 deploy/sql/init_pg16.sql）："
  echo "       POSTGRES_PASSWORD=你的强密码 docker compose -f deploy/docker-compose.postgres.yml up -d"
  echo "  2) 编辑 $ENV_FILE，填写真实的 SO101_DATABASE_URL 连接串"
  echo "  3) 执行 ./shell/start.sh 启动服务，浏览器访问 http://127.0.0.1:8000 注册账号即可使用"
else
  echo "检测到 .env 已配置 SO101_DATABASE_URL，可直接执行："
  echo "  ./shell/start.sh"
fi
echo "======================================================================"
