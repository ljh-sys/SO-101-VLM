#!/usr/bin/env bash
# 自动备份云端 PostgreSQL 到对象存储 OSS（支持 cron 定时运行，默认保留最近 14 份备份）
# 示例 crontab（每天凌晨 03:30 备份，请替换为实际部署目录）：
#   30 3 * * * /opt/so101-vlm/shell/backup_pg_to_oss.sh >> /tmp/so101-backup.log 2>&1
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
KEEP_DAYS="${SO101_BACKUP_KEEP_COUNT:-14}"
STAMP="$(date +%Y%m%d_%H%M%S)"
TMP_FILE="/tmp/so101_vlm_pg_${STAMP}.sql.gz"
trap 'rm -f "$TMP_FILE"' EXIT

if [[ ! -f "$ROOT/.env" ]]; then
  echo "[backup] 错误：未找到 $ROOT/.env" >&2
  exit 1
fi

# 读取 SO101_DATABASE_URL
DB_URL="$(
  PYTHONPATH="$ROOT/backend/src" "$ROOT/.venv/bin/python" -c \
    "from so101.core.app_config import get_app_config; print(get_app_config().database.url)"
)"
if [[ -z "$DB_URL" ]]; then
  echo "[backup] 错误：未配置 SO101_DATABASE_URL" >&2
  exit 1
fi

if ! command -v pg_dump >/dev/null 2>&1; then
  echo "[backup] 错误：未安装 pg_dump（可执行 sudo apt install postgresql-client）" >&2
  exit 1
fi

echo "[backup] 开始导出 PostgreSQL..."
pg_dump "$DB_URL" --no-owner --no-privileges | gzip -9 > "$TMP_FILE"
SIZE_KB="$(du -k "$TMP_FILE" | cut -f1)"
echo "[backup] 导出完成：${TMP_FILE} (${SIZE_KB} KB)"

PYTHONPATH="$ROOT/backend/src" "$ROOT/.venv/bin/python" - "$TMP_FILE" "$STAMP" "$KEEP_DAYS" <<'PY'
import sys
from pathlib import Path
from so101.storage import get_object_storage

tmp_file = Path(sys.argv[1])
stamp = sys.argv[2]
keep_count = max(1, int(sys.argv[3]))

cli = get_object_storage()
if cli is None:
    raise SystemExit("[backup] 错误：云端对象存储未配置")

rel_key = f"backups/pg/so101_vlm_{stamp}.sql.gz"
cli.put_file(rel_key, tmp_file, content_type="application/gzip")
print(f"[backup] 已上传至 oss://{cli.bucket}/{rel_key}")

objs = sorted(cli.list_objects("backups/pg"), key=lambda x: str(x["rel_path"]))
if len(objs) > keep_count:
    to_remove = [str(o["rel_path"]) for o in objs[:-keep_count]]
    cli.delete_keys(to_remove)
    print(f"[backup] 已清理 {len(to_remove)} 份过期备份，保留最新 {keep_count} 份")
PY
