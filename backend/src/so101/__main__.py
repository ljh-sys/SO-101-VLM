"""以 python -m so101 启动服务。"""
from __future__ import annotations

import uvicorn


def main() -> None:
    uvicorn.run("so101.main:app", host="0.0.0.0", port=8000)


if __name__ == "__main__":
    main()
