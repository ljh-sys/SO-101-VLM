"""ASGI 入口：uvicorn so101.main:app。"""
from so101.api.app import create_app

app = create_app()
