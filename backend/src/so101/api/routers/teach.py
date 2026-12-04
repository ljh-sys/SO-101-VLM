"""示教与回放路由。"""
from __future__ import annotations

from typing import Any

from fastapi import APIRouter

from so101.api.schemas.teach import AddActionRequest, PlayRequest, UpdateActionRequest
from so101.services.teach_service import TeachService


def create_router(service: TeachService) -> APIRouter:
    router = APIRouter(prefix="/api/teach", tags=["teach"])

    @router.get("")
    def list_actions() -> dict[str, Any]:
        return service.list_actions()

    @router.post("")
    def add_action(req: AddActionRequest) -> dict[str, Any]:
        return service.add_action(req.name, is_home=req.is_home)

    @router.put("/{action_id}")
    def update_action(action_id: str, req: UpdateActionRequest) -> dict[str, Any]:
        return service.update_action(action_id, req.name, req.positions)

    @router.delete("/{action_id}")
    def delete_action(action_id: str) -> dict[str, Any]:
        return service.delete_action(action_id)

    @router.post("/{action_id}/capture")
    def capture_into(action_id: str) -> dict[str, Any]:
        return service.capture_into(action_id)

    @router.post("/{action_id}/goto")
    def goto(action_id: str) -> dict[str, Any]:
        return service.goto(action_id)

    @router.post("/play")
    def play(req: PlayRequest) -> dict[str, Any]:
        return service.play(req.interval_ms, req.loops)

    @router.post("/stop")
    def stop() -> dict[str, Any]:
        return service.stop()

    @router.get("/play/status")
    def play_status() -> dict[str, Any]:
        return service.play_status()

    return router
