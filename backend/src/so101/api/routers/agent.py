"""智能体与预设运动路由。"""
from __future__ import annotations

from typing import Any

from fastapi import APIRouter, HTTPException, Query, Response

from so101.api.schemas.agent import AgentRunRequest, ManualCommandRequest
from so101.domain.agent import AgentRunSpec
from so101.services.agent_service import AgentService


def create_router(service: AgentService) -> APIRouter:
    router = APIRouter(prefix="/api/agent", tags=["agent"])

    @router.get("/state")
    def get_agent_state() -> dict[str, Any]:
        return service.get_state()

    @router.post("/run")
    def start_closed_loop_run(req: AgentRunRequest) -> dict[str, Any]:
        return service.start(
            AgentRunSpec(
                instruction=req.instruction,
                max_motion_s=req.max_motion_s,
                dry_run=req.dry_run,
                camera_view=req.camera_view,
                camera2_view=req.camera2_view,
            )
        )

    @router.get("/run/status")
    def get_run_status() -> dict[str, Any]:
        return service.status()

    @router.get("/step_image/{session_id}/{step_idx}")
    def get_step_image(
        session_id: str,
        step_idx: int,
        camera: str = Query("primary", pattern="^(primary|secondary)$"),
    ) -> Response:
        img = service.step_image(session_id, step_idx, camera)
        return Response(content=img, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @router.get("/sessions")
    def list_sessions() -> dict[str, Any]:
        return {"ok": True, "sessions": service.sessions()}

    @router.get("/sessions/{session_id}")
    def get_session_detail(session_id: str) -> dict[str, Any]:
        detail = service.session_detail(session_id)
        if detail is None:
            raise HTTPException(status_code=404, detail="未找到该会话记录")
        return {"ok": True, **detail}

    @router.post("/stop")
    def stop_agent() -> dict[str, Any]:
        return service.stop()

    @router.post("/reset")
    def safe_reset_arm() -> dict[str, Any]:
        return service.reset_arm()

    @router.post("/manual_command")
    def execute_manual_command(req: ManualCommandRequest) -> dict[str, Any]:
        return service.manual_command(req.action, req.value_mm)

    @router.post("/scan-detect")
    def scan_detect(move_to_scan: bool = Query(True)) -> dict[str, Any]:
        return service.scan_detect(move_to_scan=move_to_scan)

    @router.post("/calibrated-pick-place")
    def calibrated_pick_place(roll_deg: float = Query(-90.0)) -> dict[str, Any]:
        return service.start_calibrated_pick_place(roll_deg=roll_deg)

    return router
