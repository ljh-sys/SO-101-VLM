"""组合根：装配单例与服务。"""
from __future__ import annotations

from dataclasses import dataclass

from so101.hardware.camera_hub import CameraHub, camera_hub
from so101.hardware.runtime import ArmRuntime, runtime
from so101.repositories import (
    AgentRepository,
    SettingsRepository,
    TeachRepository,
    VerticalRepository,
    agent_repo,
    settings_repo,
    teach_repo,
    vertical_repo,
)
from so101.services.agent_service import AgentService
from so101.services.teach_service import TeachService


@dataclass(frozen=True)
class AppContainer:
    runtime: ArmRuntime
    camera_hub: CameraHub
    settings_repo: SettingsRepository
    vertical_repo: VerticalRepository
    teach_repo: TeachRepository
    agent_repo: AgentRepository
    teach_service: TeachService
    agent_service: AgentService


def build_container() -> AppContainer:
    return AppContainer(
        runtime=runtime,
        camera_hub=camera_hub,
        settings_repo=settings_repo,
        vertical_repo=vertical_repo,
        teach_repo=teach_repo,
        agent_repo=agent_repo,
        teach_service=TeachService(
            teach_repo,
            runtime.bus,
            runtime.ids,
            runtime.teach_mode,
            runtime.servos,
        ),
        agent_service=AgentService(runtime.bus, runtime.ids, runtime.servos, teach_repo),
    )
