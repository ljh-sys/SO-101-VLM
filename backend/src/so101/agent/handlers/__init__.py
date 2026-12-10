"""自动加载并注册全部内置 SO-101 Agent 工具处理器。"""
from __future__ import annotations

import so101.agent.tools  # noqa: F401 - 确保内置 OpenAI Schema 先注册
from so101.agent.handlers import (  # noqa: F401
    cartesian,
    control,
    gripper,
    hover,
    pick,
    place,
)
