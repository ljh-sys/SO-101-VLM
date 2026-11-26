"""数据访问层与仓储单例。"""
from so101.repositories.agent_repo import AgentRepository
from so101.repositories.database import Database
from so101.repositories.settings_repo import SettingsRepository
from so101.repositories.teach_repo import TeachRepository
from so101.repositories.vertical_repo import VerticalRepository

database = Database()
settings_repo = SettingsRepository(database)
vertical_repo = VerticalRepository(database, settings_repo)
teach_repo = TeachRepository(database)
agent_repo = AgentRepository(database)

__all__ = [
    "AgentRepository",
    "Database",
    "SettingsRepository",
    "TeachRepository",
    "VerticalRepository",
    "agent_repo",
    "database",
    "settings_repo",
    "teach_repo",
    "vertical_repo",
]
