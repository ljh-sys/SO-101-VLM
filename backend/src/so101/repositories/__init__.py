"""数据访问层与仓储单例。"""
from so101.repositories.agent_repo import AgentRepository
from so101.repositories.database import Database
from so101.repositories.dataset_repo import DatasetRepository
from so101.repositories.policy_repo import PolicyRepository
from so101.repositories.settings_repo import SettingsRepository
from so101.repositories.teach_repo import TeachRepository
from so101.repositories.user_repo import UserRepository
from so101.repositories.vertical_repo import VerticalRepository

database = Database()
user_repo = UserRepository(database)
settings_repo = SettingsRepository(database)
vertical_repo = VerticalRepository(database, settings_repo)
teach_repo = TeachRepository(database)
agent_repo = AgentRepository(database)
dataset_repo = DatasetRepository(database)
policy_repo = PolicyRepository(database)

__all__ = [
    "AgentRepository",
    "Database",
    "DatasetRepository",
    "PolicyRepository",
    "SettingsRepository",
    "TeachRepository",
    "UserRepository",
    "VerticalRepository",
    "agent_repo",
    "database",
    "dataset_repo",
    "policy_repo",
    "settings_repo",
    "teach_repo",
    "user_repo",
    "vertical_repo",
]
