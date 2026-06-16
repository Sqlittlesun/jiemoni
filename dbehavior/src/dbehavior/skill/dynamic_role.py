from __future__ import annotations

from dbehavior.core import Skill
from dbehavior.btree.core import Status


class UpdateDynamicRole(Skill):
    """Refresh dynamic role assignment every frame."""

    def execute(self) -> Status:
        # 每帧刷新一次动态角色。真正的分配细节在 blackboard 和 allocator 里。
        self.bb.update_dynamic_role()
        self.bb.update_team_strategy_request()
        return Status.RUNNING
