from __future__ import annotations

from typing import TYPE_CHECKING

from dbehavior.core import Role
from dbehavior.btree.branch import DynamicGuardSelector, Parallel
from dbehavior.btree.leaf import (LowerBoardReconnected, GCLost,
                                  MotionReStable)
from dbehavior.btree.decorator import Invert
from dbehavior.skill import (PrepareIMU, InitialParticles, ScanFieldNew,
                             UpdateDynamicRole)
from dbehavior.role.game import GCPlay
from dbehavior.role.striker import Strike
from dbehavior.role.defender import SimpleDefend
from dbehavior.role.goal_keeper import GoalKeeper
from dbehavior.role.shadow_striker import ShadowStrike

if TYPE_CHECKING:
    from dbehavior.core import DBlackboard


class DynamicRoleRouter(DynamicGuardSelector):
    """Dispatch runtime behavior according to bb.current_role."""

    def __init__(self, bb: "DBlackboard") -> None:
        from dbehavior.btree.leaf import ConditionLeaf

        class IsRole(ConditionLeaf):
            def __init__(self, target_name: str) -> None:
                super(IsRole, self).__init__()
                self.target_name = target_name

            def condition(self) -> bool:
                return self.get_bb().current_role_name == self.target_name

        children = [
            (GCPlay(bb, GoalKeeper), IsRole('goalkeeper')),
            (GCPlay(bb, SimpleDefend), IsRole('defender')),
            (GCPlay(bb, ShadowStrike), IsRole('shadow_striker')),
            (GCPlay(bb, Strike), IsRole('striker')),
            (GCPlay(bb, Strike), None),
        ]
        super(DynamicRoleRouter, self).__init__(children)


class GCDynamic(Role):

    def __init__(self, bb: "DBlackboard") -> None:
        super(GCDynamic, self).__init__(bb)
        self.add_child(DynamicGuardSelector([
            (Parallel(
                UpdateDynamicRole(bb),
                PrepareIMU(bb),
                InitialParticles(bb)
            ), LowerBoardReconnected()),
            (Parallel(
                UpdateDynamicRole(bb),
                ScanFieldNew(bb)
            ), MotionReStable()),
            (Parallel(
                UpdateDynamicRole(bb),
                DynamicRoleRouter(bb)
            ), Invert(GCLost())),
            (Parallel(
                UpdateDynamicRole(bb),
                DynamicRoleRouter(bb)
            ), None)
        ]))
