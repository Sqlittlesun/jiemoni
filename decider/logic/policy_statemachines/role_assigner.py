"""
Simple, stable, testable role switching for one robot process.

Each robot receives the full robots list and the ball position from the sim
every tick, so role assignment is computed locally (no central server) and is
guaranteed consistent across robots because it is deterministic given the same
shared world state.

Rules (distance-to-ball principle):
1. A fixed player number (default 0, i.e. "K1") is always the goalkeeper.
2. Among the remaining teammates, the one closest to the ball is the striker.
3. The next closest is the shadow_striker; everyone else is a defender.

Distances are computed in the raw sim frame, which is mirror-invariant, so red
and blue robots agree on the assignment.
"""

from __future__ import annotations

import math
import re
from typing import Optional


_NAME_NUM_RE = re.compile(r"[rb]p(\d+)$")


def _player_num(name: Optional[str]) -> Optional[int]:
    """Parse the in-team player number from a robot name like 'robot_rp3'."""
    if not name:
        return None
    m = _NAME_NUM_RE.search(name)
    return int(m.group(1)) if m else None


class RoleAssigner:
    def __init__(self, agent):
        self.agent = agent
        self.logger = agent.get_logger().get_child("RoleAssigner")
        cfg = agent.get_config().get("roles", {})
        self.keeper_num = int(cfg.get("goalkeeper_player_num", 0))
        self._last_role = "shadow_striker"

    def assign(self) -> str:
        """Return the role string for THIS robot: goalkeeper | striker | shadow_striker | defender."""
        team = self.agent.get_team_color()
        robots = self.agent.get_all_robots() or []
        self_num = _player_num(self.agent.get_self_name())

        if self_num is None:
            # Cannot identify ourselves yet: keep previous decision.
            return self._last_role

        # Fixed goalkeeper.
        if self_num == self.keeper_num:
            self._last_role = "goalkeeper"
            return "goalkeeper"

        # Field players on our team, excluding the keeper.
        field = []
        for r in robots:
            if r.get("team") != team:
                continue
            num = _player_num(r.get("name"))
            if num is None or num == self.keeper_num:
                continue
            field.append((num, float(r.get("x", 0.0)), float(r.get("y", 0.0))))

        ball = self.agent.get_ball_pos_in_map_raw()
        if ball is not None and len(field) > 0:
            bx, by = float(ball[0]), float(ball[1])
            field.sort(key=lambda t: math.hypot(t[1] - bx, t[2] - by))
        else:
            # No ball reference: stable order by player number.
            field.sort(key=lambda t: t[0])

        order = [t[0] for t in field]
        if order and self_num == order[0]:
            role = "striker"
        elif len(order) > 1 and self_num == order[1]:
            role = "shadow_striker"
        else:
            role = "defender"

        self._last_role = role
        return role
