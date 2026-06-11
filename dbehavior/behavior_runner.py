# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Encapsulates a single robot's dbehavior lifecycle.

Usage::

    runner = BehaviorRunner(blackboard)
    runner.step()                         # one decision frame
    body_cmd = runner.get_body_command()  # read result
"""

from __future__ import annotations

import logging

from dbehavior.core.dblackboard import DBlackboard
from dbehavior.util.util import find_behavior

_log = logging.getLogger("dbehavior.BehaviorRunner")


class BehaviorRunner:
    """Manages the bb.reset() → behavior.step() → bb.publish() cycle."""

    def __init__(self, bb: DBlackboard):
        self.bb = bb

        # Resolve behavior class
        cls = find_behavior("GCDynamic")
        if cls is None:
            _log.warning(
                "GCDynamic not found, falling back to static role %s",
                bb.param.role)
            cls = find_behavior(bb.param.role)
        if cls is None:
            raise RuntimeError(
                f"Cannot find behavior for role={bb.param.role!r}")

        self._behavior = cls(bb)
        _log.info("BehaviorRunner initialized: role=%s class=%s",
                   bb.current_role_name, cls.__name__)

    def step(self) -> None:
        """Run one decision frame."""
        self.bb.reset()
        self._behavior.step()
        self.bb.publish()

    def get_body_command(self):
        """Return the BodyCommand produced by the last step."""
        return self.bb.action_cmd.bodyCmd

    def get_behavior_info(self):
        """Return the BehaviorInfo from the last step."""
        return self.bb.behavior_info

    def get_running_route(self) -> str:
        try:
            return self._behavior.get_running_route()
        except Exception:
            return ""
