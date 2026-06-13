"""
Lightweight wrapper that imports StrikerActionAdvisor from ext/striker-drx.

The algorithm body lives in ext/ so it can be developed and tested
independently (``cd ext/striker-drx && python3 test_advisor.py``).

This file only does path bridging and re-export.  ext/ is not a catkin
package, so we add it to sys.path explicitly.

Launch chain (for reference):
  scripts/launch.sh
    -> source core/devel/setup.bash   (catkin workspace -> PYTHONPATH)
    -> roslaunch dlaunch piplus.launch -> dbehavior/default.launch -> main.py
"""
from __future__ import annotations

import os
import sys

# Compute absolute path to ext/striker-drx
# Current file: .../core/src/dbehavior/src/dbehavior/skill/striker_action_advisor.py
# Target dir:   .../ext/striker-drx/
_EXT_DIR = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    '..', '..', '..', '..', '..', '..',   # skill -> dbehavior -> src -> dbehavior -> core -> ws_root
    'ext', 'striker-drx',
))
if _EXT_DIR not in sys.path:
    sys.path.insert(0, _EXT_DIR)

from striker_action_advisor import StrikerActionAdvisor as _ExtAdvisor

# Re-export so downstream imports work unchanged:
#   from dbehavior.skill.striker_action_advisor import StrikerActionAdvisor
StrikerActionAdvisor = _ExtAdvisor

__all__ = ['StrikerActionAdvisor']
