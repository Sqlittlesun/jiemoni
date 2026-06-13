from __future__ import annotations

import sys
import os
from pathlib import Path
from typing import Optional

from mos_adapter.compat import ActionCommand, PlannerInfo, install_ros_shim
from mos_adapter.runtime.params import load_mos_dbehavior_params
from mos_adapter.sim.state_adapter import AdapterFrame


class DBehaviorRuntime:
    """Step MOS dbehavior without launching ROS.

    This is intentionally thin: it installs compatibility shims, loads MOS
    parameters, imports the mirrored MOS dbehavior package, then drives the same
    blackboard/behavior tree one frame at a time.
    """

    def __init__(
        self,
        project_root: str | Path,
        robot_id: int,
        behavior_class: str = "GCDynamic",
        role_param: str = "striker",
        attack_right: bool = True,
        team_number: int = 12,
    ) -> None:
        self.project_root = Path(project_root)
        self.mos_dbehavior_root = self.project_root / "dbehavior"
        self.mos_ext_root = self.project_root / "ext"
        sim_home = Path(os.environ.get("MOS_ADAPTER_HOME", "/tmp/mos_adapter_home"))
        sim_home.mkdir(parents=True, exist_ok=True)
        os.environ["HOME"] = str(sim_home)
        os.environ["MOS_ADAPTER_DBEHAVIOR_ROOT"] = str(self.mos_dbehavior_root)
        os.environ["MOS_ADAPTER_EXT_ROOT"] = str(self.mos_ext_root)
        install_ros_shim()
        load_mos_dbehavior_params(
            self.mos_dbehavior_root,
            robot_id=robot_id,
            role=role_param,
            attack_right=attack_right,
            simulation=True,
            team_number=team_number,
        )
        src_path = str(self.mos_dbehavior_root / "src")
        if src_path not in sys.path:
            sys.path.insert(0, src_path)
        striker_ext_path = str(self.mos_ext_root / "striker-drx")
        if striker_ext_path not in sys.path:
            sys.path.insert(0, striker_ext_path)

        from dbehavior.core import DBlackboard
        from dbehavior.util.util import find_behavior

        self.bb = DBlackboard()
        self._patch_ext_paths()
        cls = find_behavior(behavior_class)
        if cls is None:
            cls = find_behavior("GCDynamic")
        if cls is None:
            raise RuntimeError("Could not find MOS behavior class GCDynamic")
        self.behavior = cls(self.bb)
        self.last_action: Optional[ActionCommand] = None

    def _patch_ext_paths(self) -> None:
        striker_module = sys.modules.get("dbehavior.role.striker")
        if striker_module is None:
            return
        advisor_config_dir = self.mos_ext_root / "striker-drx" / "config"
        setattr(striker_module, "_ADVISOR_CONFIG_DIR", str(advisor_config_dir))
        setattr(striker_module, "_ADVISOR_CONFIG_PATH", str(advisor_config_dir / "advisor_config.yaml"))

    def inject_frame(self, frame: AdapterFrame) -> None:
        self.bb.update_motion_info(frame.motion)
        self.bb.update_vision_info(frame.vision)
        self.bb.update_gc_info(frame.gc)
        for info in frame.team:
            self.bb.update_team_info(info)
        self.bb.update_planner_info(frame.planner)

    def step(self, frame: AdapterFrame) -> ActionCommand:
        self.inject_frame(frame)
        self.bb.reset()
        self.behavior.step()
        self.bb.publish()
        self.last_action = self.bb.action_cmd
        return self.bb.action_cmd

    def update_planner_info(self, planner_info: PlannerInfo) -> None:
        self.bb.update_planner_info(planner_info)
