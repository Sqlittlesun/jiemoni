from __future__ import annotations

import os
from pathlib import Path

from mos_adapter.compat.messages import BodyCommand
from mos_adapter.compat.ros_shim import get_param
from mos_adapter.runtime.dbehavior_runtime import DBehaviorRuntime
from mos_adapter.sim.perception_model import PerceptionConfig, PerceptionModel
from mos_adapter.sim.state_adapter import AdapterConfig, StateAdapter
from mos_adapter.tests.checkpoint_0_2 import fake_state


def run() -> None:
    root = Path(__file__).resolve().parents[2]
    adapter = StateAdapter(
        AdapterConfig(color="red", player_id=0, team_number=12),
        PerceptionModel(PerceptionConfig(seed=1)),
    )
    frame = adapter.build_frame(fake_state())
    runtime = DBehaviorRuntime(
        root,
        robot_id=1,
        behavior_class="GCDynamic",
        role_param="striker",
        attack_right=True,
        team_number=12,
    )
    action = runtime.step(frame)
    assert os.environ["ZJUDANCER_ROBOTID"] == "1"
    assert get_param("~RobotId") == 1
    assert get_param("/ZJUDancer/Role") == "striker"
    assert str(runtime.mos_dbehavior_root).endswith("/dbehavior")
    assert action.bodyCmd is not None
    assert action.bodyCmd.gait_type in (
        BodyCommand.CROUCH,
        BodyCommand.WALK_POS,
        BodyCommand.KICK_BALL,
        BodyCommand.DRIBBLE,
        BodyCommand.TURN,
    )
    assert action.headCmd is not None


if __name__ == "__main__":
    run()
    print("checkpoint_dbehavior_import passed")
