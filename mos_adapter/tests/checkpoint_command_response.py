from __future__ import annotations

from pathlib import Path
import io
import logging

from mos_adapter.compat.messages import PlannerInfo
from mos_adapter.planner.motion_hub import PlannerOutput
from mos_adapter.runtime import sim_runner as sim_runner_module
from mos_adapter.runtime.sim_runner import MosSimRunner, RunnerConfig, build_arg_parser, config_from_args
from mos_adapter.sim.command_response import CommandResponseConfig, CommandResponseModel
from mos_adapter.sim.state_adapter import AdapterConfig, StateAdapter
from mos_adapter.tests.checkpoint_0_2 import fake_state
from mos_adapter.tests.checkpoint_sim_runner import FakePlanner, FakeRuntime


def assert_close(actual: float, expected: float, tol: float = 1e-9) -> None:
    assert abs(actual - expected) <= tol, f"{actual!r} != {expected!r}"


def run() -> None:
    model = CommandResponseModel()
    assert model.apply((0.1, -0.2, 0.3)) == (0.1, -0.2, 0.3)

    shaped = CommandResponseModel(CommandResponseConfig(yaw_deadband=0.55))
    assert shaped.apply((0.03, 0.32, -0.469)) == (0.03, 0.32, 0.0)
    assert shaped.apply((0.01, 0.0, 0.75)) == (0.01, 0.0, 0.75)

    scaled = CommandResponseModel(CommandResponseConfig(yaw_deadband=0.55, yaw_gain=0.8, yaw_max=0.6))
    scaled_cmd = scaled.apply((0.0, 0.0, -0.75))
    assert_close(scaled_cmd[2], -0.6)

    project_root = Path(__file__).resolve().parents[2]
    parser = build_arg_parser()
    args = parser.parse_args(["--sim-yaw-deadband", "0.55", "--sim-yaw-gain", "0.8", "--sim-yaw-max", "0.6"])
    config = config_from_args(args, project_root)
    assert_close(config.sim_yaw_deadband, 0.55)
    assert_close(config.sim_yaw_gain, 0.8)
    assert_close(config.sim_yaw_max, 0.6)

    class YawPlanner(FakePlanner):
        def step(self, vision, action):
            _ = vision
            return PlannerOutput(
                cmd_vel=(0.03, 0.32, -0.469),
                joy=None,
                planner_info=PlannerInfo(striker_role_locked=True, dribble_phase=3),
                kick=False,
                head_cmd=action.headCmd,
                gait_type=action.bodyCmd.gait_type,
                dribble_phase=3,
            )

    runner = MosSimRunner(
        RunnerConfig(
            project_root=project_root,
            color="red",
            player_id=0,
            robot_id=1,
            team_number=12,
            sim_yaw_deadband=0.55,
        ),
        runtime=FakeRuntime(),
        planner=YawPlanner(),
        state_adapter=StateAdapter(AdapterConfig(color="red", player_id=0, team_number=12)),
    )
    result = runner.step_state(fake_state())
    assert result.payload["cmd"] == [0.03, 0.32, 0.0]
    assert result.payload["raw_cmd"] == [0.03, 0.32, -0.469]

    diag_stream = io.StringIO()
    diag_handler = logging.StreamHandler(diag_stream)
    diag_logger = logging.getLogger(sim_runner_module.__name__)
    old_level = diag_logger.level
    diag_logger.addHandler(diag_handler)
    diag_logger.setLevel(logging.INFO)
    try:
        diag_runner = MosSimRunner(
            RunnerConfig(
                project_root=project_root,
                color="red",
                player_id=0,
                robot_id=1,
                team_number=12,
                diag_interval_sec=999.0,
                sim_yaw_deadband=0.55,
            ),
            runtime=FakeRuntime(),
            planner=YawPlanner(),
            state_adapter=StateAdapter(AdapterConfig(color="red", player_id=0, team_number=12)),
        )
        diag_runner.step_state(fake_state())
    finally:
        diag_logger.setLevel(old_level)
        diag_logger.removeHandler(diag_handler)
    diag_output = diag_stream.getvalue()
    assert "cmd=(0.030,0.320,-0.469) sent=(0.030,0.320,0.000)" in diag_output


if __name__ == "__main__":
    run()
    print("checkpoint_command_response passed")
