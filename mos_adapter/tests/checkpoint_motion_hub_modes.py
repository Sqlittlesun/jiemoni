from __future__ import annotations

import math
from pathlib import Path

from mos_adapter.compat.messages import ActionCommand, BodyCommand, HeadCommand, Vector3, VisionInfo
from mos_adapter.planner.motion_hub import MotionHubPlanner as SimMotionHubPlanner
from mos_adapter.planner.motion_hub_legacy import MotionHubPlanner as LegacyMotionHubPlanner
from mos_adapter.runtime.sim_runner import (
    MosSimRunner,
    RunnerConfig,
    build_arg_parser,
    config_from_args,
)
from mos_adapter.sim.command_response import CommandResponseConfig, CommandResponseModel
from mos_adapter.tests.checkpoint_0_2 import fake_state
from mos_adapter.tests.checkpoint_sim_runner import FakeRuntime


def dribble_state(ball_x: float, ball_y: float, robot_x: float = -1.0, robot_y: float = 0.0, robot_theta: float = 0.0) -> dict:
    return {
        "robots": [
            {"id": 0, "name": "robot_rp0", "x": robot_x, "y": robot_y, "theta": robot_theta, "team": "red"},
        ],
        "ball": {"x": ball_x, "y": ball_y, "z": 0.075},
    }


def _assert_planner_output_contract(output) -> None:
    assert isinstance(output.cmd_vel, tuple)
    assert len(output.cmd_vel) == 3
    assert all(isinstance(v, float) for v in output.cmd_vel)
    assert output.planner_info is not None
    assert isinstance(output.planner_info.striker_role_locked, bool)
    assert isinstance(output.planner_info.dribble_phase, int)
    assert isinstance(output.kick, bool)
    assert output.head_cmd is not None
    assert isinstance(output.gait_type, int)
    assert isinstance(output.dribble_phase, int)


def direct_vision(robot_yaw_deg: float, ball_field_x: float, ball_field_y: float) -> VisionInfo:
    yaw = math.radians(robot_yaw_deg)
    ball_global_x = ball_field_x * math.cos(yaw) - ball_field_y * math.sin(yaw)
    ball_global_y = ball_field_x * math.sin(yaw) + ball_field_y * math.cos(yaw)
    return VisionInfo(
        see_ball=True,
        robot_pos=Vector3(0.0, 0.0, robot_yaw_deg),
        ball_global=Vector3(ball_global_x * 100.0, ball_global_y * 100.0, 0.0),
        ball_field=Vector3(ball_field_x * 100.0, ball_field_y * 100.0, 0.0),
    )


def run() -> None:
    project_root = Path(__file__).resolve().parents[2]
    parser = build_arg_parser()
    default_cfg = config_from_args(parser.parse_args([]), project_root)
    legacy_cfg = config_from_args(parser.parse_args(["--motion-hub", "legacy"]), project_root)
    assert default_cfg.motion_hub == "sim"
    assert default_cfg.sim_yaw_deadband == 0.0
    assert legacy_cfg.motion_hub == "legacy"

    frame_state = fake_state()
    action = ActionCommand(
        bodyCmd=BodyCommand(x=450.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.7),
        headCmd=HeadCommand(pitch=10.0, yaw=20.0, pitchSpeed=0.7, yawSpeed=0.7),
    )
    runner = MosSimRunner(
        RunnerConfig(project_root=project_root, color="red", player_id=0, robot_id=1, team_number=12),
        runtime=FakeRuntime(),
    )
    assert isinstance(runner.planner, SimMotionHubPlanner)
    frame = runner.state_adapter.build_frame(frame_state)
    sim_output = SimMotionHubPlanner().step(frame.vision, action)
    legacy_output = LegacyMotionHubPlanner().step(frame.vision, action)
    _assert_planner_output_contract(sim_output)
    _assert_planner_output_contract(legacy_output)
    assert sim_output.head_cmd.yaw == 20.0
    assert legacy_output.head_cmd.yaw == 20.0

    planner = SimMotionHubPlanner()
    far_action = ActionCommand(bodyCmd=BodyCommand(x=180.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.5))
    far_out = planner.step(direct_vision(robot_yaw_deg=0.0, ball_field_x=1.20, ball_field_y=0.20), far_action)
    assert far_out.dribble_phase == 3
    assert far_out.planner_info.striker_role_locked is True
    assert far_out.cmd_vel[0] > 0.0
    assert far_out.cmd_vel[1] > 0.0
    assert far_out.cmd_vel[2] > 0.0

    near_lateral_out = planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.28, ball_field_y=-0.24),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.5)),
    )
    assert near_lateral_out.dribble_phase == 3
    assert near_lateral_out.planner_info.striker_role_locked is True
    assert near_lateral_out.cmd_vel[1] < -0.20
    assert near_lateral_out.cmd_vel[2] < -0.20

    logged_oscillation_action = ActionCommand(
        bodyCmd=BodyCommand(x=0.0, y=0.0, t=-0.8, gait_type=BodyCommand.DRIBBLE, power=1.0)
    )
    logged_oscillation_out = planner.step(direct_vision(robot_yaw_deg=18.6, ball_field_x=0.34, ball_field_y=-0.266), logged_oscillation_action)
    assert logged_oscillation_out.dribble_phase == 3
    assert logged_oscillation_out.planner_info.striker_role_locked is True
    assert logged_oscillation_out.cmd_vel[1] < -0.20
    assert logged_oscillation_out.cmd_vel[2] < -0.20
    assert CommandResponseModel(CommandResponseConfig(yaw_deadband=0.0)).apply(logged_oscillation_out.cmd_vel) == logged_oscillation_out.cmd_vel

    push_action = ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=20.0, gait_type=BodyCommand.DRIBBLE, power=1.0))
    push_out = SimMotionHubPlanner().step(direct_vision(robot_yaw_deg=0.0, ball_field_x=0.24, ball_field_y=0.02), push_action)
    assert push_out.dribble_phase == 3
    assert push_out.planner_info.striker_role_locked is True
    assert push_out.cmd_vel[0] >= 0.45
    assert abs(push_out.cmd_vel[1]) <= 0.08
    assert push_out.cmd_vel[2] > 0.0

    near_ball_push_out = SimMotionHubPlanner().step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.22, ball_field_y=0.04),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert near_ball_push_out.dribble_phase == 3
    assert near_ball_push_out.planner_info.striker_role_locked is True
    assert near_ball_push_out.cmd_vel[0] >= 0.45

    near_overshoot_out = SimMotionHubPlanner().step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=-0.35, ball_field_y=0.10),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert near_overshoot_out.dribble_phase == 3
    assert near_overshoot_out.planner_info.striker_role_locked is True
    assert near_overshoot_out.cmd_vel[1] > 0.0
    assert near_overshoot_out.cmd_vel[2] > 0.0

    logged_stuck_out = SimMotionHubPlanner().step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=-1.46, ball_field_y=0.35),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert logged_stuck_out.dribble_phase == 3
    assert logged_stuck_out.planner_info.striker_role_locked is True
    assert logged_stuck_out.cmd_vel[0] < 0.0
    assert logged_stuck_out.cmd_vel[1] > 0.0
    assert logged_stuck_out.cmd_vel[2] > 0.0

    phase2_stuck_regression_out = SimMotionHubPlanner().step(
        direct_vision(robot_yaw_deg=174.1, ball_field_x=0.142, ball_field_y=-0.176),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert phase2_stuck_regression_out.dribble_phase == 3
    assert phase2_stuck_regression_out.planner_info.striker_role_locked is True
    assert phase2_stuck_regression_out.cmd_vel[1] < -0.12
    assert phase2_stuck_regression_out.cmd_vel[2] < -0.20

    edge_jitter_out = SimMotionHubPlanner().step(
        direct_vision(robot_yaw_deg=-122.6, ball_field_x=0.132, ball_field_y=-0.434),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=-4.7, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert edge_jitter_out.dribble_phase == 3
    assert edge_jitter_out.planner_info.striker_role_locked is True
    assert edge_jitter_out.cmd_vel[1] < -0.50
    assert edge_jitter_out.cmd_vel[2] < -1.00

    slew_planner = SimMotionHubPlanner()
    slew_action = ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.6))
    slew_first = slew_planner.step(direct_vision(robot_yaw_deg=0.0, ball_field_x=0.36, ball_field_y=0.20), slew_action)
    slew_second = slew_planner.step(direct_vision(robot_yaw_deg=0.0, ball_field_x=0.36, ball_field_y=-0.20), slew_action)
    assert slew_first.planner_info.striker_role_locked is True
    assert slew_second.planner_info.striker_role_locked is True
    assert slew_first.cmd_vel[1] > 0.0
    assert slew_second.cmd_vel[1] < 0.0

    legacy_runner = MosSimRunner(
        RunnerConfig(
            project_root=project_root,
            color="red",
            player_id=0,
            robot_id=1,
            team_number=12,
            motion_hub="legacy",
        ),
        runtime=FakeRuntime(),
    )
    assert isinstance(legacy_runner.planner, LegacyMotionHubPlanner)


if __name__ == "__main__":
    run()
    print("checkpoint_motion_hub_modes passed")
