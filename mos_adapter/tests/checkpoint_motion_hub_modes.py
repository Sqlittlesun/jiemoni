from __future__ import annotations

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
    return VisionInfo(
        see_ball=True,
        robot_pos=Vector3(0.0, 0.0, robot_yaw_deg),
        ball_global=Vector3(0.0, 0.0, 0.0),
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
    far_frame = runner.state_adapter.build_frame(dribble_state(ball_x=-1.8, ball_y=0.0, robot_x=-1.0))
    far_action = ActionCommand(bodyCmd=BodyCommand(x=180.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.5))
    far_out = planner.step(far_frame.vision, far_action)
    assert far_out.dribble_phase == planner.PHASE_APPROACH
    assert far_out.planner_info.striker_role_locked is False
    assert abs(far_out.cmd_vel[0]) <= 0.8
    assert abs(far_out.cmd_vel[1]) <= 0.45
    assert abs(far_out.cmd_vel[2]) <= 0.6

    align_frame = runner.state_adapter.build_frame(dribble_state(ball_x=-0.64, ball_y=-0.25, robot_x=-1.0))
    align_action = ActionCommand(bodyCmd=BodyCommand(x=64.0, y=25.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.5))
    align_out = planner.step(align_frame.vision, align_action)
    assert align_out.dribble_phase == planner.PHASE_ALIGN_BALL
    assert abs(align_out.cmd_vel[1]) > 0.0

    logged_oscillation_action = ActionCommand(
        bodyCmd=BodyCommand(x=0.0, y=0.0, t=-0.8, gait_type=BodyCommand.DRIBBLE, power=1.0)
    )
    logged_oscillation_out = planner.step(direct_vision(robot_yaw_deg=18.6, ball_field_x=0.34, ball_field_y=-0.266), logged_oscillation_action)
    assert logged_oscillation_out.dribble_phase == planner.PHASE_ALIGN_BALL
    assert abs(logged_oscillation_out.cmd_vel[1]) <= 0.20
    assert abs(logged_oscillation_out.cmd_vel[2]) <= 0.05
    assert CommandResponseModel(CommandResponseConfig(yaw_deadband=0.0)).apply(logged_oscillation_out.cmd_vel) == logged_oscillation_out.cmd_vel

    lock_planner = SimMotionHubPlanner()
    first_align_goal = lock_planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.38, ball_field_y=0.0),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=25.0, gait_type=BodyCommand.DRIBBLE, power=0.5)),
    )
    second_align_goal = lock_planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.38, ball_field_y=0.0),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=5.0, gait_type=BodyCommand.DRIBBLE, power=0.5)),
    )
    reset_align_goal = lock_planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.38, ball_field_y=0.0),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=-35.0, gait_type=BodyCommand.DRIBBLE, power=0.5)),
    )
    assert first_align_goal.dribble_phase == planner.PHASE_ALIGN_GOAL
    assert second_align_goal.dribble_phase == planner.PHASE_ALIGN_GOAL
    assert first_align_goal.cmd_vel[2] > 0.0
    assert second_align_goal.cmd_vel[2] > 0.0
    assert reset_align_goal.cmd_vel[2] < 0.0

    push_frame = runner.state_adapter.build_frame(dribble_state(ball_x=-0.62, ball_y=0.0, robot_x=-1.0))
    push_action = ActionCommand(bodyCmd=BodyCommand(x=62.0, y=0.0, t=180.0, gait_type=BodyCommand.DRIBBLE, power=1.0))
    push_out = planner.step(push_frame.vision, push_action)
    assert push_out.dribble_phase == planner.PHASE_PUSH
    assert push_out.planner_info.striker_role_locked is True
    assert push_out.cmd_vel[0] > 0.65

    near_ball_push_out = planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=0.22, ball_field_y=0.04),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert near_ball_push_out.dribble_phase == planner.PHASE_PUSH
    assert near_ball_push_out.cmd_vel[0] > 0.45

    near_overshoot_out = planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=-0.35, ball_field_y=0.10),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert near_overshoot_out.dribble_phase == planner.PHASE_APPROACH
    assert -0.20 <= near_overshoot_out.cmd_vel[0] < 0.0
    assert 0.0 < near_overshoot_out.cmd_vel[1] <= 0.16
    assert abs(near_overshoot_out.cmd_vel[2]) <= 0.20

    logged_stuck_out = planner.step(
        direct_vision(robot_yaw_deg=0.0, ball_field_x=-1.46, ball_field_y=0.35),
        ActionCommand(bodyCmd=BodyCommand(x=0.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=1.0)),
    )
    assert logged_stuck_out.dribble_phase == planner.PHASE_APPROACH
    assert -0.20 <= logged_stuck_out.cmd_vel[0] < 0.0
    assert 0.0 < logged_stuck_out.cmd_vel[1] <= 0.16
    assert abs(logged_stuck_out.cmd_vel[2]) <= 0.20

    kick_action = ActionCommand(bodyCmd=BodyCommand(x=62.0, y=0.0, t=180.0, gait_type=BodyCommand.KICK_BALL, power=0.0))
    kick_out = planner.step(push_frame.vision, kick_action)
    assert kick_out.kick is True
    assert kick_out.cmd_vel == (0.0, 0.0, 0.0)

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
