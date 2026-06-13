from __future__ import annotations

import math

from mos_adapter.compat import ActionCommand, BodyCommand, GCInfo, HeadCommand, install_ros_shim
from mos_adapter.compat.ros_shim import get_service_calls, reset_shim
from mos_adapter.planner.motion_hub import MotionHubPlanner
from mos_adapter.sim.perception_model import PerceptionConfig, PerceptionModel
from mos_adapter.sim.state_adapter import AdapterConfig, StateAdapter


def fake_state() -> dict:
    return {
        "robots": [
            {"id": 0, "name": "robot_rp0", "x": -1.0, "y": 0.0, "theta": 0.0, "team": "red"},
            {"id": 1, "name": "robot_rp1", "x": -0.5, "y": 0.8, "theta": -0.2, "team": "red"},
            {"id": 7, "name": "robot_bp0", "x": 1.0, "y": 0.0, "theta": math.pi, "team": "blue"},
        ],
        "ball": {"x": 0.5, "y": 0.2, "z": 0.075},
        "gamecontroller": {
            "state": 3,
            "secondary_state": 0,
            "kicking_team": 12,
            "teams": [
                {"team_number": 12, "score": 0, "players": [{"penalty": 0}]},
                {"team_number": 13, "score": 0, "players": [{"penalty": 0}]},
            ],
        },
    }


def sideline_state() -> dict:
    return {
        "robots": [
            {"id": 0, "name": "robot_rp0", "x": -0.75, "y": 3.0, "theta": -math.pi / 2.0, "team": "red"},
            {"id": 7, "name": "robot_bp0", "x": 0.75, "y": -3.0, "theta": math.pi / 2.0, "team": "blue"},
        ],
        "ball": {"x": 0.0, "y": 0.0, "z": 0.075},
        "gamecontroller": {
            "state": 3,
            "secondary_state": 0,
            "kicking_team": 12,
            "teams": [
                {"team_number": 12, "score": 0, "players": [{"penalty": 0}]},
                {"team_number": 32, "score": 0, "players": [{"penalty": 0}]},
            ],
        },
    }


def assert_close(value: float, expected: float, eps: float = 1e-6) -> None:
    assert abs(value - expected) < eps, f"{value} != {expected}"


def run() -> None:
    reset_shim()
    install_ros_shim()
    import rospy
    from dmsgs.srv import ResetParticlePoint
    from geometry_msgs.msg import Vector3

    proxy = rospy.ServiceProxy("/dvision_1/reset_particles_point", ResetParticlePoint)
    proxy(Vector3(10.0, 20.0, 30.0))
    calls = get_service_calls("/dvision_1/reset_particles_point")
    assert len(calls) == 1
    assert calls[0].name == "/dvision_1/reset_particles_point"
    assert calls[0].args[0].x == 10.0

    adapter = StateAdapter(
        AdapterConfig(color="red", player_id=0, team_number=12),
        PerceptionModel(PerceptionConfig(seed=1)),
    )
    frame = adapter.build_frame(fake_state())
    assert frame.motion.lower_board_connected is True
    assert frame.gc.connected is True
    assert frame.vision.see_ball is True
    assert_close(frame.vision.robot_pos.x, -100.0)
    assert_close(frame.vision.ball_global.x, 50.0)
    assert len(frame.team) == 2
    assert frame.vision.see_obstacle is True

    set_state = fake_state()
    set_state["gamecontroller"]["state"] = GCInfo.STATE_SET
    set_adapter = StateAdapter(
        AdapterConfig(color="red", player_id=0, team_number=12),
        PerceptionModel(PerceptionConfig(seed=1)),
    )
    assert set_adapter.build_frame(set_state).gc.state == GCInfo.STATE_SET
    playing_adapter = StateAdapter(
        AdapterConfig(
            color="red",
            player_id=0,
            team_number=12,
            gc_state_override=GCInfo.STATE_PLAYING,
        ),
        PerceptionModel(PerceptionConfig(seed=1)),
    )
    playing_frame = playing_adapter.build_frame(set_state)
    assert playing_frame.gc.connected is True
    assert playing_frame.gc.state == GCInfo.STATE_PLAYING

    mapped_adapter = StateAdapter(
        AdapterConfig(color="red", player_id=1, robot_id=5, team_number=12),
        PerceptionModel(PerceptionConfig(seed=1)),
    )
    mapped = mapped_adapter.build_frame(fake_state())
    mapped_self = [info for info in mapped.team if info.player_number == 5]
    assert len(mapped_self) == 1
    assert_close(mapped_self[0].robot_pos.x, -50.0)

    hidden_adapter = StateAdapter(
        AdapterConfig(color="red", player_id=0, team_number=12),
        PerceptionModel(PerceptionConfig(ball_visible="never")),
    )
    hidden = hidden_adapter.build_frame(fake_state())
    assert hidden.vision.see_ball is False

    sideline = sideline_state()
    red_right = StateAdapter(
        AdapterConfig(color="red", player_id=0, robot_id=1, team_number=12, attack_right=True),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(sideline)
    assert_close(red_right.vision.robot_pos.x, -75.0)
    assert_close(red_right.vision.robot_pos.y, -300.0)
    assert_close(red_right.vision.robot_pos.z, 90.0)
    assert red_right.vision.ball_field.x > 0.0
    assert_close(red_right.vision.ball_field.y, -75.0)

    blue_left = StateAdapter(
        AdapterConfig(color="blue", player_id=0, robot_id=1, team_number=32, attack_right=False),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(sideline)
    assert_close(blue_left.vision.robot_pos.x, 75.0)
    assert_close(blue_left.vision.robot_pos.y, -300.0)
    assert_close(blue_left.vision.robot_pos.z, 90.0)
    assert blue_left.vision.ball_field.x > 0.0
    assert_close(blue_left.vision.ball_field.y, 75.0)

    red_left = StateAdapter(
        AdapterConfig(color="red", player_id=0, robot_id=1, team_number=12, attack_right=False),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(sideline)
    assert_close(red_left.vision.robot_pos.x, 75.0)
    assert_close(red_left.vision.robot_pos.y, 300.0)
    assert_close(red_left.vision.robot_pos.z, -90.0)

    blue_right = StateAdapter(
        AdapterConfig(color="blue", player_id=0, robot_id=1, team_number=32, attack_right=True),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(sideline)
    assert_close(blue_right.vision.robot_pos.x, -75.0)
    assert_close(blue_right.vision.robot_pos.y, 300.0)
    assert_close(blue_right.vision.robot_pos.z, -90.0)

    mirrored_blue = StateAdapter(
        AdapterConfig(color="blue", player_id=0, robot_id=1, team_number=32, attack_right=True, mirror_blue=True),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(sideline)
    assert_close(mirrored_blue.vision.robot_pos.x, 75.0)
    assert_close(mirrored_blue.vision.robot_pos.y, -300.0)
    assert_close(mirrored_blue.vision.robot_pos.z, 90.0)

    raw_id_state = {
        "robots": [
            {"id": 7, "x": 0.75, "y": -3.0, "theta": math.pi / 2.0, "team": "blue"},
        ],
        "ball": {"x": 0.0, "y": 0.0, "z": 0.075},
    }
    raw_id_blue = StateAdapter(
        AdapterConfig(color="blue", player_id=0, robot_id=1, team_number=32, red_count=3, sim_team_stride=7),
        PerceptionModel(PerceptionConfig(seed=1)),
    ).build_frame(raw_id_state)
    assert len(raw_id_blue.team) == 1
    assert raw_id_blue.team[0].player_number == 1

    planner = MotionHubPlanner()
    action = ActionCommand(
        bodyCmd=BodyCommand(x=100.0, y=0.0, t=0.0, gait_type=BodyCommand.WALK_POS, power=0.0),
        headCmd=HeadCommand(pitch=10.0, yaw=20.0, pitchSpeed=0.7, yawSpeed=0.7),
    )
    out = planner.step(frame.vision, action)
    assert out.gait_type == BodyCommand.WALK_POS
    assert out.cmd_vel[0] > 0.0
    assert out.head_cmd.yaw == 20.0
    assert out.planner_info.dribble_phase == 0

    turn = ActionCommand(bodyCmd=BodyCommand(t=90.0, gait_type=BodyCommand.TURN))
    turn_out = planner.step(frame.vision, turn)
    assert turn_out.cmd_vel[2] > 0.0

    dribble = ActionCommand(bodyCmd=BodyCommand(x=450.0, y=0.0, t=0.0, gait_type=BodyCommand.DRIBBLE, power=0.5))
    dribble_out = planner.step(frame.vision, dribble)
    assert dribble_out.dribble_phase in (1, 2, 3, 4)
    assert isinstance(dribble_out.planner_info.striker_role_locked, bool)

    crouch = ActionCommand(bodyCmd=BodyCommand(gait_type=BodyCommand.CROUCH))
    crouch_out = planner.step(frame.vision, crouch)
    assert crouch_out.cmd_vel == (0.0, 0.0, 0.0)


if __name__ == "__main__":
    run()
    print("checkpoint_0_2 passed")
