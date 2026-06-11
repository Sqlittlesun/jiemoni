#!/usr/bin/env python3
"""Phase 0 verification: message types constructable, YAML configs load correctly."""

import sys
import os

# Ensure we can import from the project root
_project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _project_root not in sys.path:
    sys.path.insert(0, _project_root)

from dbehavior.messages import (
    BodyCommand, ActionCommand, HeadCommand,
    VisionInfo, MotionInfo, GCInfo, TeamInfo, BehaviorInfo, PlannerInfo,
    FieldFeature, ParticleMsg,
)
from dbehavior.params import load_config, Parameter, VecPos


def test_body_command():
    print("=== BodyCommand ===")
    bc = BodyCommand()
    print(f"  default: x={bc.x}, y={bc.y}, t={bc.t}, gait_type={bc.gait_type}")
    print(f"  constants: CROUCH={bc.CROUCH}, WALK_POS={bc.WALK_POS}, "
          f"KICK_BALL={bc.KICK_BALL}, DRIBBLE={bc.DRIBBLE}, TURN={bc.TURN}")

    bc2 = BodyCommand(x=100, y=50, t=90, gait_type=BodyCommand.WALK_POS)
    print(f"  constructed: x={bc2.x}, y={bc2.y}, t={bc2.t}, gait_type={bc2.gait_type}")
    print("  PASS")


def test_action_command():
    print("=== ActionCommand ===")
    ac = ActionCommand()
    print(f"  default bodyCmd.gait_type={ac.bodyCmd.gait_type}, "
          f"headCmd.pitch={ac.headCmd.pitch}")
    assert ac.bodyCmd is not None
    assert ac.headCmd is not None
    print("  PASS")


def test_vision_info():
    print("=== VisionInfo ===")
    vi = VisionInfo(
        see_ball=True,
        robot_pos=(-200.0, 50.0, 30.0),
        ball_field=(100.0, 20.0, 0.0),
        ball_global=(150.0, 60.0, 0.0),
        ball_quality=0.95,
        field_quality=0.8,
        loc_ok=True,
    )
    print(f"  robot_pos={vi.robot_pos}")
    print(f"  ball_field={vi.ball_field}")
    print(f"  ball_global={vi.ball_global}")
    print(f"  see_ball={vi.see_ball}")
    # simulate attribute access like original code
    assert vi.see_ball is True
    assert vi.robot_pos[0] == -200.0
    assert vi.robot_pos[1] == 50.0
    assert vi.robot_pos[2] == 30.0  # yaw in degrees
    print("  PASS")


def test_gc_info():
    print("=== GCInfo ===")
    gc = GCInfo(connected=True, state=GCInfo.STATE_PLAYING, penalised=False)
    print(f"  state={gc.state} (PLAYING={GCInfo.STATE_PLAYING}), "
          f"penalised={gc.penalised}")
    assert gc.state == GCInfo.STATE_PLAYING
    print("  PASS")


def test_team_info():
    print("=== TeamInfo ===")
    ti = TeamInfo(
        player_number=2,
        role=BehaviorInfo.ROLE_STRIKER,
        see_ball=True,
        robot_pos=(-150.0, 30.0, 45.0),
        ball_field=(80.0, 10.0, 0.0),
    )
    print(f"  player={ti.player_number}, role={ti.role}, see_ball={ti.see_ball}")
    assert ti.player_number == 2
    assert ti.role == 1  # ROLE_STRIKER
    print("  PASS")


def test_planner_info():
    print("=== PlannerInfo ===")
    pi = PlannerInfo(striker_role_locked=True, dribble_phase=3)
    print(f"  striker_role_locked={pi.striker_role_locked}, "
          f"dribble_phase={pi.dribble_phase}")
    assert pi.striker_role_locked is True
    assert pi.dribble_phase == 3
    print("  PASS")


def test_field_feature():
    print("=== FieldFeature ===")
    ff = FieldFeature(feature=FieldFeature.GOAL_POST, x=0.0, y=130.0)
    print(f"  feature={ff.feature} (GOAL_POST={FieldFeature.GOAL_POST}), "
          f"pos=({ff.x}, {ff.y})")
    print("  PASS")


def test_config_loading():
    print("=== YAML Config Loading ===")
    config_dir = os.path.join(os.path.dirname(__file__), "..", "config")
    config_dir = os.path.abspath(config_dir)
    print(f"  config_dir={config_dir}")

    if not os.path.isdir(config_dir):
        print("  SKIP: config directory not found")
        return

    cfg = load_config(config_dir)
    print(f"  top-level keys: {list(cfg.keys())}")
    assert "dbehavior" in cfg, "config should contain 'dbehavior' key"
    print("  PASS: config loaded")


def test_parameter():
    print("=== Parameter (rospy.get_param replacement) ===")
    config_dir = os.path.join(os.path.dirname(__file__), "..", "config")
    config_dir = os.path.abspath(config_dir)

    if not os.path.isdir(config_dir):
        print("  SKIP: config directory not found")
        return

    cfg = load_config(config_dir)
    params = Parameter(cfg, robot_id=1, role="GCStriker", attack_right=True)

    print(f"  robot_id={params.robot_id}")
    print(f"  role={params.role}")
    print(f"  pos_role={params.pos_role}")
    print(f"  attack_right={params.attack_right}")
    print(f"  simulation={params.simulation}")
    print(f"  num_player={params.num_player}")
    print(f"  field_length={params.field_length}, field_width={params.field_width}")
    print(f"  walk_speed={params.walk_speed}, turn_speed={params.turn_speed}")
    print(f"  teaminfo_outdated={params.teaminfo_outdated}")
    print(f"  ball_share_enabled={params.ball_share_enabled}")
    print(f"  dynamic_role_striker_strategy={params.dynamic_role_striker_strategy}")
    print(f"  start_pos={params.start_pos}")
    print(f"  startup_init_pos={params.startup_init_pos}")
    print(f"  init_pos={params.init_pos}")
    print(f"  patrol_pos_a={params.patrol_pos_a}")
    print(f"  patrol_pos_b={params.patrol_pos_b}")

    # Verify VecPos helpers
    assert isinstance(params.start_pos, VecPos)
    assert isinstance(params.init_pos, VecPos)

    print("  PASS: all params loaded, VecPos helpers work")


def test_vecpos():
    print("=== VecPos ===")
    v = VecPos(100, 200, 30)
    print(f"  original: {v}")
    m = v.mirror()
    print(f"  mirror: {m}")
    assert m.x == -100
    assert m.y == 200

    v2 = VecPos.from_list([50, 60])
    print(f"  from 2-list: {v2}")
    assert v2.z == 0.0

    v3 = VecPos.from_vector3((10.0, 20.0, 5.0))
    print(f"  from tuple: {v3}")
    assert v3.z == 5.0

    print("  PASS")


if __name__ == "__main__":
    tests = [
        ("BodyCommand", test_body_command),
        ("ActionCommand", test_action_command),
        ("VisionInfo", test_vision_info),
        ("GCInfo", test_gc_info),
        ("TeamInfo", test_team_info),
        ("PlannerInfo", test_planner_info),
        ("FieldFeature", test_field_feature),
        ("VecPos", test_vecpos),
        ("Config loading", test_config_loading),
        ("Parameter", test_parameter),
    ]

    failed = 0
    for name, fn in tests:
        try:
            fn()
        except Exception as e:
            print(f"  FAIL: {e}")
            import traceback
            traceback.print_exc()
            failed += 1

    print(f"\n=== Results: {len(tests) - failed}/{len(tests)} passed ===")
    if failed:
        sys.exit(1)
