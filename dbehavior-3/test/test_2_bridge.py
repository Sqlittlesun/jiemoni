#!/usr/bin/env python3
"""Phase 2 verification: bridge extracts correct VisionInfo from sim state."""

import sys, os, math
_project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _project_root not in sys.path:
    sys.path.insert(0, _project_root)

from dbehavior.bridge import SimDataBridge


def _fmt_pos(p):
    return f"({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}°)"


def test_mock_state():
    """Test with a hand-crafted sim state dict (no sim needed)."""
    print("=== Test 1: Mock sim state ===")
    bridge = SimDataBridge(field_length_m=14.0, field_width_m=9.0)

    # Sim state: one robot at (-3.5m, 0.5m, 0rad), ball at (2.0m, 1.0m)
    mock_state = {
        "robots": [
            {"id": 0, "name": "robot_rp0", "x": -3.5, "y": 0.5, "theta": 0.0, "team": "red"},
        ],
        "ball": {"x": 2.0, "y": 1.0, "z": 0.075},
        "gamecontroller": {"state": "STATE_PLAYING"},
    }

    vi, mi, gc, ti = bridge.extract_all(mock_state, robot_id=0, team_color="red")

    # VisionInfo checks
    print(f"  robot_pos = {_fmt_pos(vi.robot_pos)}")
    assert vi.robot_pos[0] == -350.0, f"Expected x=-350 cm, got {vi.robot_pos[0]}"
    assert vi.robot_pos[1] == 50.0, f"Expected y=50 cm, got {vi.robot_pos[1]}"
    assert vi.robot_pos[2] == 0.0, f"Expected yaw=0°, got {vi.robot_pos[2]}"
    print("  → robot_pos: m→cm correct ✓")

    print(f"  ball_global = {_fmt_pos(vi.ball_global)}")
    assert vi.ball_global[0] == 200.0, f"Expected bx=200 cm, got {vi.ball_global[0]}"
    assert vi.ball_global[1] == 100.0, f"Expected by=100 cm, got {vi.ball_global[1]}"
    print("  → ball_global: m→cm correct ✓")

    print(f"  ball_field = ({vi.ball_field[0]:.1f}, {vi.ball_field[1]:.1f}, {vi.ball_field[2]:.1f})")
    # Ball at (2.0,1.0) global, robot at (-3.5,0.5), facing 0°
    # dx=5.5m=550cm forward, dy=0.5m=50cm left
    assert abs(vi.ball_field[0] - 550.0) < 1.0, \
        f"Expected ball_field.x ≈ 550 cm, got {vi.ball_field[0]}"
    assert abs(vi.ball_field[1] - 50.0) < 1.0, \
        f"Expected ball_field.y ≈ 50 cm, got {vi.ball_field[1]}"
    print("  → ball_field: robot-local frame correct ✓")

    print(f"  see_ball={vi.see_ball}, loc_ok={vi.loc_ok}")
    assert vi.see_ball is True
    assert vi.loc_ok is True

    # MotionInfo checks
    print(f"  motion stable={mi.stable}, lower_board={mi.lower_board_connected}")
    assert mi.stable is True

    # GCInfo checks
    print(f"  gc state={gc.state} (PLAYING={gc.STATE_PLAYING})")
    assert gc.state == gc.STATE_PLAYING

    # TeamInfo: should be empty (only 1 robot)
    print(f"  team_info count={len(ti)}")
    assert len(ti) == 0

    print("  PASS")


def test_ball_left_of_robot():
    """Ball to the left of robot → ball_field.y > 0"""
    print("=== Test 2: Ball left of robot ===")
    bridge = SimDataBridge()

    # Robot at origin facing +X (0°), ball at (0, 1.0m)
    state = {
        "robots": [{"id": 0, "name": "robot_rp0", "x": 0.0, "y": 0.0, "theta": 0.0, "team": "red"}],
        "ball": {"x": 0.0, "y": 1.0, "z": 0.075},
    }
    vi, _, _, _ = bridge.extract_all(state, robot_id=0, team_color="red")

    print(f"  ball_field = ({vi.ball_field[0]:.1f}, {vi.ball_field[1]:.1f})")
    assert vi.ball_field[1] > 0, f"Ball left → ball_field.y should be >0, got {vi.ball_field[1]}"
    assert abs(vi.ball_field[1] - 100.0) < 1.0, f"Expected ~100cm, got {vi.ball_field[1]}"
    print("  PASS: ball_field.y > 0 for ball on left ✓")


def test_ball_right_of_robot():
    """Ball to the right of robot → ball_field.y < 0"""
    print("=== Test 3: Ball right of robot ===")
    bridge = SimDataBridge()

    state = {
        "robots": [{"id": 0, "name": "robot_rp0", "x": 0.0, "y": 0.0, "theta": 0.0, "team": "red"}],
        "ball": {"x": 0.0, "y": -1.0, "z": 0.075},
    }
    vi, _, _, _ = bridge.extract_all(state, robot_id=0, team_color="red")

    print(f"  ball_field = ({vi.ball_field[0]:.1f}, {vi.ball_field[1]:.1f})")
    assert vi.ball_field[1] < 0, f"Ball right → ball_field.y should be <0, got {vi.ball_field[1]}"
    assert abs(vi.ball_field[1] - (-100.0)) < 1.0, f"Expected ~-100cm, got {vi.ball_field[1]}"
    print("  PASS: ball_field.y < 0 for ball on right ✓")


def test_rotated_robot():
    """Robot rotated 90° (facing left) → ball ahead in global is to robot's right"""
    print("=== Test 4: Robot rotated 90° ===")
    bridge = SimDataBridge()

    # Robot at origin facing +Y (90°), ball ahead in global (+X) → should be at right of robot
    state = {
        "robots": [{"id": 0, "name": "robot_rp0", "x": 0.0, "y": 0.0, "theta": math.pi / 2, "team": "red"}],
        "ball": {"x": 1.0, "y": 0.0, "z": 0.075},
    }
    vi, _, _, _ = bridge.extract_all(state, robot_id=0, team_color="red")

    print(f"  robot_pos = {_fmt_pos(vi.robot_pos)}")
    print(f"  ball_field = ({vi.ball_field[0]:.1f}, {vi.ball_field[1]:.1f})")
    # Robot yaw=90°, ball at global (100cm, 0). Robot-local:
    # dx=100, dy=0, cos90=0, sin90=1
    # bf_x = 100*0 + 0*1 = 0
    # bf_y = -100*1 + 0*0 = -100
    assert abs(vi.ball_field[0]) < 5.0, f"Ball ahead in global → robot-local x≈0, got {vi.ball_field[0]}"
    assert vi.ball_field[1] < -80.0, f"Ball should be on robot's right (y<0), got {vi.ball_field[1]}"
    print("  PASS: rotation correctly applied ✓")


def test_obstacles():
    """Two robots → one obstacle entry for the other robot"""
    print("=== Test 5: Obstacle detection ===")
    bridge = SimDataBridge()

    state = {
        "robots": [
            {"id": 0, "name": "robot_rp0", "x": 0.0, "y": 0.0, "theta": 0.0, "team": "red"},
            {"id": 1, "name": "robot_rp1", "x": 1.0, "y": 0.5, "theta": 0.0, "team": "red"},
        ],
        "ball": {"x": 2.0, "y": 0.0, "z": 0.075},
    }
    vi, _, _, ti = bridge.extract_all(state, robot_id=0, team_color="red")

    print(f"  obstacles_field count = {len(vi.obstacles_field)}")
    assert len(vi.obstacles_field) >= 1, f"Should detect at least 1 obstacle"
    obs = vi.obstacles_field[0]
    print(f"  first obstacle: ({obs[0]:.1f}, {obs[1]:.1f}) cm")
    # Robot 1 at (100cm, 50cm) global → robot-local (100, 50)
    assert abs(obs[0] - 100.0) < 5.0, f"Obstacle x≈100cm, got {obs[0]}"
    assert abs(obs[1] - 50.0) < 5.0, f"Obstacle y≈50cm, got {obs[1]}"
    print("  → obstacle position correct ✓")

    print(f"  team_info count = {len(ti)}")
    assert len(ti) == 1, f"Should have 1 teammate in TeamInfo"
    print(f"  teammate player={ti[0].player_number}, see_ball={ti[0].see_ball}")
    print("  PASS")


def test_gc_mapping():
    """GameController state string → GCInfo constants"""
    print("=== Test 6: GCInfo mapping ===")
    bridge = SimDataBridge()

    # Test READY state (string form — legacy test fixture)
    state_ready = {"robots": [], "ball": {}, "gamecontroller": {"state": "STATE_READY"}}
    gc = bridge.extract_gc_info(state_ready, robot_id=0, team_color="red")
    print(f"  READY (str) → state={gc.state} (expected {gc.STATE_READY})")
    assert gc.state == gc.STATE_READY

    # Test no referee
    state_none = {"robots": [], "ball": {}}
    gc2 = bridge.extract_gc_info(state_none, robot_id=0, team_color="red")
    print(f"  no ref → state={gc2.state} (expected PLAYING={gc2.STATE_PLAYING})")
    assert gc2.state == gc2.STATE_PLAYING

    # Test INITIAL state (int form — actual sim referee format)
    state_initial_int = {
        "robots": [], "ball": {},
        "gamecontroller": {
            "state": 0,
            "state_name": "STATE_INITIAL",
            "set_play_name": "SET_PLAY_NONE",
            "kicking_team": 12,
            "secondary_time": 0,
            "teams": [],
        },
    }
    gc3 = bridge.extract_gc_info(state_initial_int, robot_id=0, team_color="red")
    print(f"  INITIAL (int) → state={gc3.state} (expected {gc3.STATE_INITIAL})")
    assert gc3.state == gc3.STATE_INITIAL

    # Test SET state (int form)
    state_set_int = {
        "robots": [], "ball": {},
        "gamecontroller": {
            "state": 2,
            "state_name": "STATE_SET",
            "set_play_name": "SET_PLAY_NONE",
            "kicking_team": 12,
            "secondary_time": 5,
            "teams": [],
        },
    }
    gc4 = bridge.extract_gc_info(state_set_int, robot_id=0, team_color="red")
    print(f"  SET (int) → state={gc4.state} (expected {gc4.STATE_SET})")
    assert gc4.state == gc4.STATE_SET

    print("  PASS")


def test_gc_teams_parsing():
    """Real referee packet: penalty, score, kickoff derived from teams array."""
    print("=== Test 7: GC teams parsing ===")
    bridge = SimDataBridge()

    # Simulate a real referee packet: red team (colour=1, team_number=12)
    # robot 0 is penalised, kickoff to red team
    gc_packet = {
        "state": 3,  # PLAYING
        "state_name": "STATE_PLAYING",
        "set_play": 1,  # KICK_OFF
        "set_play_name": "SET_PLAY_KICK_OFF",
        "kicking_team": 12,
        "secondary_time": 0,
        "teams": [
            {
                "team_number": 12,
                "team_name": "Home",
                "score": 2,
                "field_player_colour": 1,  # red
                "goalkeeper_colour": 3,
                "players": [
                    {"penalty": 0, "secs_till_unpenalized": 0},
                    {"penalty": 1, "secs_till_unpenalized": 10},  # robot 1 penalised
                ],
            },
            {
                "team_number": 32,
                "team_name": "Away",
                "score": 1,
                "field_player_colour": 0,  # blue
                "goalkeeper_colour": 4,
                "players": [
                    {"penalty": 0, "secs_till_unpenalized": 0},
                ],
            },
        ],
    }

    # Red team, robot 0 (not penalised)
    gc_red_0 = bridge.extract_gc_info(
        {"gamecontroller": gc_packet}, robot_id=0, team_color="red")
    print(f"  red/0: state={gc_red_0.state} kickoff={gc_red_0.kickoff} "
          f"penalised={gc_red_0.penalised} score={gc_red_0.ourScore}:{gc_red_0.enemyScore}")
    assert gc_red_0.state == gc_red_0.STATE_PLAYING
    assert gc_red_0.kickoff is True, "red team kickoff should be True"
    assert gc_red_0.penalised is False, "robot 0 not penalised"
    assert gc_red_0.ourScore == 2
    assert gc_red_0.enemyScore == 1

    # Red team, robot 1 (penalised)
    gc_red_1 = bridge.extract_gc_info(
        {"gamecontroller": gc_packet}, robot_id=1, team_color="red")
    print(f"  red/1: penalised={gc_red_1.penalised} (expected True)")
    assert gc_red_1.penalised is True

    # Blue team perspective
    gc_blue_0 = bridge.extract_gc_info(
        {"gamecontroller": gc_packet}, robot_id=0, team_color="blue")
    print(f"  blue/0: kickoff={gc_blue_0.kickoff} (expected False) "
          f"score={gc_blue_0.ourScore}:{gc_blue_0.enemyScore}")
    assert gc_blue_0.kickoff is False, "blue team should not have kickoff"
    assert gc_blue_0.ourScore == 1
    assert gc_blue_0.enemyScore == 2

    print("  PASS")


if __name__ == "__main__":
    tests = [
        test_mock_state,
        test_ball_left_of_robot,
        test_ball_right_of_robot,
        test_rotated_robot,
        test_obstacles,
        test_gc_mapping,
        test_gc_teams_parsing,
    ]

    failed = 0
    for fn in tests:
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
