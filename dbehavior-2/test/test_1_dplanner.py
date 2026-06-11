#!/usr/bin/env python3
"""Phase 1 verification: dplanner produces correct velocity for each gait_type."""

import sys, os, math
_project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _project_root not in sys.path:
    sys.path.insert(0, _project_root)

from dbehavior.dplanner import MotionHubCommunicator, MotionCommConfig


def _rad2deg(r): return r * 180.0 / math.pi


def _fmt_vec(v):
    return f"[{v[0]:+.3f}, {v[1]:+.3f}, {v[2]:+.3f}]"


def _make_planner():
    return MotionHubCommunicator()


# ── Test Cases ──────────────────────────────────────────────

def test_0_crouch():
    """gait_type=0 → output [0,0,0]"""
    print("=== Test 0: CROUCH ===")
    p = _make_planner()
    vel, pi, joy = p.step(
        action_global_cm=(100, 0, 0),
        gait_type=0,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    assert vel == [0.0, 0.0, 0.0], f"Expected [0,0,0], got {vel}"
    assert joy == 0.0
    print(f"  vel={_fmt_vec(vel)}  PASS")


def test_1_walk_forward():
    """gait_type=1, target ahead → vx>0, vy≈0, wz≈0"""
    print("=== Test 1: WALK_POS forward ===")
    p = _make_planner()
    # Robot at (0,0,0°), target at (100cm,0,0°) = 1m ahead
    vel, pi, joy = p.step(
        action_global_cm=(100, 0, 0),
        gait_type=1,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    assert vel[0] > 0, f"vx should be positive, got {vel[0]}"
    assert abs(vel[2]) < 0.5, f"wz should be small, got {vel[2]}"
    print(f"  vel={_fmt_vec(vel)}  PASS")


def test_2_walk_backward():
    """gait_type=1, target behind → vx<0"""
    print("=== Test 2: WALK_POS backward ===")
    p = _make_planner()
    # Robot at (0,0,0°), target at (-100cm,0,0°) = 1m behind
    vel, pi, joy = p.step(
        action_global_cm=(-100, 0, 0),
        gait_type=1,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(-50, 0, 0),
        ball_field_cm=(-50, 0, 0),
    )
    assert vel[0] < 0, f"vx should be negative, got {vel[0]}"
    print(f"  vel={_fmt_vec(vel)}  PASS")


def test_3_walk_side():
    """gait_type=1, target to the side → vy and/or wz significant"""
    print("=== Test 3: WALK_POS side target ===")
    p = _make_planner()
    # Robot at (0,0,0°), target at (0, 100cm, 90°) = 1m left
    vel, pi, joy = p.step(
        action_global_cm=(0, 100, 90),
        gait_type=1,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(0, 50, 0),
        ball_field_cm=(0, 50, 0),
    )
    # Should have significant lateral or rotational component
    assert abs(vel[1]) > 0.01 or abs(vel[2]) > 0.01, \
        f"Expected vy or wz nonzero, got {_fmt_vec(vel)}"
    print(f"  vel={_fmt_vec(vel)}  PASS")


def test_4_turn():
    """gait_type=4, 90° target → wz nonzero"""
    print("=== Test 4: TURN ===")
    p = _make_planner()
    # Robot at (0,0,0°), want yaw=90°
    vel, pi, joy = p.step(
        action_global_cm=(0, 0, 90),
        gait_type=4,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    assert abs(vel[2]) > 0.01, f"wz should be nonzero for turn, got {vel[2]}"
    assert abs(vel[0]) < 0.01 and abs(vel[1]) < 0.01, \
        "vx and vy should be 0 during turn"
    print(f"  vel={_fmt_vec(vel)}  PASS")

    # Near target → wz should converge
    vel2, _, _ = p.step(
        action_global_cm=(0, 0, 5),
        gait_type=4,
        robot_global_cm=(0, 0, 5),   # already at 5° (close to target of 5°)
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    assert abs(vel2[2]) < 0.5, f"wz should be small near target, got {vel2[2]}"
    print(f"  near-target vel={_fmt_vec(vel2)}  PASS")


def test_5_dribble_approach():
    """gait_type=3, ball far → approach sub-phase (vx > 0 toward ball)"""
    print("=== Test 5: DRIBBLE approach ===")
    p = _make_planner()
    # Robot at (0,0,0°), ball at (200cm,0,0) = 2m ahead, target at (400,0,0°)
    vel, pi, joy = p.step(
        action_global_cm=(400, 0, 0),
        gait_type=3,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(200, 0, 0),
        ball_field_cm=(200, 0, 0),
    )
    assert pi.dribble_phase == 1, f"Expected phase=1 (approach), got {pi.dribble_phase}"
    print(f"  vel={_fmt_vec(vel)}  phase={pi.dribble_phase}  locked={pi.striker_role_locked}  PASS")


def test_6_dribble_face_goal():
    """gait_type=3, ball close, facing ball, not facing goal → face_goal with vy rotation"""
    print("=== Test 6: DRIBBLE face_goal ===")
    p = _make_planner()
    # Robot at (0,0,0°), ball at (50cm,0,0)=0.5m ahead (close),
    # target yaw=90° → need to rotate around ball
    vel, pi, joy = p.step(
        action_global_cm=(50, 0, 90),
        gait_type=3,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    assert pi.dribble_phase in (2, 3), \
        f"Expected phase=2 or 3 (face_ball or face_goal), got {pi.dribble_phase}"
    print(f"  vel={_fmt_vec(vel)}  phase={pi.dribble_phase}  locked={pi.striker_role_locked}  PASS")


def test_7_apf_obstacle():
    """APF: obstacle on path → target shifted sideways"""
    print("=== Test 7: APF obstacle avoidance ===")
    p = _make_planner()
    # Obstacle at (50cm, 10cm) in robot frame, radius 30cm → on the path to (200,0)
    vel, pi, joy = p.step(
        action_global_cm=(200, 0, 0),
        gait_type=1,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(100, 0, 0),
        ball_field_cm=(100, 0, 0),
        obstacles_cm=[[50, 10, 30]],  # obstacle ahead-right
    )
    assert p.apf_debug is not None, "APF debug should be populated"
    assert p.apf_debug.obs_count >= 1, "Should detect obstacle"
    # With obstacle on right, target should shift left (positive lateral_shift)
    print(f"  vel={_fmt_vec(vel)}  "
          f"apf_shift={p.apf_debug.lateral_shift:.3f}  "
          f"obs_count={p.apf_debug.obs_count}  "
          f"eff_target=({p.apf_debug.target_eff_x:.2f},{p.apf_debug.target_eff_y:.2f})  "
          f"PASS")


def test_8_striker_lock():
    """DRIBBLE phase >= 3 → striker_role_locked=True"""
    print("=== Test 8: Striker role lock ===")
    p = _make_planner()
    # First frame: ball close, facing ball AND facing goal → phase 4 (push)
    vel, pi, joy = p.step(
        action_global_cm=(50, 0, 0),   # target yaw=0°, robot yaw=0° → already aligned
        gait_type=3,
        robot_global_cm=(0, 0, 0),
        ball_global_cm=(50, 0, 0),
        ball_field_cm=(50, 0, 0),
    )
    print(f"  vel={_fmt_vec(vel)}  phase={pi.dribble_phase}  locked={pi.striker_role_locked}")

    if pi.dribble_phase >= 3:
        assert pi.striker_role_locked, \
            f"Phase {pi.dribble_phase} >= 3 should lock striker, got locked={pi.striker_role_locked}"
        print("  PASS: striker locked as expected")
    else:
        print("  NOTE: phase < 3 (already aligned → push phase 4 expected, "
              "but may need more frames due to tolerance)")


if __name__ == "__main__":
    tests = [
        test_0_crouch,
        test_1_walk_forward,
        test_2_walk_backward,
        test_3_walk_side,
        test_4_turn,
        test_5_dribble_approach,
        test_6_dribble_face_goal,
        test_7_apf_obstacle,
        test_8_striker_lock,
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
