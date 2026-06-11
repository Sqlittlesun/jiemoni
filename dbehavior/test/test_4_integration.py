#!/usr/bin/env python3
"""Phase 4 verification: dbehavior + dplanner pipeline, 100-frame stability."""

import sys, os, math, logging

_project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _project_root not in sys.path:
    sys.path.insert(0, _project_root)

logging.basicConfig(level=logging.WARNING,
                    format="%(name)s [%(levelname)s] %(message)s")

from dbehavior.messages import (
    Vector3, VisionInfo, MotionInfo, GCInfo, TeamInfo,
    BodyCommand, PlannerInfo,
)
from dbehavior.behavior_agent import BehaviorAgent


def _make_vision(robot_x_cm, robot_y_cm, robot_yaw_deg,
                 ball_x_cm, ball_y_cm):
    """Build VisionInfo with robot and ball positions (cm)."""
    dx = ball_x_cm - robot_x_cm
    dy = ball_y_cm - robot_y_cm
    yaw_rad = math.radians(robot_yaw_deg)
    bf_x = dx * math.cos(yaw_rad) + dy * math.sin(yaw_rad)
    bf_y = -dx * math.sin(yaw_rad) + dy * math.cos(yaw_rad)

    return VisionInfo(
        see_ball=True, see_field=True, see_goal=True, see_circle=True,
        loc_ok=True, correct_yaw=True,
        ball_quality=1.0, field_quality=1.0, field_consistency=1.0,
        robot_pos=Vector3(robot_x_cm, robot_y_cm, robot_yaw_deg),
        ball_field=Vector3(bf_x, bf_y, 0.0),
        ball_global=Vector3(ball_x_cm, ball_y_cm, 0.0),
        ball_velocity=Vector3(0, 0, 0),
        circle_field=Vector3(0, 0, 0), circle_global=Vector3(0, 0, 0),
        goal_field=Vector3(0, 0, 0), goal_global=Vector3(450, 0, 0),
    )


def _fmt(v):
    return f"[{v[0]:+.3f}, {v[1]:+.3f}, {v[2]:+.3f}]"


def test_single_frame():
    """One frame → pipeline produces velocity."""
    print("=== Test 1: Single frame ===")
    agent = BehaviorAgent(
        robot_id=1,
        config_dir=os.path.join(os.path.dirname(__file__), "..", "config"),
        role="GCStriker",
    )

    vi = _make_vision(-200, 50, 0, 100, 30)
    mi = MotionInfo(stable=True, lower_board_connected=True)
    gc = GCInfo(connected=True, state=GCInfo.STATE_PLAYING)

    vel, pi, joy = agent.tick(vi, mi, gc)

    print(f"  role={agent.current_role_name}")
    print(f"  vel={_fmt(vel)}  phase={pi.dribble_phase}  locked={pi.striker_role_locked}  joy={joy}")
    assert all(isinstance(v, float) for v in vel), f"vel must be floats: {vel}"
    assert isinstance(pi, PlannerInfo)
    print("  PASS")


def test_100_frames():
    """100 frames — no crash, no NaN."""
    print("=== Test 2: 100-frame stability ===")
    agent = BehaviorAgent(
        robot_id=1,
        config_dir=os.path.join(os.path.dirname(__file__), "..", "config"),
        role="GCStriker",
    )

    mi = MotionInfo(stable=True, lower_board_connected=True)
    gc = GCInfo(connected=True, state=GCInfo.STATE_PLAYING)

    # Simulate robot approaching ball from (-400, 0) toward (300, 0)
    for i in range(100):
        frac = i / 99.0
        rx = -400 + frac * 700   # move from x=-400 to x=300
        ry = 0
        ball_x = 350             # ball stays ahead
        ball_y = 0

        vi = _make_vision(rx, ry, 0, ball_x, ball_y)
        vel, pi, joy = agent.tick(vi, mi, gc)

        assert vel is not None, f"Frame {i}: vel is None"
        assert all(not math.isnan(v) for v in vel), f"Frame {i}: NaN in vel={vel}"
        assert all(abs(v) < 100 for v in vel), f"Frame {i}: crazy vel={vel}"

        if i % 20 == 0 or i == 99:
            print(f"  frame {i:3d}: vel={_fmt(vel)}  phase={pi.dribble_phase}  "
                  f"locked={pi.striker_role_locked}  role={agent.current_role_name}")

    print("  PASS: 100 frames stable")


def test_multiple_roles():
    """Each role type (striker, defender, goalkeeper) starts without error."""
    print("=== Test 3: All roles start ===")
    for role in ("GCStriker", "defender", "goalkeeper"):
        agent = BehaviorAgent(
            robot_id=1,
            config_dir=os.path.join(os.path.dirname(__file__), "..", "config"),
            role=role,
        )
        vi = _make_vision(-200, 50, 0, 100, 30)
        mi = MotionInfo(stable=True, lower_board_connected=True)
        gc = GCInfo(connected=True, state=GCInfo.STATE_PLAYING)
        vel, pi, joy = agent.tick(vi, mi, gc)
        print(f"  {role}: vel={_fmt(vel)}  phase={pi.dribble_phase}")
        assert all(not math.isnan(v) for v in vel)
    print("  PASS")


if __name__ == "__main__":
    tests = [test_single_frame, test_100_frames, test_multiple_roles]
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
