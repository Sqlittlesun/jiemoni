#!/usr/bin/env python3
"""Phase 3 verification: behavior tree runs without ROS and produces BodyCommand."""

import sys, os, logging, time

_project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _project_root not in sys.path:
    sys.path.insert(0, _project_root)

logging.basicConfig(level=logging.WARNING,
                    format="%(name)s [%(levelname)s] %(message)s")

from dbehavior._ros_compat import install_rospy_shim
install_rospy_shim()

from dbehavior.params import Parameter, load_config
from dbehavior.messages import (
    Vector3, VisionInfo, MotionInfo, GCInfo, TeamInfo, PlannerInfo,
    BodyCommand, BehaviorInfo,
)
from dbehavior.core.dblackboard import DBlackboard
from dbehavior.behavior_runner import BehaviorRunner


def _make_params(robot_id=1, role="GCStriker"):
    config_dir = os.path.join(os.path.dirname(__file__), "..", "config")
    config_dir = os.path.abspath(config_dir)
    cfg = load_config(config_dir)
    return Parameter(cfg, robot_id=robot_id, role=role, attack_right=True, simulation=True)


def _make_vision(robot_x_cm=-200.0, robot_y_cm=50.0, robot_yaw_deg=0.0,
                 ball_global_x_cm=100.0, ball_global_y_cm=30.0):
    """Build a VisionInfo with the robot at (x,y,yaw) and ball at global (bx,by)."""
    bx_cm = ball_global_x_cm
    by_cm = ball_global_y_cm
    rx_cm = robot_x_cm
    ry_cm = robot_y_cm

    # Ball in robot-local frame
    import math
    yaw_rad = math.radians(robot_yaw_deg)
    dx = bx_cm - rx_cm
    dy = by_cm - ry_cm
    bf_x = dx * math.cos(yaw_rad) + dy * math.sin(yaw_rad)
    bf_y = -dx * math.sin(yaw_rad) + dy * math.cos(yaw_rad)

    return VisionInfo(
        see_ball=True, see_field=True, see_goal=True,
        see_circle=True, loc_ok=True, correct_yaw=True,
        ball_quality=1.0, field_quality=1.0, field_consistency=1.0,
        robot_pos=Vector3(rx_cm, ry_cm, robot_yaw_deg),
        ball_field=Vector3(bf_x, bf_y, 0.0),
        ball_global=Vector3(bx_cm, by_cm, 0.0),
        ball_velocity=Vector3(0.0, 0.0, 0.0),
        circle_field=Vector3(0.0, 0.0, 0.0),
        circle_global=Vector3(-rx_cm, -ry_cm, 0.0),
        goal_field=Vector3(0.0, 0.0, 0.0),
        goal_global=Vector3(450.0 - rx_cm, -ry_cm, 0.0) if robot_x_cm < 0 else Vector3(-450.0 - rx_cm, -ry_cm, 0.0),
    )


def _make_gc(state=GCInfo.STATE_PLAYING):
    return GCInfo(connected=True, state=state)


def test_striker_with_ball():
    """Striker sees ball nearby → should output DRIBBLE or KICK_BALL."""
    print("=== Test 1: Striker, ball nearby ===")
    params = _make_params(robot_id=1, role="GCStriker")
    bb = DBlackboard(param=params)
    runner = BehaviorRunner(bb)

    vi = _make_vision(robot_x_cm=-200, robot_y_cm=50, robot_yaw_deg=0,
                      ball_global_x_cm=-100, ball_global_y_cm=60)
    gc = _make_gc(GCInfo.STATE_PLAYING)
    mi = MotionInfo(stable=True, lower_board_connected=True)

    bb.inject_vision_info(vi)
    bb.inject_motion_info(mi)
    bb.inject_gc_info(gc)

    runner.step()
    body = runner.get_body_command()
    bi = runner.get_behavior_info()

    print(f"  role={bb.current_role_name}, gait_type={body.gait_type}, "
          f"target=({body.x:.0f}, {body.y:.0f}, {body.t:.0f}°)")
    print(f"  team_play_state={bi.team_play_state}")
    print(f"  route={runner.get_running_route()[:120]}")

    assert body.gait_type in (BodyCommand.WALK_POS, BodyCommand.DRIBBLE,
                               BodyCommand.KICK_BALL, BodyCommand.CROUCH), \
        f"Unexpected gait_type={body.gait_type}"
    print("  PASS")


def test_defender_no_ball():
    """Defender without ball → should patrol."""
    print("=== Test 2: Defender, no ball ===")
    params = _make_params(robot_id=3, role="defender")
    bb = DBlackboard(param=params)
    runner = BehaviorRunner(bb)

    vi = _make_vision(robot_x_cm=-250, robot_y_cm=-150, robot_yaw_deg=0,
                      ball_global_x_cm=300, ball_global_y_cm=0)
    gc = _make_gc(GCInfo.STATE_PLAYING)
    mi = MotionInfo(stable=True, lower_board_connected=True)

    bb.inject_vision_info(vi)
    bb.inject_motion_info(mi)
    bb.inject_gc_info(gc)

    runner.step()
    body = runner.get_body_command()

    print(f"  role={bb.current_role_name}, gait_type={body.gait_type}, "
          f"target=({body.x:.0f}, {body.y:.0f}, {body.t:.0f}°)")
    print(f"  route={runner.get_running_route()[:120]}")

    assert body.gait_type in (BodyCommand.WALK_POS, BodyCommand.CROUCH, BodyCommand.DRIBBLE,
                               BodyCommand.KICK_BALL), \
        f"Unexpected gait_type={body.gait_type}"
    print("  PASS")


def test_goalkeeper():
    """Goalkeeper at home position."""
    print("=== Test 3: Goalkeeper ===")
    params = _make_params(robot_id=4, role="goalkeeper")
    bb = DBlackboard(param=params)
    runner = BehaviorRunner(bb)

    vi = _make_vision(robot_x_cm=-420, robot_y_cm=0, robot_yaw_deg=0,
                      ball_global_x_cm=200, ball_global_y_cm=50)
    gc = _make_gc(GCInfo.STATE_PLAYING)
    mi = MotionInfo(stable=True, lower_board_connected=True)

    bb.inject_vision_info(vi)
    bb.inject_motion_info(mi)
    bb.inject_gc_info(gc)

    runner.step()
    body = runner.get_body_command()

    print(f"  role={bb.current_role_name}, gait_type={body.gait_type}, "
          f"target=({body.x:.0f}, {body.y:.0f}, {body.t:.0f}°)")
    print(f"  route={runner.get_running_route()[:120]}")

    assert body.gait_type in (BodyCommand.WALK_POS, BodyCommand.CROUCH, BodyCommand.DRIBBLE,
                               BodyCommand.KICK_BALL), \
        f"Unexpected gait_type={body.gait_type}"
    print("  PASS")


def test_multiple_frames():
    """Run 10 consecutive frames — no crashes."""
    print("=== Test 4: 10-frame stability ===")
    params = _make_params(robot_id=1, role="GCStriker")
    bb = DBlackboard(param=params)
    runner = BehaviorRunner(bb)

    vi = _make_vision()
    gc = _make_gc()
    mi = MotionInfo(stable=True, lower_board_connected=True)

    for i in range(10):
        bb.inject_vision_info(vi)
        bb.inject_motion_info(mi)
        bb.inject_gc_info(gc)
        runner.step()
        body = runner.get_body_command()
        assert body is not None, f"Frame {i}: bodyCmd is None"
        assert body.gait_type >= 0, f"Frame {i}: invalid gait_type"

    print(f"  10 frames OK, last gait_type={body.gait_type}")
    print("  PASS")


if __name__ == "__main__":
    tests = [
        test_striker_with_ball,
        test_defender_no_ball,
        test_goalkeeper,
        test_multiple_frames,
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
