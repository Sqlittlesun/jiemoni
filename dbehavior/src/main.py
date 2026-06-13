#!/usr/bin/env python3
from __future__ import annotations

import math
import rospy
import sys
import os
import atexit

from dbehavior.core import DBlackboard
from dbehavior.util.debug_tui import DebugTUI, get_global_tui, set_global_tui
from dbehavior.util.debug_ipc import DebugBusSender
from dmsgs.msg import BodyCommand


def print_status(blackboard: DBlackboard) -> None:
    if blackboard.param.print_status:
        status_target = 'target ({:.2f},{:.2f})'.format(
            blackboard.attack_target.x,
            blackboard.attack_target.y)
        status_pose = 'robot ({:.2f},{:.2f},{:.2f}), ball({:.2f},{:.2f},{:.2f})'.format(
            blackboard.vision_info.robot_pos.x,
            blackboard.vision_info.robot_pos.y,
            blackboard.vision_info.robot_pos.z,
            blackboard.vision_info.ball_field.x,
            blackboard.vision_info.ball_field.y,
            blackboard.vision_info.ball_field.z)
        tui = get_global_tui()
        if tui is not None and tui.enabled:
            tui.push_event("STATUS", status_target)
            tui.push_event("STATUS", status_pose)
        else:
            rospy.loginfo(status_target)
            rospy.loginfo(status_pose)


def _body_mode_name(gait_type: int) -> str:
    mapping = {
        BodyCommand.CROUCH: "CROUCH",
        BodyCommand.WALK_POS: "WALK_POS",
        BodyCommand.KICK_BALL: "KICK_BALL",
        BodyCommand.DRIBBLE: "DRIBBLE",
        BodyCommand.TURN: "TURN",
    }
    return mapping.get(gait_type, str(gait_type))


def _fmt_obstacles(obs_list, max_n=3):
    """Format obstacle field-relative positions for TUI display."""
    if not obs_list:
        return "none"
    parts = []
    for i, o in enumerate(obs_list[:max_n]):
        parts.append("({:.0f},{:.0f})".format(o.x, o.y))
    rest = len(obs_list) - max_n
    if rest > 0:
        parts.append("+{}".format(rest))
    return " ".join(parts)


if __name__ == '__main__':
    # initialize ROS node
    rospy.init_node('behavior_node', log_level=rospy.INFO)
    rate = rospy.Rate(30)

    # initialize behavior
    bb = DBlackboard()
    bb.print_information()
    # bb.set_orientation(bb.start_pos.z)
    rospy.logwarn(
        "Debug cfg: tui=%s mode=%s host=%s port=%s redirect_stdio=%s",
        bb.param.debug_tui,
        bb.param.debug_tui_mode,
        bb.param.debug_tui_ipc_host,
        bb.param.debug_tui_ipc_port,
        bb.param.debug_tui_redirect_stdio,
    )

    tui = None
    if bb.param.debug_tui:
        os.environ["DBEHAVIOR_TUI"] = "1"
        os.environ["DBEHAVIOR_TUI_REFRESH_HZ"] = str(bb.param.debug_tui_refresh_hz)
        os.environ["DBEHAVIOR_TUI_MAX_EVENTS"] = str(bb.param.debug_tui_max_events)
        os.environ["DBEHAVIOR_TUI_REDIRECT_STDIO"] = "1" if bb.param.debug_tui_redirect_stdio else "0"
        mode = str(bb.param.debug_tui_mode).strip().lower()
        if mode == "ipc":
            tui = DebugBusSender(
                host=bb.param.debug_tui_ipc_host,
                port=bb.param.debug_tui_ipc_port,
                redirect_stdio=bb.param.debug_tui_redirect_stdio,
            )
            tui.start()
            tui.push_event("PING", "behavior ipc sender online")
            set_global_tui(tui)
            def _cleanup_tui():
                local_tui = get_global_tui()
                if local_tui is not None:
                    local_tui.stop()

            atexit.register(_cleanup_tui)
        else:
            tui = DebugTUI(
                max_events=bb.param.debug_tui_max_events,
                refresh_hz=bb.param.debug_tui_refresh_hz,
                redirect_stdio=bb.param.debug_tui_redirect_stdio,
                alt_screen=bb.param.debug_tui_alt_screen,
                route_rows=bb.param.debug_tui_route_rows,
                event_rows=bb.param.debug_tui_event_rows,
            )
            if tui.start():
                set_global_tui(tui)

                def _cleanup_tui():
                    local_tui = get_global_tui()
                    if local_tui is not None:
                        local_tui.stop()

                atexit.register(_cleanup_tui)
            else:
                rospy.logwarn('Debug TUI requested but unavailable (missing rich or no TTY).')

    # initialize skill
    from dbehavior.util.util import find_behavior

    # Historical note: behavior role selection here used to be static, but in
    # practice the role parameter was already being overwritten by the external
    # ZJUDANCER_ROLE environment variable in default.launch.
    cls = find_behavior('GCDynamic')
    if cls is None:
        rospy.logerr('Can not find behavior GCDynamic, fallback to static role {}'.format(
            bb.param.role))
        cls = find_behavior(bb.param.role)
    behavior = cls(bb)
    # behavior = Striker(bb)

    # run ros node
    frame = 0
    while not rospy.is_shutdown():
        try:
            if tui is not None and tui.enabled:
                robot = bb.vision_info.robot_pos
                # ball = bb.vision_info.ball_field
                # \TODO:    DEBUG
                ball = bb.vision_info.ball_global
                target = bb.attack_target
                route = ""
                routes = []
                try:
                    route = behavior.get_running_route()
                except Exception:
                    route = ""
                try:
                    routes = behavior.get_running_routes()
                except Exception:
                    routes = [route] if route else []
                body_cmd = bb.action_cmd.bodyCmd
                body_mode = ""
                body_text = ""
                if body_cmd is not None:
                    body_mode = _body_mode_name(getattr(body_cmd, "gait_type", None))
                    body_text = "x={:.1f}, y={:.1f}, t={:.1f}".format(
                        getattr(body_cmd, "x", 0.0),
                        getattr(body_cmd, "y", 0.0),
                        getattr(body_cmd, "t", 0.0),
                    )
                dest = bb.behavior_info.dest
                final_dest = bb.behavior_info.final_dest
                robot_id = os.environ.get("ZJUDANCER_ROBOTID", str(bb.id))
                tui.record_route(route)
                tui.record_routes(routes)
                # Snapshot is sampled before behavior.step(), so DynamicGC role
                # display can lag the internal assignment by one control frame.
                # 队友在线状态 + 分配器排序信息
                online_ids = [
                    rid for rid in range(1, bb.param.num_player + 1)
                    if rid != bb.id and bb.mates_online[rid - 1]
                ]
                alloc_snap = getattr(bb.role_allocator, 'last_debug_snapshot', None)
                striker_order_str = ""
                x_order_str = ""
                if alloc_snap:
                    candidates = alloc_snap.get('online', [])
                    if candidates:
                        striker_parts = ["R{}".format(c[0]) for c in candidates]
                        striker_order_str = " > ".join(striker_parts)
                        # 按 x 坐标排序
                        x_sorted = sorted(candidates, key=lambda c: c[1])
                        x_parts = ["R{}(x={:.0f})".format(c[0], c[1]) for c in x_sorted]
                        x_order_str = " > ".join(x_parts)

                # ── Landmark observations (count per type) ────────────
                features = bb.vision_info.features_field
                num_goalposts = sum(1 for f in features if f.feature == 5)
                num_lcorners = sum(1 for f in features if f.feature == 3)
                num_tintxns = sum(1 for f in features if f.feature == 1)
                num_xintxns = sum(1 for f in features if f.feature == 2)
                num_penalty = sum(1 for f in features if f.feature == 4)

                # ── Landmark positions ─────────────────────────────
                goalpost_poses = " ".join(
                    "({:.0f},{:.0f})".format(f.x, f.y)
                    for f in features if f.feature == 5)
                penalty_poses = " ".join(
                    "({:.0f},{:.0f})".format(f.x, f.y)
                    for f in features if f.feature == 4)
                goal_center = ""
                if bb.vision_info.see_goal:
                    goal_center = "({:.0f},{:.0f})".format(
                        bb.vision_info.goal_global.x,
                        bb.vision_info.goal_global.y)
                circle_pos = ""
                if bb.vision_info.see_circle:
                    cf = bb.vision_info.circle_field
                    r_z = robot.z
                    cos_yaw = math.cos(r_z)
                    sin_yaw = math.sin(r_z)
                    gx = cf.x * cos_yaw - cf.y * sin_yaw + robot.x
                    gy = cf.x * sin_yaw + cf.y * cos_yaw + robot.y
                    circle_pos = "({:.0f},{:.0f})".format(gx, gy)

                # ── Particle filter stats ──────────────────────────
                particles = bb.vision_info.particles
                pf_num = len(particles)
                pf_avg_w = pf_max_w = pf_eff_n = 0.0
                if pf_num > 0:
                    weights = [p.weight for p in particles]
                    pf_avg_w = sum(weights) / pf_num
                    pf_max_w = max(weights)
                    sum_w2 = sum(w * w for w in weights)
                    pf_eff_n = 1.0 / sum_w2 if sum_w2 > 0 else 0.0

                tui.set_snapshot(
                    robot_id=robot_id,
                    role=bb.current_role_name,
                    state=bb.behavior_info.team_play_state,
                    lower_board_lost=bb.lower_board_lost,
                    kicker_id=bb.kicker_id,
                    kicking=bb.kicking,
                    ball_seen=bb.vision_info.see_ball,
                    team_ball_seen=bb.team_ball_seen,
                    see_obstacle=bb.vision_info.see_obstacle,
                    obstacles=_fmt_obstacles(bb.vision_info.obstacles_field),
                    ball="({:.1f}, {:.1f}, {:.1f})".format(ball.x, ball.y, ball.z),
                    robot="({:.1f}, {:.1f}, {:.5f})".format(robot.x, robot.y, robot.z),
                    target="({:.1f}, {:.1f}, {:.1f})".format(target.x, target.y, target.z),
                    dest="({:.1f}, {:.1f}, {:.1f})".format(dest.x, dest.y, dest.z) if dest else "",
                    final_dest="({:.1f}, {:.1f}, {:.1f})".format(final_dest.x, final_dest.y, final_dest.z) if final_dest else "",
                    body_mode=body_mode,
                    body_cmd=body_text,
                    allocation=bb.last_allocation,
                    striker_locked=bb.striker_role_locked,
                    online_teammates=",".join(str(i) for i in online_ids),
                    striker_order=striker_order_str,
                    x_coord_order=x_order_str,
                    # GC / referee box state (WSH-style secondaryState)
                    gc_state=bb.gc_state_name(bb.gc_info.state),
                    gc_stopped=str(bb.gc_info.stopped),
                    gc_secondaryState=bb.gc_secondary_state_name(bb.gc_info.secondaryState),
                    gc_kickoff=str(bb.gc_info.kickoff),
                    gc_connected=str(bb.gc_info.connected),
                    gc_state2Freeze=str(bb.gc_info.state2Freeze),
                    gc_state2Ready=str(bb.gc_info.state2Ready),
                    gc_secondaryTime=str(bb.gc_info.secondaryTime),
                    gc_penalised=str(bb.gc_info.penalised),
                    gc_guard=bb.gc_active_guard,
                    # Observation bar: landmarks + PF + vision quality
                    features_field="",
                    pf_num=pf_num,
                    pf_avg_w=pf_avg_w,
                    pf_max_w=pf_max_w,
                    pf_eff_n=pf_eff_n,
                    loc_ok=bb.vision_info.loc_ok,
                    ball_quality=bb.vision_info.ball_quality,
                    field_quality=bb.vision_info.field_quality,
                    field_consistency=bb.vision_info.field_consistency,
                    num_goalposts=num_goalposts,
                    num_lcorners=num_lcorners,
                    num_tintxns=num_tintxns,
                    num_xintxns=num_xintxns,
                    num_penalty=num_penalty,
                    see_circle=bb.vision_info.see_circle,
                    goalpost_poses=goalpost_poses,
                    goal_center=goal_center,
                    circle_pos=circle_pos,
                    penalty_poses=penalty_poses,
                )
                # Optional custom observe examples (read-only debug channel).
                obs_count = len(bb.vision_info.obstacles_field) if hasattr(bb.vision_info, 'obstacles_field') else 0
                tui.observe_many(
                    {
                        "robot_x": "{:.1f}".format(robot.x),
                        "robot_y": "{:.1f}".format(robot.y),
                        "obstacle": "{} det".format(obs_count),
                        "ball_x": "{:.1f}".format(ball.x),
                        "ball_y": "{:.1f}".format(ball.y),
                    },
                    group="pose",
                )

            # if bb.lower_board_lost:
            if not bb.lower_board_lost:
                # print('2222222222222')
                print_status(bb)
                bb.reset()
                # print('2222222222222')
                behavior.step()
                # print('2222222222222')
                bb.publish()
                if tui is not None and tui.enabled:
                    frame += 1
                    tui.set_snapshot(
                        frame=frame,
                        state=bb.behavior_info.team_play_state,
                    )
                    tui.refresh()
            elif tui is not None and tui.enabled:
                # Keep viewer alive with heartbeat when behavior loop is gated.
                tui.refresh()
            rate.sleep()
        except KeyboardInterrupt:
            if tui is not None:
                tui.stop()
            sys.exit(0)
        # except:
        #     err_type, err_msg, _ = sys.exc_info()
        #     rospy.logerr('[{}] {}'.format(err_type.__name__, err_msg))
        #     rate.sleep()

# #!/usr/bin/env python3
# import rospy
# import sys
# import os
# import atexit

# from dbehavior.core import DBlackboard
# from dbehavior.util.debug_tui import DebugTUI, get_global_tui, set_global_tui
# from dbehavior.util.debug_ipc import DebugBusSender


# def print_status(blackboard):
#     if blackboard.param.print_status:
#         status_target = 'target ({:.2f},{:.2f})'.format(
#             blackboard.attack_target.x,
#             blackboard.attack_target.y)
#         status_pose = 'robot ({:.2f},{:.2f},{:.2f}), ball({:.2f},{:.2f},{:.2f})'.format(
#             blackboard.vision_info.robot_pos.x,
#             blackboard.vision_info.robot_pos.y,
#             blackboard.vision_info.robot_pos.z,
#             blackboard.vision_info.ball_field.x,
#             blackboard.vision_info.ball_field.y,
#             blackboard.vision_info.ball_field.z)
#         tui = get_global_tui()
#         if tui is not None and tui.enabled:
#             tui.push_event("STATUS", status_target)
#             tui.push_event("STATUS", status_pose)
#         else:
#             rospy.loginfo(status_target)
#             rospy.loginfo(status_pose)


# if __name__ == '__main__':
#     # initialize ROS node
#     rospy.init_node('behavior_node', log_level=rospy.INFO)
#     rate = rospy.Rate(30)

#     # initialize behavior
#     bb = DBlackboard()
#     bb.print_information()
#     # bb.set_orientation(bb.start_pos.z)
#     rospy.logwarn(
#         "Debug cfg: tui=%s mode=%s host=%s port=%s redirect_stdio=%s",
#         bb.param.debug_tui,
#         bb.param.debug_tui_mode,
#         bb.param.debug_tui_ipc_host,
#         bb.param.debug_tui_ipc_port,
#         bb.param.debug_tui_redirect_stdio,
#     )

#     tui = None
#     if bb.param.debug_tui:
#         os.environ["DBEHAVIOR_TUI"] = "1"
#         os.environ["DBEHAVIOR_TUI_REFRESH_HZ"] = str(bb.param.debug_tui_refresh_hz)
#         os.environ["DBEHAVIOR_TUI_MAX_EVENTS"] = str(bb.param.debug_tui_max_events)
#         os.environ["DBEHAVIOR_TUI_REDIRECT_STDIO"] = "1" if bb.param.debug_tui_redirect_stdio else "0"
#         mode = str(bb.param.debug_tui_mode).strip().lower()
#         if mode == "ipc":
#             tui = DebugBusSender(
#                 host=bb.param.debug_tui_ipc_host,
#                 port=bb.param.debug_tui_ipc_port,
#                 redirect_stdio=bb.param.debug_tui_redirect_stdio,
#             )
#             tui.start()
#             tui.push_event("PING", "behavior ipc sender online")
#             set_global_tui(tui)
#             def _cleanup_tui():
#                 local_tui = get_global_tui()
#                 if local_tui is not None:
#                     local_tui.stop()

#             atexit.register(_cleanup_tui)
#         else:
#             tui = DebugTUI(
#                 max_events=bb.param.debug_tui_max_events,
#                 refresh_hz=bb.param.debug_tui_refresh_hz,
#                 redirect_stdio=bb.param.debug_tui_redirect_stdio,
#                 alt_screen=bb.param.debug_tui_alt_screen,
#                 route_rows=bb.param.debug_tui_route_rows,
#                 event_rows=bb.param.debug_tui_event_rows,
#             )
#             if tui.start():
#                 set_global_tui(tui)

#                 def _cleanup_tui():
#                     local_tui = get_global_tui()
#                     if local_tui is not None:
#                         local_tui.stop()

#                 atexit.register(_cleanup_tui)
#             else:
#                 rospy.logwarn('Debug TUI requested but unavailable (missing rich or no TTY).')

#     # initialize skill
#     from dbehavior.util.util import find_behavior

#     cls = find_behavior(bb.param.role)
#     # cls = Striker(*)
#     behavior = cls(bb)
#     # behavior = Striker(bb)

#     # run ros node
#     frame = 0
#     while not rospy.is_shutdown():
#         try:
#             if tui is not None and tui.enabled:
#                 robot = bb.vision_info.robot_pos
#                 ball = bb.vision_info.ball_field
#                 target = bb.attack_target
#                 route = ""
#                 routes = []
#                 try:
#                     route = behavior.get_running_route()
#                 except Exception:
#                     route = ""
#                 try:
#                     routes = behavior.get_running_routes()
#                 except Exception:
#                     routes = [route] if route else []
#                 tui.record_route(route)
#                 tui.record_routes(routes)
#                 tui.set_snapshot(
#                     role=bb.param.role,
#                     state=bb.behavior_info.team_play_state,
#                     lower_board_lost=bb.lower_board_lost,
#                     kicker_id=bb.kicker_id,
#                     kicking=bb.kicking,
#                     ball_seen=bb.vision_info.see_ball,
#                     team_ball_seen=bb.team_ball_seen,
#                     ball="({:.1f}, {:.1f}, {:.1f})".format(ball.x, ball.y, ball.z),
#                     robot="({:.1f}, {:.1f}, {:.1f})".format(robot.x, robot.y, robot.z),
#                     target="({:.1f}, {:.1f}, {:.1f})".format(target.x, target.y, target.z),
#                 )
#                 # Optional custom observe examples (read-only debug channel).
#                 tui.observe_many(
#                     {
#                         "robot_x": "{:.1f}".format(robot.x),
#                         "robot_y": "{:.1f}".format(robot.y),
#                         "ball_x": "{:.1f}".format(ball.x),
#                         "ball_y": "{:.1f}".format(ball.y),
#                     },
#                     group="pose",
#                 )

#             # if bb.lower_board_lost:
#             if not bb.lower_board_lost:
#                 # print('2222222222222')
#                 print_status(bb)
#                 bb.reset()
#                 # print('2222222222222')
#                 behavior.step()
#                 # print('2222222222222')
#                 bb.publish()
#                 if tui is not None and tui.enabled:
#                     frame += 1
#                     try:
#                         route = behavior.get_running_route()
#                     except Exception:
#                         route = ""
#                     try:
#                         routes = behavior.get_running_routes()
#                     except Exception:
#                         routes = [route] if route else []
#                     tui.record_route(route)
#                     tui.record_routes(routes)
#                     tui.set_snapshot(
#                         frame=frame,
#                         state=bb.behavior_info.team_play_state,
#                     )
#                     tui.refresh()
#             elif tui is not None and tui.enabled:
#                 # Keep viewer alive with heartbeat when behavior loop is gated.
#                 tui.refresh()
#             rate.sleep()
#         except KeyboardInterrupt:
#             if tui is not None:
#                 tui.stop()
#             sys.exit(0)
#         # except:
#         #     err_type, err_msg, _ = sys.exc_info()
#         #     rospy.logerr('[{}] {}'.format(err_type.__name__, err_msg))
#         #     rate.sleep()
