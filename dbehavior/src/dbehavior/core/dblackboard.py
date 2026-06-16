# -*- coding: utf-8 -*-
from __future__ import annotations

from typing import Optional

import math
from pathlib import Path
import rospy
import sys
sys.path.append("/home/nvidia/RoboCup_Workspace/lib/devel/lib/python3/dist-packages")

from dmsgs.msg import (MotionInfo, VisionInfo, ActionCommand, BehaviorInfo,
                       GCInfo, TeamInfo, PlannerInfo)
from dmsgs.srv import (ToggleAMCL, ResetParticlePoint, ResetParticleLeftTouch,
                       ResetParticleRightTouch, ResetParticleTouchLine,
                       SetInitOrientation)
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from dbehavior.btree.core import Blackboard
from dbehavior.util import (Parameter, ActionGenerator, AttackPointSolver,
                            VecPos, Timer)
from dbehavior.util.dynamic_role import build_role_allocator
from dbehavior.util.mathutil import (Inf, abs_angle_diff, degree_between,
                                     get_magnitude, mirror)

from math import sqrt

_REPO_ROOT = Path(__file__).resolve().parents[4]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from team_strategy.role_arbitration import (
    ROLE_DEFENDER as TS_ROLE_DEFENDER,
    ROLE_GOALKEEPER as TS_ROLE_GOALKEEPER,
    ROLE_POSITION as TS_ROLE_POSITION,
    ROLE_STRIKER as TS_ROLE_STRIKER,
    ROLE_SUPPORTER as TS_ROLE_SUPPORTER,
)
from team_strategy.role_behavior import decide_behavior as team_decide_behavior
from team_strategy.plays import select_team_context
from team_strategy.types import Agent as TeamStrategyAgent
from team_strategy.types import TeamWorldModel


class _TeamStrategyDBehaviorAgent:
    def __init__(self, bb: "DBlackboard") -> None:
        self.bb = bb

    def get_config(self) -> dict:
        field_length, field_width = self.bb._team_strategy_field_size()
        return {
            "id": int(self.bb.id),
            "league": "M",
            "field_size": {"M": [field_length, field_width]},
            "formation": {
                "M": {
                    TS_ROLE_SUPPORTER: [-2.0, 1.0, 0.0],
                    TS_ROLE_DEFENDER: [-3.0, 0.0, 0.0],
                    TS_ROLE_POSITION: [-2.0, 0.0, 0.0],
                }
            },
        }

    def get_ball_distance(self) -> float:
        try:
            return get_magnitude(self.bb.ball_field) / 100.0
        except Exception:
            return Inf

    def get_ball_angle(self) -> float:
        try:
            return math.radians(degree_between(VecPos(), self.bb.ball_field))
        except Exception:
            return 0.0


class DBlackboard(Blackboard):
    """
    Special implementation of Blackboard class for humanoid project of ZJUDancer.
    """

    def __init__(self):
        super(DBlackboard, self).__init__()
        # determined actions
        self.action_cmd = ActionCommand()
        self.action_generator = ActionGenerator()
        self.timer_start = Timer()

        # information from other modules
        self.motion_info = MotionInfo()
        self.vision_info = VisionInfo()
        self.gc_info = GCInfo()
        self.behavior_info = BehaviorInfo()

        # flags and useful information
        self.attack_target = VecPos(550, 0)
        # ball memory
        self.ball_field_last = None
        self.ball_global_last = None
        self.timer_ball_lost = Timer()
        # lower board connection
        self.timer_lower_board_lost = Timer(left_shift=1)
        self.timer_lower_board_reconnected = Timer()
        # game controller
        self.gc_connection_inited = False
        self.timer_gc_lost = Timer(left_shift=9999)
        self.timer_gc_initial = Timer()
        self.timer_gc_ready = Timer()
        self.re_entry = False
        self.timer_re_entry = Timer()
        self.enemy_free_kick = False
        self.timer_gc_playing = Timer(left_shift=9999)
        self.timer_state2_normal = Timer(left_shift=9999)
        # last GCPlay guard matched (written by GCPlay.run(), read by TUI)
        self.gc_active_guard = ""
        # WSH compat: whistle / kickoff-bypass fields (unused without dwhistle)
        self.whistle_detected = False
        self.whistle_from_self = False
        self.whistle_from_teammate = 0
        self.has_handled_whistle_this_set = False
        self.timer_whistle_bypass = Timer(left_shift=9999)
        self.kickoff_bypassed = False
        self.ball_moved_detected = False
        self.start_ball_pos = None
        # kicking
        self.timer_kick_success = Timer(left_shift=9999)
        self.kicking = False
        self.target_used = True
        self.kick_strategy_output = None  # KickStrategyOutput from StrikerBrain
        # goal keeper
        self.exit_goalie_attack = False

        # team
        self.team_ball_field = None
        self.team_ball_global = None
        self.last_closest_to_ball_timestamp = 9999
        self.assist_point = None
        self.assist_timer = Timer()
        self.my_priority = False

        # motion
        self.timer_motion_re_stable = Timer(9999)
        self.motion_stable_last = False
        self.falled = False
        # yaw memory
        self.yaw_correct_last = Timer()
        # circle memory
        self.circle_field_last = None
        self.timer_circle_lost = Timer()
        # goal memory
        self.goal_field_last = None
        self.timer_goal_lost = Timer()

        # subscriber and publisher for ROS topic
        self.param = Parameter()
        self.team_info = [None] * self.param.num_player
        self.id = self.param.robot_id
        self.dynamic_role = None
        self.dynamic_role_source = 'static-fallback'
        self.current_striker_id = None   # 当前前锋的 robot_id，用于角色锁覆盖
        self.striker_role_locked = False # dplanner 盘球锁定信号
        self.dribble_phase = 0           # dplanner 盘球相位
        self.last_allocation = {}        # 上一帧全队分配结果，供 TUI 显示
        self.team_strategy_wm = None
        self.team_strategy_request = None
        self.team_strategy_context = None
        self.team_strategy_target = None
        self.shadow_receive_active = False
        self.shadow_receive_target = None
        self.shadow_receive_started = 0.0
        self.shadow_receive_arrived = False
        # 动态角色分配器在黑板初始化时就按参数构造好。
        # 后续每帧只需要调用 allocate/update 即可。
        self.role_allocator = build_role_allocator(
            self.param.dynamic_role_striker_strategy)
        self.startup_init_reached = False
        self.goal_set_reentry_pending = False
        self.has_entered_field = False  # 是否完成过直走入场的步骤（WalkOntoField）
        self.last_gc_score = None
        self.team_comm_logged = [False] * self.param.num_player
        
        if self.online_striker != 0:
            self.kicker_id = self.online_striker
        elif self.online_striker != 0:
            self.kicker_id = self.online_defender
        else:
            self.kicker_id = self.id
        self.mates_online = [False, False, False, False, False, False]
        rospy.Subscriber('/dmotion_{}/MotionInfo'.format(self.id), MotionInfo,
                         self.update_motion_info)
        rospy.Subscriber('/dvision_{}/VisionInfo'.format(self.id), VisionInfo,
                         self.update_vision_info)
        rospy.Subscriber('/dnetwork_{}/GCInfo'.format(self.id), GCInfo,
                         self.update_gc_info)
        rospy.Subscriber('/dnetwork_{}/TeamInfo'.format(self.id), TeamInfo,
                         self.update_team_info)
        rospy.Subscriber('/dnetwork_{}/Command'.format(self.id), ActionCommand,
                         self.update_command)
        rospy.Subscriber('/humanoid/ReloadBehaviorConfig', String,
                         self.reload_parameters)
        rospy.Subscriber('/dplanner_{}/PlannerInfo'.format(self.id), PlannerInfo,
                         self.update_planner_info)
        
        self.action_cmd_publisher = rospy.Publisher(
            '/dbehavior_{}/ActionCommand'.format(self.id),
            ActionCommand,
            queue_size=1)
        self.behavior_info_publisher = rospy.Publisher(
            '/dbehavior_{}/BehaviorInfo'.format(self.id),
            BehaviorInfo,
            queue_size=1)

    def print_information(self) -> None:
        rospy.logerr('========== DBEHAVIOR STARTUP ==========')
        rospy.logerr('Static role fallback: {} (pos_role: {})'.format(
            self.param.static_role, self.param.pos_role))
        rospy.logerr('Current role: {} ({})'.format(
            self.current_role_name, self.dynamic_role_source))
        # 明确打印当前 striker 评估策略，便于启动时核对配置是否生效。
        rospy.logerr('Dynamic striker strategy: {}'.format(
            self.param.dynamic_role_striker_strategy))
        rospy.logerr('Attack Right: {}'.format(self.param.attack_right))
        rospy.logerr('Startup reset mode: {}'.format(self.param.startup_reset_mode))
        rospy.logerr('Start pos (raw): {}, (mirrored): {}'.format(
            self.param.start_pos, self.start_pos))
        rospy.logerr('Startup init pos (raw): {}, (mirrored): {}'.format(
            self.param.startup_init_pos, self.startup_init_pos))
        rospy.logerr('Role init pos (role={}): {}'.format(
            self.current_role_name, self.role_init_pos))
        rospy.logerr('=======================================')
        self.draw_field_art()

    def draw_field_art(self) -> None:

        def set_pos(field_art, role='A'):
            field_art = field_art.replace(role, '■')
            all_role = ['A', 'B', 'C', 'D']
            all_role.remove(role)
            for other_role in all_role:
                field_art = field_art.replace('─ {} ─'.format(other_role),
                                              '─────')
                field_art = field_art.replace(other_role, ' ')
            return field_art

        if self.param.attack_right:
            field_art = '''
 ┌─ D ──────────── A ───┬──────────────────────┐
 ├──┐                   │                   ┌──┤
 │  │                   │                   │  │
 │  │              A    │                   │  │
 │  │                   │                   │  │
 │  │                  .│.                  │  │
 │ D│      +       B (  │  )         +      │  │
 │  │                  .│.                  │  │
 │  │                   │                   │  │
 │  │      C            │    enemy field    │  │
 │  │                   │                   │  │
 ├──┘                   │                   └──┤
 └──────── C ───── B ───┴──────────────────────┘
 '''
        else:
            field_art = '''
 ┌──────────────────────┬─── A ──────────── D ─┐
 ├──┐                   │                   ┌──┤
 │  │                   │                   │  │
 │  │                   │    A              │  │
 │  │                   │                   │  │
 │  │                  .│.                  │  │
 │  │      +         (  │  ) B       +      │D │
 │  │                  .│.                  │  │
 │  │                   │                   │  │
 │  │   enemy field     │            C      │  │
 │  │                   │                   │  │
 ├──┘                   │                   └──┤
 └──────────────────────┴─── B ───── C ────────┘
 '''
        role_name = self.current_role_name
        if role_name == 'shadow_striker':
            field_art = set_pos(field_art, 'A')
        elif role_name == 'striker':
            field_art = set_pos(field_art, 'B')
        elif role_name == 'defender':
            field_art = set_pos(field_art, 'C')
        elif role_name == 'goalkeeper':
            field_art = set_pos(field_art, 'D')

        rospy.logwarn(field_art)

    def reset(self) -> None:
        """Reset action command for new step."""
        self.action_cmd = ActionCommand()
        self.action_cmd.bodyCmd = self.action_generator.crouch()
        self.behavior_info = BehaviorInfo()
        self.behavior_info.attack_right = self.param.attack_right
        self.behavior_info.current_role = self.current_role
        self.behavior_info.time_since_last_kick = self.timer_kick_success.elapsed()

        if not self.lower_board_lost:
            self.set_state('playing')
        else:
            self.set_state('inactive')

    def publish(self) -> None:
        print("11111111")
        self.behavior_info.attack_target = self.attack_target.to_vector3()
        self.behavior_info.team_play_priority = False
        self.check_team_info()
        self.behavior_info.mates_online = self.mates_online
        self.behavior_info.striker_role_locked = self.striker_role_locked
        # print("\n\ngait type is:", self.action_cmd.bodyCmd.gait_type)
        self.action_cmd_publisher.publish(self.action_cmd)
        self.behavior_info_publisher.publish(self.behavior_info)

    def update_motion_info(self, msg):
        """
        Callback function for receiving motion info.
        :param msg: motion information
        :type msg: MotionInfo
        """
        self.motion_info = msg
        if self.lower_board_lost and self.motion_info.lower_board_connected:
            self.timer_lower_board_reconnected.restart()

            # if GCPlaying when lower board is re-connected, 
            # then it's the case of re-entry
            if (self.gc_info.connected and self.gc_info.state is GCInfo.STATE_PLAYING) or \
                    not self.gc_info.connected:
                # TODO maybe 'not self.param.gc_listened' is better
                self.re_entry = True
                self.timer_re_entry.restart()
            else:
                self.re_entry = False

        if self.motion_info.lower_board_connected or self.param.simulation:
            self.timer_lower_board_lost.restart()

        if not self.motion_info.stable:
            # Cancel ball handling state when fall down
            self.set_state('searching')
            self.timer_motion_re_stable.restart()

        if self.motion_info.status == MotionInfo.KICKING:
            self.kicking = True
        else:
            if self.kicking:
                self.timer_kick_success.restart()
            self.kicking = False

    def update_planner_info(self, msg):
        """
        Callback for dplanner state (striker role lock signal).
        :param msg: PlannerInfo
        """
        self.striker_role_locked = msg.striker_role_locked
        self.dribble_phase = msg.dribble_phase

    def update_vision_info(self, msg):
        """
        Callback function for receiving vision info.
        :param msg: vision information
        :type msg: VisionInfo
        """
        self.vision_info = msg
        if self.vision_info.see_ball:
            self.ball_field_last = VecPos.from_vector3(
                self.vision_info.ball_field)
            self.ball_global_last = VecPos.from_vector3(
                self.vision_info.ball_global)
            self.timer_ball_lost.restart()

        if self.vision_info.see_circle:
            self.circle_field_last = VecPos.from_vector3(
                self.vision_info.circle_field)
            self.timer_circle_lost.restart()

        if self.vision_info.see_goal:
            self.goal_field_last = VecPos(self.vision_info.goal_field.x, self.vision_info.goal_field.y)
            self.timer_goal_lost.restart()
        
        if self.vision_info.correct_yaw:
            self.yaw_correct_last.restart()

        # rospy.logerr_throttle(
        #     1.0,
        #     '[LocObs][R%d] see: ball=%d fld=%d line=%d cir=%d cor=%d goal=%d '
        #     'ball_fld=(%.0f %.0f %.0f) ball_gbl=(%.0f %.0f %.0f) '
        #     'ball_q=%.2f fld_q=%.2f',
        #     self.id,
        #     int(self.vision_info.see_ball),
        #     int(self.vision_info.see_field),
        #     int(self.vision_info.see_line),
        #     int(self.vision_info.see_circle),
        #     int(self.vision_info.see_corner),
        #     int(self.vision_info.see_goal),
        #     self.vision_info.ball_field.x,
        #     self.vision_info.ball_field.y,
        #     self.vision_info.ball_field.z,
        #     self.vision_info.ball_global.x,
        #     self.vision_info.ball_global.y,
        #     self.vision_info.ball_global.z,
        #     self.vision_info.ball_quality,
        #     self.vision_info.field_quality)

    def announce_ball_handling(self):
        # TODO(daiz): Keep priority until kick or fall down?
        # if self.current_role is BehaviorInfo.ROLE_GOALIE and get_magnitude(self.ball_field) < 50:
        #     self.behavior_info.team_play_priority = TeamInfo.HIGH_PRIORITY
        # if self.current_role is BehaviorInfo.ROLE_GOALIE and get_magnitude(self.ball_field) < 70:
        #     self.behavior_info.team_play_priority = TeamInfo.NORMAL_PRIORITY
        # elif self.current_role is BehaviorInfo.ROLE_DEFENDER and get_magnitude(self.ball_field) < 100:
        #     self.behavior_info.team_play_priority = TeamInfo.NORMAL_PRIORITY
        # else:
        #     self.behavior_info.team_play_priority = TeamInfo.LOW_PRIORITY
        self.behavior_info.team_play_priority = self.my_priority
        # time_to_reach_ball = self.time_to_reach_ball
        # if time_to_reach_ball <= 5:
        #     self.behavior_info.team_play_priority = TeamInfo.HIGH_PRIORITY
        # elif 5 < time_to_reach_ball <= 10:
        #     self.behavior_info.team_play_priority = TeamInfo.NORMAL_PRIORITY
        # else:
        #     self.behavior_info.team_play_priority = TeamInfo.LOW_PRIORITY
        pass

    def update_gc_info(self, msg):
        """
        Callback function for receiving GC info.
        :param msg: GC information
        :type msg: GCInfo
        """
        old_gc_info = self.gc_info
        old_gc_snapshot = (
            old_gc_info.connected,
            old_gc_info.state,
            old_gc_info.secondaryState,
            old_gc_info.stopped,
            old_gc_info.kickoff,
            old_gc_info.penalised,
            old_gc_info.secondaryTime,
            old_gc_info.state2Ready,
            old_gc_info.state2Freeze,
            old_gc_info.ourScore,
            old_gc_info.enemyScore,
        )
        new_gc_snapshot = (
            msg.connected,
            msg.state,
            msg.secondaryState,
            msg.stopped,
            msg.kickoff,
            msg.penalised,
            msg.secondaryTime,
            msg.state2Ready,
            msg.state2Freeze,
            msg.ourScore,
            msg.enemyScore,
        )
        # DEBUG_RETURN_TREE_BEGIN
        # if old_gc_snapshot != new_gc_snapshot:
        #     transition_notes = []
        #     if old_gc_info.state != msg.state:
        #         transition_notes.append(
        #             'state {}->{}'.format(
        #                 self.gc_state_name(old_gc_info.state),
        #                 self.gc_state_name(msg.state)))
        #     if old_gc_info.ourScore != msg.ourScore or \
        #             old_gc_info.enemyScore != msg.enemyScore:
        #         transition_notes.append(
        #             'score {}:{}->{}:{}'.format(
        #                 old_gc_info.ourScore,
        #                 old_gc_info.enemyScore,
        #                 msg.ourScore,
        #                 msg.enemyScore))
        #     rospy.logerr(
        #         'GC update: {} -> {}{}'.format(
        #             self.describe_gc_info(old_gc_info),
        #             self.describe_gc_info(msg),
        #             transition_notes and ' [{}]'.format(', '.join(transition_notes)) or ''))
        # DEBUG_RETURN_TREE_END

        if self.gc_info.state is not GCInfo.STATE_PLAYING and \
                msg.state is GCInfo.STATE_PLAYING:
            self.on_start = True
            self.start_timer = Timer()
        # 判断上一帧是否为正常的常规比赛状态（WSH style: secondaryState == STATE2_NORMAL）
        old_is_normal = (self.gc_info.secondaryState == GCInfo.STATE2_NORMAL)
        # 判断当前帧是否为正常的常规比赛状态
        new_is_normal = (msg.secondaryState == GCInfo.STATE2_NORMAL)
        
        # 如果从非正常状态切换到了正常状态，则重启计时器
        if not old_is_normal and new_is_normal:
            self.timer_state2_normal = Timer()

        current_score = (msg.ourScore, msg.enemyScore)
        if self.last_gc_score is None:
            self.last_gc_score = current_score
        elif current_score != self.last_gc_score:
            if self.startup_init_reached:
                self.goal_set_reentry_pending = True
            self.last_gc_score = current_score
        else:
            self.last_gc_score = current_score

        # 检测裁判盒解除 penalty → 机器人被 pickup 后重新放置上场，清零入场标记。
        #
        # 判据策略 A（当前采用）：penalised True → False（解除时清零）。
        #   pickup 流程：正常 → 裁判给 penalty → 裁判解除 penalty → 重新上场
        #   解除时清零使下次 READY 时 WalkOntoField 重新触发。
        #
        # 判据策略 B（备用）：penalised False → True（刚被 penalty 时就清零）。
        #   优势是反应更快，但若 penalty 后未 pickup（如推人犯规），
        #   会导致不必要的 re-entry 直走。
        if old_gc_info.penalised and not msg.penalised:
            self.has_entered_field = False

        # 首次进入 PLAYING 时，初始入场阶段必然已经结束。
        # 防止裁判盒在 READY 阶段过早切 SET 导致 GoToInitPos 从未运行到位、
        # startup_init_reached 一直为 False 的问题。
        if msg.state == GCInfo.STATE_PLAYING and not self.startup_init_reached:
            self.startup_init_reached = True
            rospy.logerr(
                '[robot {}] startup_init_reached -> True (by PLAYING entry)'.format(
                    self.id))

        self.gc_info = msg
        if not self.gc_connection_inited:
            self.gc_connection_inited = True
        if msg.connected:
            self.timer_gc_lost.restart()
            if msg.state is GCInfo.STATE_INITIAL:
                self.timer_gc_initial.restart()
            if msg.state is GCInfo.STATE_READY:
                self.timer_gc_initial.restart()
            if msg.state is not GCInfo.STATE_PLAYING:
                self.timer_gc_playing.restart()

    def update_team_info(self, msg):
        """
        Callback function for receiving team info.
        :param msg: team information
        :type msg: TeamInfo
        """
        msg.recv_timestamp = rospy.Time.now()
        if msg.attack_right != self.param.attack_right:
            msg.dest = mirror(msg.dest)
            msg.final_dest = mirror(msg.final_dest)
            msg.attack_target = mirror(msg.attack_target)

        was_online = self.mates_online[msg.player_number - 1]
        self.mates_online[msg.player_number - 1] = True
        self.team_info[msg.player_number - 1] = msg
        if msg.player_number != self.id and not was_online:
            rospy.logwarn(
                'TeamInfo link up: robot {} is online, role={}, pos=({:.1f}, {:.1f}, {:.1f}), see_ball={}.'.format(
                    msg.player_number,
                    self.param.role_enum_to_name(msg.role),
                    msg.robot_pos.x,
                    msg.robot_pos.y,
                    msg.robot_pos.z,
                    msg.see_ball))
            self.team_comm_logged[msg.player_number - 1] = True
        if msg.kicker_id != self.id and msg.kicker_id != 0:
            self.kicker_id = msg.kicker_id
            # print('--------distance_4-----------------')
            # print(self.get_team_info(self.id).ball_field)
            # print('--------distance_2-----------------')
            # print(self.get_team_info(self.kicker_id).ball_field)
            if True:  # Keep current kicker arbitration simple for the first dynamic-role pass.
                self_info = self.get_team_info(self.id)
                kicker_info = self.get_team_info(self.kicker_id)

                if self.vision_info.see_ball:
                    ballfield1 = self.vision_info.ball_field
                    self_ball_source = 'local_vision'
                elif self_info is not None and self_info.see_ball:
                    ballfield1 = self_info.ball_field
                    self_ball_source = 'self_team_info'
                else:
                    ballfield1 = None
                    self_ball_source = 'unavailable'

                if kicker_info is not None and kicker_info.see_ball:
                    ballfield2 = kicker_info.ball_field
                    kicker_ball_source = 'team_info'
                else:
                    ballfield2 = None
                    kicker_ball_source = 'unavailable'

                if ballfield1 is None or ballfield2 is None:
                    rospy.logerr_throttle(
                        2.0,
                        'Kicker arbitration fallback: self_ball={}, kicker_ball={}, incoming_kicker_id={}, keep_kicker_id={}'.format(
                            self_ball_source,
                            kicker_ball_source,
                            msg.kicker_id,
                            self.kicker_id))
                elif get_magnitude(ballfield1) < get_magnitude(ballfield2)- 50:
                    self.kicker_id = self.id

        if self.kicker_id != self.id:
            kicker_info = self.get_team_info(self.kicker_id)
            if kicker_info is None:
                rospy.logerr_throttle(
                    2.0,
                    'Kicker arbitration fallback: robot {} has no valid TeamInfo, fallback to self {}.'.format(
                        self.kicker_id, self.id))
                self.kicker_id = self.id
            elif not kicker_info.see_ball:
                rospy.logerr_throttle(
                    2.0,
                    'Kicker arbitration fallback: robot {} TeamInfo says see_ball=False, fallback to self {}.'.format(
                        self.kicker_id, self.id))
                self.kicker_id = self.id

        self.behavior_info.kicker_id = self.kicker_id
        # rospy.logfatal("kicker_id:")
        # print(self.kicker_id)
        # rospy.logfatal("self_role:")
        # print(self.param.pos_role)
        # print(self.mates_online)

        
            

    def check_team_info(self):
        for i in range(1, 7):
            info = self.team_info[i-1]
            if info != None:
                elapsed = rospy.Time.now() - info.recv_timestamp
                if elapsed.to_sec() > self.param.teaminfo_outdated:
                    if self.mates_online[i-1] and i != self.id:
                        rospy.logwarn(
                            'TeamInfo link down: robot {} timed out after {:.2f}s.'.format(
                                i, elapsed.to_sec()))
                    self.mates_online[i-1] = False
            else:
                self.mates_online[i-1] = False

    def update_command(self, msg):

        self.action_cmd = msg

    def update_joy(self, msg):
        """
        Callback function for receiving joy signal.
        :param msg: joy signal
        :type msg: Joy
        """
        self.joy_info = msg
        if self.joy_info.buttons[7]:  # 'start' button
            # print('start')
            self.timer_joystick_started.restart()
            self.joystick_started = True
        elif self.joy_info.buttons[6]:  # 'back' button
            # print('stop')
            self.joystick_started = False

    def reload_parameters(self, msg: String) -> None:
        self.param.update()

    @staticmethod
    def gc_state_name(state: int) -> str:
        mapping = {
            GCInfo.STATE_INITIAL: 'INITIAL',
            GCInfo.STATE_READY: 'READY',
            GCInfo.STATE_SET: 'SET',
            GCInfo.STATE_PLAYING: 'PLAYING',
            GCInfo.STATE_FINISHED: 'FINISHED',
        }
        return mapping.get(state, 'UNKNOWN({})'.format(state))

    @staticmethod
    def gc_secondary_state_name(secondary: int) -> str:
        mapping = {
            GCInfo.STATE2_NORMAL: 'NORMAL',
            GCInfo.STATE2_PENALTYSHOOT: 'PENALTY_SHOOT',
            GCInfo.STATE2_OVERTIME: 'OVERTIME',
            GCInfo.STATE2_TIMEOUT: 'TIMEOUT',
            GCInfo.STATE2_DIRECT_FREEKICK: 'DIRECT_FREEKICK',
            GCInfo.STATE2_INDIRECT_FREEKICK: 'INDIRECT_FREEKICK',
            GCInfo.STATE2_PENALTYKICK: 'PENALTY_KICK',
            GCInfo.STATE2_CORNER_KICK: 'CORNER_KICK',
            GCInfo.STATE2_GOAL_KICK: 'GOAL_KICK',
            GCInfo.STATE2_THROW_IN: 'THROW_IN',
        }
        return mapping.get(secondary, 'UNKNOWN({})'.format(secondary))

    def describe_gc_info(self, info: Optional[GCInfo] = None) -> str:
        if info is None:
            info = self.gc_info
        return (
            'connected={}, state={}, secondaryState={}, stopped={}, '
            'kickoff={}, penalised={}, secondaryTime={}, state2Ready={}, '
            'state2Freeze={}, score={}:{}'
        ).format(
            info.connected,
            self.gc_state_name(info.state),
            self.gc_secondary_state_name(info.secondaryState),
            info.stopped,
            info.kickoff,
            info.penalised,
            info.secondaryTime,
            info.state2Ready,
            info.state2Freeze,
            info.ourScore,
            info.enemyScore)

    def set_dynamic_role(self, role_enum: int, source: str = 'allocator') -> None:
        if role_enum is None:
            return
        if self.dynamic_role != role_enum:
            rospy.logerr('Dynamic role change: {} -> {} ({})'.format(
                self.current_role_name,
                self.param.role_enum_to_name(role_enum),
                source))
        self.dynamic_role = role_enum
        self.dynamic_role_source = source

    def log_dynamic_role_observation(self, next_role: int) -> None:
        # 角色真的发生切换时，把分配器上一帧的排序结果和分数打印出来，
        # 方便排查“为什么这台机器人变成 striker/defender”。
        snapshot = getattr(self.role_allocator, 'last_debug_snapshot', None)
        if not snapshot:
            rospy.logerr(
                'Dynamic role observation unavailable before transition {} -> {}.'.format(
                    self.current_role_name,
                    self.param.role_enum_to_name(next_role)))
            return

        sorted_online = snapshot.get('online', [])
        allocation = snapshot.get('allocation', {})
        # candidate_scores 保存的是“原始候选人 -> 分数”的映射；
        # online 保存的是“最终排序后的候选人列表”。
        candidate_scores = snapshot.get('candidate_scores', {})
        robot_lines = []
        for robot_id, pos_x, pos_y, source, attack_right, score in sorted_online:
            assigned_role = self.param.role_enum_to_name(
                allocation.get(robot_id, BehaviorInfo.ROLE_OTHER))
            robot_lines.append(
                '#{} x={:.1f} y={:.1f} src={} ar={} score={:.3f} -> {}'.format(
                    robot_id,
                    pos_x,
                    pos_y,
                    source,
                    attack_right,
                    candidate_scores.get(robot_id, score),
                    assigned_role))

        role_order_names = [
            self.param.role_enum_to_name(role_enum)
            for role_enum in snapshot.get('role_order', [])
        ]

        rospy.logerr(
            'Dynamic role observation before transition {} -> {}: attack_right={}, strategy={}, role_order={}, sorted={}'.format(
                self.current_role_name,
                self.param.role_enum_to_name(next_role),
                snapshot.get('attack_right'),
                snapshot.get('striker_strategy'),
                role_order_names,
                ' | '.join(robot_lines)))

    def update_dynamic_role(self) -> int:
        # 所有机器人走相同路径：从 TeamInfo 检测是否有锁定前锋
        # 有 → 分配排除锁定前锋，只分配其余角色给其余机器人
        # 无 → 正常分配所有角色
        if self.role_allocator is None:
            return self.current_role

        locked_striker_id = None
        # \TODO:    底下这段代码是什么意思？
        for robot_id in range(1, self.param.num_player + 1):
            info = self.get_team_info(robot_id)
            if (info is not None
                    and getattr(info, 'striker_role_locked', False)
                    and getattr(info, 'role', 0) == BehaviorInfo.ROLE_STRIKER):
                locked_striker_id = robot_id
                break
        if locked_striker_id is None and self.striker_role_locked \
                and self.current_role == BehaviorInfo.ROLE_STRIKER:
            locked_striker_id = self.id

        if locked_striker_id is not None:
            allocation = self.role_allocator.allocate(self, exclude_robot_id=locked_striker_id)
        else:
            allocation = self.role_allocator.allocate(self)

        if not allocation:
            rospy.logerr_throttle(
                5.0,
                'Dynamic role allocator returned empty allocation. Keep role {}.'.format(
                    self.current_role_name))
            return self.current_role

        # 锁定前锋不在分配结果中，其所属机器人自然跳过
        if self.id not in allocation:
            return self.current_role

        next_role = allocation[self.id]
        if self._should_hold_shadow_receiver(next_role):
            next_role = self.current_role
        if next_role != self.current_role:
            self.log_dynamic_role_observation(next_role)
        self.set_dynamic_role(
            next_role,
            source=getattr(self.role_allocator, 'name', 'allocator'))

        self.last_allocation = dict(allocation)
        return self.current_role

    def _should_hold_shadow_receiver(self, next_role: int) -> bool:
        if self.current_role != BehaviorInfo.ROLE_SHADOW_STRIKER:
            return False
        if next_role != BehaviorInfo.ROLE_STRIKER:
            return False
        if not self.shadow_receive_active or self.shadow_receive_target is None:
            return False

        now = rospy.Time.now().to_sec()
        if now - float(self.shadow_receive_started or 0.0) > 6.0:
            return False

        try:
            if get_magnitude(self.ball_field) < 95.0:
                return False
        except Exception:
            pass

        rospy.logerr_throttle(
            1.0,
            '[TeamStrategyBridge] hold shadow_striker while receiving target=({:.0f},{:.0f})'.format(
                self.shadow_receive_target.x,
                self.shadow_receive_target.y))
        return True

    def update_team_strategy_request(self) -> None:
        try:
            wm = self._build_team_strategy_world_model()
            role = self._team_strategy_role_name()
            request = team_decide_behavior(_TeamStrategyDBehaviorAgent(self), wm, role)
            field_length, field_width = self._team_strategy_field_size()

            self.team_strategy_wm = wm
            self.team_strategy_request = request
            self.team_strategy_context = select_team_context(wm, field_length, field_width)
            self.team_strategy_target = None
            if request.target_xy is not None:
                self.team_strategy_target = VecPos(
                    float(request.target_xy[0]) * 100.0,
                    float(request.target_xy[1]) * 100.0,
                    float(request.target_yaw or 0.0),
                )

            rospy.logerr_throttle(
                2.0,
                '[TeamStrategyBridge] role={} context={} skill={} target={}'.format(
                    self.current_role_name,
                    self.team_strategy_context,
                    request.skill,
                    self.team_strategy_target))
        except Exception as exc:
            self.team_strategy_wm = None
            self.team_strategy_request = None
            self.team_strategy_context = None
            self.team_strategy_target = None
            rospy.logerr_throttle(
                2.0,
                '[TeamStrategyBridge] failed: {}'.format(exc))

    def _build_team_strategy_world_model(self) -> TeamWorldModel:
        now = rospy.Time.now().to_sec()
        team_ball_xy = self._team_strategy_ball_xy()
        team_ball_valid = team_ball_xy is not None
        all_agents = []

        local_pose = self._team_strategy_self_pose()
        all_agents.append(
            TeamStrategyAgent(
                number=int(self.id),
                is_goalkeeper=self.current_role_name == 'goalkeeper',
                pose_xy=(local_pose[0], local_pose[1]),
                yaw=local_pose[2],
                sees_ball=bool(self.vision_info.see_ball),
                ball_xy=team_ball_xy,
                time_ball_last_seen=now if self.vision_info.see_ball else 0.0,
                is_upright=True,
                timestamp=now,
                role=self.current_role_name,
            ))

        seen_ids = {int(self.id)}
        for robot_id in range(1, self.param.num_player + 1):
            if robot_id in seen_ids:
                continue
            info = self.get_team_info(robot_id)
            if info is None:
                continue
            pos = info.robot_pos
            all_agents.append(
                TeamStrategyAgent(
                    number=int(robot_id),
                    is_goalkeeper=self.param.role_enum_to_name(info.role) == 'goalkeeper',
                    pose_xy=(float(pos.x) / 100.0, float(pos.y) / 100.0),
                    yaw=math.radians(float(pos.z)),
                    sees_ball=bool(info.see_ball),
                    ball_xy=(
                        float(info.ball_global.x) / 100.0,
                        float(info.ball_global.y) / 100.0,
                    ) if info.see_ball else team_ball_xy,
                    time_ball_last_seen=now if info.see_ball else 0.0,
                    is_upright=not bool(getattr(info, 'incapacitated', False)),
                    timestamp=now,
                    role=self.param.role_enum_to_name(info.role),
                ))
            seen_ids.add(robot_id)

        all_agents = sorted(all_agents, key=lambda item: item.number)
        self_agent = next(
            (item for item in all_agents if item.number == self.id),
            all_agents[0],
        )
        return TeamWorldModel(
            self_agent=self_agent,
            teammates=[item for item in all_agents if item.number != self_agent.number],
            all_agents=all_agents,
            team_ball_xy=team_ball_xy,
            team_ball_valid=team_ball_valid,
            team_ball_last_update=now if team_ball_valid else 0.0,
            game_state='STATE_PLAYING' if self.gc_info.state == GCInfo.STATE_PLAYING else str(self.gc_info.state),
            set_play=None,
        )

    def _team_strategy_role_name(self) -> str:
        mapping = {
            'striker': TS_ROLE_STRIKER,
            'shadow_striker': TS_ROLE_SUPPORTER,
            'defender': TS_ROLE_DEFENDER,
            'goalkeeper': TS_ROLE_GOALKEEPER,
        }
        return mapping.get(self.current_role_name, TS_ROLE_POSITION)

    def _team_strategy_ball_xy(self):
        try:
            if not self.see_ball:
                return None
            ball = self.ball_global
            if ball is None:
                return None
            return (float(ball.x) / 100.0, float(ball.y) / 100.0)
        except Exception:
            return None

    def _team_strategy_self_pose(self):
        pos = self.vision_info.robot_pos
        return (float(pos.x) / 100.0, float(pos.y) / 100.0, math.radians(float(pos.z)))

    def _team_strategy_field_size(self):
        return (
            max(float(getattr(self.param, 'field_length', 1100.0)) / 100.0, 1.0),
            max(float(getattr(self.param, 'field_width', 600.0)) / 100.0, 1.0),
        )


    def toggle_amcl(self) -> None:
        service_name = '/dvision_{}/toggle_amcl'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, ToggleAMCL)
            func(True)
        except rospy.ServiceException as e:
            rospy.logerr('call toggle amcl error {}'.format(e))

    def reset_particle_touch_line(self, side: int) -> None:
        service_name = '/dvision_{}/reset_particles_touch_line'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, ResetParticleTouchLine)
            func(side)
        except rospy.ServiceException as e:
            rospy.logerr('call reset particle left touch error {}'.format(e))

    def reset_particle_left_touch(self) -> None:
        service_name = '/dvision_{}/reset_particles_left_touch'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, ResetParticleLeftTouch)
            func()
        except rospy.ServiceException as e:
            rospy.logerr('call reset particle left touch error {}'.format(e))

    def reset_particle_right_touch(self) -> None:
        service_name = '/dvision_{}/reset_particles_right_touch'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, ResetParticleRightTouch)
            func()
        except rospy.ServiceException as e:
            rospy.logerr('call reset particles right touch error {}'.format(e))

    def reset_particle_point(self, point: Vector3) -> None:
        service_name = '/dvision_{}/reset_particles_point'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, ResetParticlePoint)
            func(point)
        except rospy.ServiceException as e:
            rospy.logerr('call reset particles point error {}'.format(e))

    def set_orientation(self, yaw: float) -> None:
        service_name = '/dvision_{}/reset_yaw'.format(self.id)
        rospy.wait_for_service(service_name)
        try:
            func = rospy.ServiceProxy(service_name, SetInitOrientation)
            func(yaw)
        except rospy.ServiceException as e:
            rospy.logerr('call SetOrientation error: {}'.format(e))

    @property
    def current_role(self) -> int:
        if self.dynamic_role is not None:
            return self.dynamic_role
        role = self.param.pos_role
        if role == 'striker':
            return BehaviorInfo.ROLE_STRIKER
        elif role == 'defender':
            return BehaviorInfo.ROLE_DEFENDER
        elif role == 'shadow_striker':
            return BehaviorInfo.ROLE_SHADOW_STRIKER
        elif role == 'goalkeeper':
            return BehaviorInfo.ROLE_GOALIE
        else:
            return BehaviorInfo.ROLE_OTHER

    @property
    def current_role_name(self) -> str:
        return self.param.role_enum_to_name(self.current_role)

    @property
    def start_pos(self) -> VecPos:
        dest = self.param.start_pos.copy()

        # \NOTE:    原先的机制太容易让用户误解了！
        #           这里直接统一：按队友坐标系放置！
        if not self.param.attack_right:
            # dest = dest.mirror_by_y_axis()
            dest = dest.mirror()

        return dest

    @property
    def startup_init_pos(self) -> VecPos:
        dest = self.param.startup_init_pos.copy()

        if not self.param.attack_right:
            dest = dest.mirror()

        return dest

    @property
    def role_init_pos(self) -> VecPos:
        role_name = self.current_role_name
        default_dest = self.param.get_role_vecpos(role_name, 'init_pos')
        if self.gc_info.kickoff and self.current_role in \
         [BehaviorInfo.ROLE_STRIKER, BehaviorInfo.ROLE_SHADOW_STRIKER]:
            dest = self.param.get_role_vecpos(
                role_name, 'kickoff_pos', default=default_dest)
        else:
            dest = default_dest

        if not self.param.attack_right:
            dest = dest.mirror()

        return dest

    @property
    def init_pos(self) -> VecPos:
        if not self.startup_init_reached:
            return self.startup_init_pos
        if not self.param.use_role_init_pos:
            return self.startup_init_pos
        return self.role_init_pos

    @property
    def patrol_pos_a(self) -> VecPos:
        dest = self.param.get_role_vecpos(self.current_role_name, 'patrol_pos_a')

        if not self.param.attack_right:
            dest = dest.mirror()

        return dest

    @property
    def patrol_pos_b(self) -> VecPos:
        dest = self.param.get_role_vecpos(self.current_role_name, 'patrol_pos_b')

        if not self.param.attack_right:
            dest = dest.mirror_by_y_axis()

        return dest

    @property
    def lower_board_lost(self) -> bool:
        return self.timer_lower_board_lost.elapsed() >= 1

    @property
    def lower_board_reconnected(self) -> bool:
        return self.timer_lower_board_reconnected.elapsed(
        ) <= self.param.motion_init_time

    @property
    def ball_lost(self) -> bool:
        return self.timer_ball_lost.elapsed() >= 5

    @property
    def see_ball(self) -> bool:
        return self.vision_info.see_ball or self.team_ball_seen

    @property
    def ball_lost_recent(self) -> bool:
        return self.timer_ball_lost.elapsed() <= 25

    @property
    def ball_field(self) -> VecPos:
        if self.vision_info.see_ball:
            return self.vision_info.ball_field
        else:
            # I can't see ball but my teammate can
            return self.team_ball_field

    @property
    def ball_global(self) -> VecPos:
        if self.vision_info.see_ball:
            return self.vision_info.ball_global
        else:
            return self.team_ball_global

    @property
    def team_ball_seen(self) -> bool:
        if not self.param.ball_share_enabled:
            return False
        max_dis = 1082  # diagonal length of field
        max_score = 0
        best_id = 0
        for i in range(1, self.param.num_player + 1):
            info = self.get_team_info(i)
            if info is not None and info.see_ball:
                # if the teammate has low field quality, ignore
                if info.field_quality < 0.5:  # or info.field_consistency < 0.5:
                    rospy.logerr_throttle(4,
                                          "Teammate {}: ball field low quality: {}!".format(i, info.field_quality))
                    continue
                dis = sqrt(info.ball_field.x * info.ball_field.x +
                             info.ball_field.y * info.ball_field.y)
                score = max_dis / dis
                if score > max_score:
                    max_score = score
                    best_id = i
        # print(best_id)
        if best_id == 0:
            rospy.logerr_throttle(4, "No usable ball-observation from teammate!")
            return False
        info = self.get_team_info(best_id)
        rospy.logerr_throttle(4, "Ball observation from teammate {}".format(best_id))
        self.team_ball_global = info.ball_global
        robot_pos = self.vision_info.robot_pos
        self.team_ball_field = VecPos.calc_field_position(
            self.team_ball_global, robot_pos)
        return True

    @property
    def mate_target(self):
        for robot_id in range(1, 7):
            if robot_id != self.id:
                t = self.get_team_info(robot_id)
                if t is not None:
                    if t.state is TeamInfo.BALL_HANDLING:
                        return t.attack_target
        return None

    @property
    def time_to_reach_ball(self):
        # 对外暴露的本机到球耗时估计。
        # 目前动态角色分配里的 ball-time 策略也复用了同一套估计逻辑。
        if not self.vision_info.see_ball:
            return Inf
        robot_pos = VecPos.from_vector3(self.vision_info.robot_pos)
        ball_global = VecPos.from_vector3(self.vision_info.ball_global)
        return self.estimate_robot_to_ball_time(robot_pos, ball_global, self.attack_target)

    def estimate_robot_to_ball_distance(self, robot_pos: VecPos, ball_global: VecPos) -> float:
        # 距离策略用的基础接口：欧氏距离，单位与全场坐标保持一致（当前工程里是 cm）。
        return get_magnitude(ball_global - robot_pos)

    def estimate_robot_to_ball_time(
        self,
        robot_pos: VecPos,
        ball_global: VecPos,
        attack_target: Optional[VecPos] = None,
    ) -> float:
        # 这是一个“粗估”模型，不追求精确运动学仿真，只追求排序稳定：
        # - 先转向球
        # - 再走到离球足够近的位置
        # - 最后估计朝向进攻目标还要再调整多久
        if robot_pos is None or ball_global is None:
            return Inf

        attack_target = attack_target or self.attack_target
        to_ball = ball_global - robot_pos
        if to_ball.x == 0 and to_ball.y == 0:
            return 0.0

        turn_speed = max(float(self.param.turn_speed), 1e-6)
        walk_speed = max(float(self.param.walk_speed), 1e-6)
        # close_dist:
        #   认为“已经接近到可控球范围”的距离阈值。距离球剩余这段以内时，
        #   不再继续按直线行走时间累计，近似对应 dplanner 里 close_to_ball 的作用。
        close_dist = max(float(self.param.dynamic_role_ball_close_dist), 1e-6)
        # face_ball_tol / face_goal_tol:
        #   分别表示“面向球”和“面向目标”允许的剩余角度误差。
        face_ball_tol = max(float(self.param.dynamic_role_face_ball_tolerance), 1e-6)
        face_goal_tol = max(float(self.param.dynamic_role_face_goal_tolerance), 1e-6)

        face_ball = degree_between(robot_pos, ball_global)
        face_goal = degree_between(ball_global, attack_target)
        # 转向球的时间
        turn_to_ball = abs_angle_diff(face_ball - robot_pos.z) / turn_speed
        # 走到球附近的时间；进入“close_dist”后视为已经可进入近球处理阶段。
        walk_to_ball = max(get_magnitude(to_ball) - close_dist, 0.0) / walk_speed
        # 球附近还需要再把朝向从“面球”调整到“面目标”的时间。
        turn_to_goal = max(abs_angle_diff(face_goal - face_ball) - face_goal_tol, 0.0) / turn_speed

        # 这里额外补一个面球容差项，避免完全贴边的分数抖动过大。
        # 整体上仍然是一个偏保守、偏平滑的排序指标。
        return turn_to_ball + walk_to_ball + turn_to_goal + (face_ball_tol / turn_speed)

    def get_team_info(self, robot_id: int) -> Optional[TeamInfo]:
        info = self.team_info[robot_id - 1]
        if info is None:
            return None

        elapsed = rospy.Time.now() - info.recv_timestamp
        if elapsed.to_sec() > self.param.teaminfo_outdated:
            return None

        if info.incapacitated:
            return None

        # if info.team_number != self.param.team_number:
        #     return None

        return info

    @property
    def gc_lost(self) -> bool:
        return not self.gc_info.connected and \
               self.timer_gc_lost.elapsed() >= self.param.teaminfo_outdated


    @property
    def online_mates(self):
        """
        list of online mates' id and role,
        with variable length.
        """
        mates = []
        for robot_id in range(1, 7):
            t = self.get_team_info(robot_id)
            if t is not None:
                mates.append((robot_id, t.role))

        return mates

    
    @property
    def online_striker(self):
        for t in self.online_mates:
            if t[1] == 1:
                return t[0]
        return 0  
    
    @property
    def online_strikers(self):
        strikers = []
        for t in self.online_mates:
            if t[1] == 1:
                strikers.append(t[0])
        return strikers
    
    @property
    def online_defender(self):
        for t in self.online_mates:
            if t[1] == 2:
                return t[0]
        return 0
 
    @property
    def closest_to_ball(self):
        distances = []
        
        # 遍历队员，收集距离信息
        for i in range(1, 7):
            info = self.get_team_info(i)
            if info is not None and info.see_ball:
                dis = get_magnitude(info.ball_field)
                distances.append((i, dis))     
        # 如果没有有效队员，返回 None 或其他默认值
        if not distances:
            return None
        # 找到最近队员的 ID
        best_id, shortest_dis = min(distances, key=lambda x: x[1])
        return best_id


    @property
    def mate_attacking(self):
        for robot_id in range(1, 7):
            if robot_id != self.id:
                t = self.get_team_info(robot_id)
                # FIXME(daiz): Use param instead of magic number
                # self.param.time_post_kick_tracking:
                if t is not None and t.time_since_last_kick < 1:
                    # t.state is TeamInfo.BALL_HANDLING:
                    return True
        return False

    @property
    def mate_ball_handling(self):
        if self.param.pace == True:
            return True
        else:
            return self.kicker_id != self.id
        # return True

    def set_state(self, state):
        if state == 'inactive':
            self.behavior_info.team_play_state = TeamInfo.INACTIVE
        elif state == 'initializing':
            self.behavior_info.team_play_state = TeamInfo.INITIALIZING
        elif state == 'playing':
            self.behavior_info.team_play_state = TeamInfo.PLAYING
        elif state == 'placing':
            self.behavior_info.team_play_state = TeamInfo.PLACING
        elif state == 'searching':
            self.behavior_info.team_play_state = TeamInfo.SEARCHING
        elif state == 'ball_handling':
            self.behavior_info.team_play_state = TeamInfo.BALL_HANDLING
        elif state == 'assisting':
            self.behavior_info.team_play_state = TeamInfo.ASSISTING

    @property
    def circle_lost(self):
        return self.timer_circle_lost.elapsed() >= 2

    @property
    def circle_seen(self):
        if not self.circle_field_last:
            return False
        elif self.vision_info.see_circle:
            return True
        elif not self.circle_lost:
            return True
        return False

    @property
    def goal_lost(self):
        return self.timer_goal_lost.elapsed() >= 2

    @property
    def goal_seen(self):
        if not self.goal_field_last:
            return False
        elif self.vision_info.see_goal:
            return True
        elif not self.goal_lost:
            return True
        return False
