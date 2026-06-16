from __future__ import annotations

from math import fabs, atan2, degrees, sqrt

import rospy

from dbehavior.btree.branch import Parallel, DynamicGuardSelector, GuardSelector, GuardSequence
from dbehavior.btree.core import Status
from dbehavior.btree.decorator import Invert
from dbehavior.btree.leaf import BallSeen, TeamBallSeen
from dbehavior.core import Skill
from dbehavior.skill import TrackBall, SeekBall
from dbehavior.util import VecPos
from dbehavior.util.mathutil import get_dis
from dmsgs.msg import BehaviorInfo


class ShadowStrikerBrain(Skill):
    """
    计算影子前锋的支援位置，写入 bb.attack_target。

    站位逻辑：
      - X：ball_global.x + config['support_x_offset']。
        默认在球的斜后方，避免和前锋挤在同一路线上。
      - Y：在多个候选接应点中评分，优先选择传球线路干净、远离对手的弱侧空当。
      - Z（yaw）：动态计算，每帧根据机器人当前位置面向球。
        保证移动过程永远不背对球，无论机器人、球、目标点的相对关系如何。

    参数从 role.yml -> shadow_striker 读取。
    """

    def __init__(self, bb):
        super(ShadowStrikerBrain, self).__init__(bb)
        self.support_x_offset = int(
            bb.param.get_role_param('shadow_striker', 'support_x_offset') or 0)
        self.support_y_coeff = float(
            bb.param.get_role_param('shadow_striker', 'support_y_coeff') or 0.3)
        self.support_y_min_sep = float(
            bb.param.get_role_param('shadow_striker', 'support_y_min_sep') or 50)

    def execute(self):
        bb = self.bb
        see_ball = bb.vision_info.see_ball or bb.team_ball_seen

        if see_ball:
            # 优先用本机球位置，其次用队友观测
            if bb.ball_global is not None:
                bx = bb.ball_global.x
                by = bb.ball_global.y
            elif bb.team_ball_global is not None:
                tv = bb.team_ball_global
                bx = tv.x if hasattr(tv, 'x') else tv[0]
                by = tv.y if hasattr(tv, 'y') else tv[1]
            else:
                bx, by = 0, 0

            obstacles = self._opponent_positions(bb)
            target_x, target_y, score, lane_clearance = self._select_support_point(
                bb, bx, by, obstacles)

            # 动态 yaw：从机器人当前位置面向球，而非终态
            # 这保证无论机器人在哪、目标在哪，移动过程永远面朝球
            robot_pos = VecPos.from_vector3(bb.vision_info.robot_pos)
            target_z = degrees(atan2(by - robot_pos.y, bx - robot_pos.x))

            bb.attack_target = VecPos(target_x, target_y, target_z)
            self._update_receive_lock(bb, bb.attack_target, robot_pos)

            rospy.logerr_throttle(
                1.0,
                '[ShadowStrikerBrain] ball=(%.0f, %.0f) target=(%.0f, %.0f, %.0f) '
                'score=%.1f lane_clear=%.0f opponents=%d receive=%d',
                bx, by, target_x, target_y, target_z, score,
                lane_clearance, len(obstacles),
                int(bool(getattr(bb, 'shadow_receive_active', False))))
        else:
            # 无球视野：中场待命，默认朝向与攻击方向一致
            default_z = 0 if bb.param.attack_right else 180
            bb.attack_target = VecPos(0, 0, default_z)
            rospy.logerr_throttle(
                1.0,
                '[ShadowStrikerBrain] no ball seen, target=(0, 0, %.0f)', default_z)
            bb.shadow_receive_active = False

        bb.kick_enabled = True
        return Status.RUNNING

    def _select_support_point(self, bb, bx, by, obstacles):
        weak_side = -1 if by >= 0 else 1
        if fabs(by) < self.support_y_min_sep * 0.5:
            weak_side = 1 if getattr(bb, 'id', 0) % 2 == 0 else -1

        sep = max(self.support_y_min_sep, 80.0)
        base_x = bx + self.support_x_offset
        receive_point = self._planned_receive_point(bb, bx, by)
        context = getattr(bb, 'team_strategy_context', None)
        if context == 'ATTACK' and receive_point is not None:
            candidates = [
                (receive_point.x, receive_point.y),
                (receive_point.x - 30.0, receive_point.y + weak_side * 45.0),
                (receive_point.x - 30.0, receive_point.y - weak_side * 45.0),
                (receive_point.x - 80.0, weak_side * max(sep, fabs(by) * 0.55)),
                (bx + (1.0 if bb.param.attack_right else -1.0) * 180.0,
                 weak_side * max(sep * 1.10, fabs(by) * 0.45)),
            ]
        else:
            candidates = [
                (base_x, weak_side * max(sep, fabs(by) * 0.55)),
                (base_x - 40.0, weak_side * max(sep * 1.25, fabs(by) * 0.70)),
                (bx - 130.0, weak_side * sep),
                (bx + 20.0, weak_side * max(sep * 1.10, fabs(by) * 0.45)),
                (base_x, -by * self.support_y_coeff),
            ]
        if receive_point is not None:
            candidates.insert(0, (receive_point.x, receive_point.y))
        team_target = getattr(bb, 'team_strategy_target', None)
        if team_target is not None and context != 'ATTACK':
            candidates.append((float(team_target.x), float(team_target.y)))

        field_x = max(float(getattr(bb.param, 'field_length', 1100.0)) * 0.5 - 50.0, 450.0)
        field_y = max(float(getattr(bb.param, 'field_width', 600.0)) * 0.5 - 40.0, 250.0)
        clipped = [
            (
                max(-field_x, min(field_x, x)),
                max(-field_y, min(field_y, y)),
            )
            for x, y in candidates
        ]

        scored = [
            (self._support_score(bb, bx, by, x, y, obstacles, receive_point), x, y)
            for x, y in clipped
        ]
        best, target_x, target_y = max(
            scored,
            key=lambda item: (item[0][0], -fabs(item[2]), item[1]),
        )
        return target_x, target_y, best[0], best[1]

    def _support_score(self, bb, bx, by, tx, ty, obstacles, receive_point=None):
        lane_clearance = self._min_segment_clearance(bx, by, tx, ty, obstacles)
        nearest_opponent = min(
            (sqrt((tx - ox) ** 2 + (ty - oy) ** 2) for ox, oy in obstacles),
            default=250.0,
        )
        ball_sep = sqrt((tx - bx) ** 2 + (ty - by) ** 2)
        desired_sep = max(self.support_y_min_sep, 120.0)
        spacing_penalty = fabs(ball_sep - desired_sep) * 0.25

        direction = 1.0 if bb.param.attack_right else -1.0
        context = getattr(bb, 'team_strategy_context', None)
        forward_progress = max((tx - bx) * direction, 0.0)
        behind_ball = max((bx - tx) * direction, 0.0)
        if context == 'ATTACK':
            position_score = forward_progress * 0.55 - behind_ball * 0.95
        else:
            position_score = forward_progress * 0.25 - behind_ball * 0.25
        receive_bonus = 0.0
        if receive_point is not None:
            receive_dist = sqrt((tx - receive_point.x) ** 2 + (ty - receive_point.y) ** 2)
            receive_bonus = max(220.0 - receive_dist, 0.0) * 1.6

        return (
            lane_clearance * 1.7
            + nearest_opponent * 0.9
            + position_score
            + receive_bonus
            - spacing_penalty,
            lane_clearance,
        )

    def _planned_receive_point(self, bb, bx, by):
        striker_info = self._striker_info(bb)
        target = getattr(striker_info, 'attack_target', None) if striker_info is not None else None

        if target is not None:
            dx = float(target.x) - bx
            dy = float(target.y) - by
        else:
            dx = 1.0 if bb.param.attack_right else -1.0
            dy = 0.0

        context = getattr(bb, 'team_strategy_context', None)
        direction = 1.0 if bb.param.attack_right else -1.0
        if context == 'ATTACK' and dx * direction < 80.0:
            dx = direction
            dy = 0.0

        length = sqrt(dx * dx + dy * dy)
        if length < 1e-6:
            dx = 1.0 if bb.param.attack_right else -1.0
            dy = 0.0
            length = 1.0

        receive_dist = 260.0 if context == 'ATTACK' else 190.0
        return VecPos(
            bx + dx / length * receive_dist,
            by + dy / length * receive_dist,
        )

    def _striker_info(self, bb):
        for robot_id in range(1, bb.param.num_player + 1):
            if robot_id == bb.id:
                continue
            info = bb.get_team_info(robot_id)
            if info is None:
                continue
            if getattr(info, 'role', 0) == BehaviorInfo.ROLE_STRIKER:
                return info
        if getattr(bb, 'kicker_id', 0) not in (0, bb.id):
            return bb.get_team_info(bb.kicker_id)
        return None

    def _update_receive_lock(self, bb, target, robot_pos):
        previous = getattr(bb, 'shadow_receive_target', None)
        if previous is None or get_dis(previous, target) > 60.0:
            bb.shadow_receive_started = rospy.Time.now().to_sec()
        bb.shadow_receive_target = target
        bb.shadow_receive_active = True
        bb.shadow_receive_arrived = get_dis(robot_pos, target) < 55.0
        bb.set_state('assisting')

    def _opponent_positions(self, bb):
        obstacles = getattr(bb.vision_info, 'obstacles_global', []) or []
        return [
            (float(item.x), float(item.y))
            for item in obstacles
            if hasattr(item, 'x') and hasattr(item, 'y')
        ]

    @staticmethod
    def _min_segment_clearance(x1, y1, x2, y2, obstacles):
        if not obstacles:
            return 250.0
        return min(
            ShadowStrikerBrain._point_segment_distance(ox, oy, x1, y1, x2, y2)
            for ox, oy in obstacles
        )

    @staticmethod
    def _point_segment_distance(px, py, x1, y1, x2, y2):
        dx = x2 - x1
        dy = y2 - y1
        denom = dx * dx + dy * dy
        if denom <= 1e-6:
            return sqrt((px - x1) ** 2 + (py - y1) ** 2)
        t = ((px - x1) * dx + (py - y1) * dy) / denom
        t = max(0.0, min(1.0, t))
        cx = x1 + t * dx
        cy = y1 + t * dy
        return sqrt((px - cx) ** 2 + (py - cy) ** 2)


class GoToSupport(Skill):
    """走到 bb.attack_target 所在位置（只走不踢）。"""

    def execute(self):
        target = self.bb.attack_target
        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        dist = get_dis(target, robot_pos)

        rospy.logerr_throttle(
            1.0,
            '[GoToSupport] robot=(%.0f, %.0f) target=(%.0f, %.0f) dist=%.0f',
            robot_pos.x, robot_pos.y, target.x, target.y, dist)

        self.bb.behavior_info.dest = target
        self.bb.behavior_info.final_dest = target
        if self._got_dest_simple(target, dis_tol=40, angle_tol=30):
            self.crouch()
            return Status.SUCCEEDED
        else:
            self.goto_global(target)
            return Status.RUNNING


class ShadowStrike(Parallel):
    """
    影子前锋顶层并行节点。

    同时运行：
      - ShadowStrikerBrain（持续计算支援位置 → attack_target）
      - 动作选择器：
          · 球可见 → 走到支援位置 + 盯球
          · 失球   → SeekBall 找球

    影子前锋自身不执行 Attack（不踢球）。
    当调度器判定影子前锋更适合当前锋时，DynamicRoleRouter
    会自动将角色切换为 Striker 并运行 Strike 行为树。
    """

    def __init__(self, bb):
        args = (
            ShadowStrikerBrain(bb),
            DynamicGuardSelector([
                (Parallel(GoToSupport(bb), TrackBall(bb)),
                 GuardSelector(BallSeen(), TeamBallSeen())),
                (SeekBall(bb),
                 GuardSequence(Invert(BallSeen()), Invert(TeamBallSeen()))),
            ]),
        )
        super(ShadowStrike, self).__init__(*args)


# TODO: 前锋-影子前锋轮流互换身份
# 规则可能禁止同一台机器人连续多次进球。
# 思路：dplanner 统计连续进球次数，超过阈值后强制互换角色，
#       或由调度器在连续进球后给该机器人的 score 加惩罚。
