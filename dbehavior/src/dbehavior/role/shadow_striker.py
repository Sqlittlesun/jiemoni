from __future__ import annotations

from math import fabs, atan2, degrees

import rospy

from dbehavior.btree.branch import Parallel, DynamicGuardSelector, GuardSelector, GuardSequence
from dbehavior.btree.core import Status
from dbehavior.btree.decorator import Invert
from dbehavior.btree.leaf import BallSeen, TeamBallSeen
from dbehavior.core import Skill
from dbehavior.skill import TrackBall, SeekBall
from dbehavior.util import VecPos
from dbehavior.util.mathutil import get_dis


class ShadowStrikerBrain(Skill):
    """
    计算影子前锋的支援位置，写入 bb.attack_target。

    站位逻辑：
      - X：ball_global.x + config['support_x_offset']
        （正=比球更靠前/更靠近对方球门，负=比球更靠后）
      - Y：ball_global.y * coeff 偏向中轴线，
        并与球保持最小横向间距（防碰撞）。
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

            # X：根据配置偏移
            target_x = bx + self.support_x_offset

            # Y：偏中轴线，但保持与球的最小横向间距
            raw_y = by * self.support_y_coeff
            min_sep_triggered = False
            if fabs(raw_y - by) < self.support_y_min_sep:
                min_sep_triggered = True
                if by >= 0:
                    target_y = by - self.support_y_min_sep
                else:
                    target_y = by + self.support_y_min_sep
            else:
                target_y = raw_y

            # 限幅
            field_half = 280
            target_y = max(-field_half, min(field_half, target_y))

            # 动态 yaw：从机器人当前位置面向球，而非终态
            # 这保证无论机器人在哪、目标在哪，移动过程永远面朝球
            robot_pos = VecPos.from_vector3(bb.vision_info.robot_pos)
            target_z = degrees(atan2(by - robot_pos.y, bx - robot_pos.x))

            bb.attack_target = VecPos(target_x, target_y, target_z)

            rospy.logerr_throttle(
                1.0,
                '[ShadowStrikerBrain] ball=(%.0f, %.0f) target=(%.0f, %.0f, %.0f) '
                'raw_y=%.0f coeff=%.2f min_sep=%.0f sep_trig=%d',
                bx, by, target_x, target_y, target_z, raw_y,
                self.support_y_coeff, self.support_y_min_sep, min_sep_triggered)
        else:
            # 无球视野：中场待命，默认朝向与攻击方向一致
            default_z = 0 if bb.param.attack_right else 180
            bb.attack_target = VecPos(0, 0, default_z)
            rospy.logerr_throttle(
                1.0,
                '[ShadowStrikerBrain] no ball seen, target=(0, 0, %.0f)', default_z)

        bb.kick_enabled = True
        return Status.RUNNING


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
