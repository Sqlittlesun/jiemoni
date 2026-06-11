import rospy
from dbehavior.core import Skill, Do
from dbehavior.btree.core import Status
from dbehavior.btree.branch import (Parallel, DynamicGuardSelector,
                                    GuardSelector, GuardSequence, Sequence)
from dbehavior.btree.leaf import (ReEntryLocalization, ReEntryOccurred,
                                  FarFromInitPos, BallSeen, CircleSeen,
                                  GoalSeen, GCNormalInitial, GCNormalReady,
                                  GCNormalSet, GCPenalised, GotOutOfInitPos,
                                  GotInitPos, HasEnteredField, Wait, GoalRelocalizeNeeded)
from dbehavior.btree.decorator import Invert
from dbehavior.util import VecPos, Timer
from dbehavior.util.mathutil import angle_normalization
from dbehavior.skill import (FindBall, ScanField, ScanFieldNew,
                             InitialParticles, ReinitParticles,
                             TrackCircle, TrackGoal, TurnTo,
                             TurnAround, EntryScanField, ScanFieldDown)
from dmsgs.msg import BodyCommand
import math


class Walk(Skill):
    """Common settings for walking skills."""

    def __init__(self, bb, walk_type='normal', dist_tol=20, angle_tol=15):
        """
        Initialization

        :param bb: blackboard
        :param walk_type: Type of walking
        """
        super(Walk, self).__init__(bb)
        if walk_type == 'translation':
            self.walk_type = BodyCommand.WALK_POS
        elif walk_type == 'normal':
            self.walk_type = BodyCommand.WALK_POS
        else:
            print('==================WARNNING=================\n',
                  'INVALID WALK TYPE! Using default type.')
            self.walk_type = BodyCommand.WALK_POS
        self.dist_tol = dist_tol
        self.angle_tol = angle_tol
        self.got_dest = False


class GoToInitPos(Walk):
    """Go to default position of role.

    仅用 init_pos.z 做为朝向做最终对准。
    与 GoTowardInitPos（Phase 1 面向目标直走）配合使用。
    """

    def execute(self):
        init_pos = self.bb.init_pos

        # Don't move frequently if already got dest
        if self.got_dest:
            self.dist_tol += 20
            self.angle_tol += 30

        if self._got_dest_simple(init_pos,
                                 dis_tol=self.dist_tol,
                                 angle_tol=self.angle_tol):
            if not self.bb.startup_init_reached:
                self.bb.startup_init_reached = True
                rospy.logerr(
                    '[robot {}] startup_init_reached -> True '
                    '(use_role_init_pos={})'.format(
                        self.bb.id, self.bb.param.use_role_init_pos))
            self.crouch()
            # print('go to init pos done[in GoToInitPos]')
            return Status.SUCCEEDED
        else:
            self.bb.action_cmd.bodyCmd = BodyCommand(init_pos.x, init_pos.y,
                                                     init_pos.z, self.walk_type)
            # print('going to init pos[in GoToInitPos]')
            self.bb.behavior_info.dest = init_pos
            self.bb.behavior_info.final_dest = init_pos

            return Status.RUNNING


class ClearReentryPending(Skill):
    """旋转重定位完成 → 清除 pending 标记，防止同一轮 READY 中再次触发 TurnAround。"""

    def execute(self):
        self.bb.goal_set_reentry_pending = False
        return Status.SUCCEEDED


class TurnAroundAbs(TurnAround):
    """转到绝对朝向角度。

    包装 TurnAround：构造时直接传绝对目标角度，on_start 时根据当前朝向
    自动算出相对增量再委托给 TurnAround 的底层机制。
    """

    def __init__(self, bb, target_angle, look_down=True, pitch=10, angle_tol=25):
        super().__init__(bb, target_angle=0, look_down=look_down, pitch=pitch, angle_tol=angle_tol)
        self._abs_target = target_angle

    def on_start(self):
        import logging
        _log = logging.getLogger("dbehavior.entry")
        self.started_angle = self.bb.vision_info.robot_pos.z
        self.TARGET_ANGLE_DELTA = angle_normalization(
            self._abs_target - self.started_angle)
        self.target_angle = self.started_angle + self.TARGET_ANGLE_DELTA
        _log.info("[TurnAroundAbs] start=%.1f abs_target=%.1f delta=%.1f target=%.1f tol=%d",
                  self.started_angle, self._abs_target,
                  self.TARGET_ANGLE_DELTA, self.target_angle, self.angle_tol)


class GoTowardInitPos(Walk):
    """面向目标方向直走，不约束最终朝向。
    距离 init_pos < APPROACH_TOL 时 SUCCEEDED。
    作为 Phase 1 与 GoToInitPos（Phase 2 精确对准）配合，
    用 Sequence 保证单向切换、避免震荡。"""

    APPROACH_TOL = 200   # cm，达到此距离后切给 GoToInitPos

    def execute(self):
        init_pos = self.bb.init_pos
        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        dx = init_pos.x - robot_pos.x
        dy = init_pos.y - robot_pos.y
        dis = math.sqrt(dx*dx + dy*dy)

        if dis < self.APPROACH_TOL:
            # print('go toward init pos done[in GoTowardInitPos]')
            self.crouch()
            return Status.SUCCEEDED

        heading = math.degrees(math.atan2(dy, dx))
        self.bb.action_cmd.bodyCmd = BodyCommand(init_pos.x, init_pos.y,
                                                 heading, self.walk_type)
        # print('going toward init pos[in GoTowardInitPos]')
        self.bb.behavior_info.dest = init_pos
        self.bb.behavior_info.final_dest = init_pos

        return Status.RUNNING


class TurnTowardInitPos(Skill):
    """原地转至大致面向 init_pos 的方向，避免一边大转身一边回场。
    角度容差 20°，超时 3 秒后强制退出（参考 ScanFieldDown 的 timeout 模式）。"""
    """
    需要确认：3s的强制退出是否生效！！！
    从之前的振荡问题来看，似乎并没有真正生效！
    """

    ANGLE_TOL = 15        # 度
    TIMEOUT = 3.0         # 秒

    def __init__(self, bb):
        super().__init__(bb)
        self._timer = Timer(self.TIMEOUT)

    def on_start(self):
        self._timer.restart()

    def execute(self):
        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        init_pos = self.bb.init_pos
        dx = init_pos.x - robot_pos.x
        dy = init_pos.y - robot_pos.y

        # 已经离回场点很近，角度跳变剧烈，跳过转向
        # 参考 GoTowardInitPos.APPROACH_TOL = 40cm
        if math.sqrt(dx*dx + dy*dy) < GoTowardInitPos.APPROACH_TOL:
            self.crouch()
            return Status.SUCCEEDED

        target_heading = math.degrees(math.atan2(dy, dx))

        # 归一化角度差至 [0, 180]
        raw_diff = target_heading - robot_pos.z
        diff = abs(((raw_diff + 180) % 360) - 180)

        if diff < self.ANGLE_TOL or self._timer.finished():
            self.crouch()
            return Status.SUCCEEDED

        self.bb.action_cmd.bodyCmd = BodyCommand(0, 0, target_heading,
                                                  BodyCommand.WALK_POS)
        self.bb.behavior_info.dest = init_pos
        return Status.RUNNING


class GoFuckPos(Skill):
    """Go to default position of role."""

    def execute(self):
        if self.get_bb().param.attack_right:
            init_pos = VecPos(130, 180, 45)
        else:
            init_pos = VecPos(-130, 180, -135)

        if self._got_dest_simple(init_pos, dis_tol=30, angle_tol=15):
            self.crouch()
            print('go to default pos done[in GoFuckPos]')
            return Status.SUCCEEDED
        else:
            self.goto_global(init_pos)
            print('going to default pos[in GoFuckPos]')
            self.bb.behavior_info.dest = init_pos
            self.bb.behavior_info.final_dest = init_pos

            return Status.RUNNING


class GoToPos(Skill):
    """Go to given position."""

    def __init__(self, bb, pos):
        super(GoToPos, self).__init__(bb)
        self.pos = pos

    def execute(self):
        pos = self.pos
        self.bb.behavior_info.dest = pos
        self.bb.behavior_info.final_dest = pos
        if self._got_dest_simple(self.pos, dis_tol=30, angle_tol=15):
            self.crouch()
            return Status.SUCCEEDED
        else:
            self.goto_global(self.pos)
            return Status.RUNNING


class _SetFlag(Skill):
    """在黑板上设置一个布尔标记，用于 skill 间的轻量通信。"""

    def __init__(self, bb, name):
        super().__init__(bb)
        self._name = name

    def on_start(self):
        import logging
        _log = logging.getLogger("dbehavior.entry")
        _log.info("[_SetFlag] setting bb.%s = True (was %s)", self._name, getattr(self.bb, self._name, None))
        setattr(self.bb, self._name, True)

    def execute(self):
        return Status.SUCCEEDED


class WalkOntoField(Skill):
    """背对边线垂直入场直走一段，走完再接 GoToInitPos 点对点导航。
    避免机器人一入场就交叉侧摆，先垂直走一趟再定位。"""

    WALK_DURATION = 1.0      # 秒
    WALK_DIST_CM = 40       # 直走总距离 40cm

    def __init__(self, bb):
        super().__init__(bb)
        self._goal = None
        self._timer = Timer(left_shift=9999)

    def on_start(self):
        import logging
        _log = logging.getLogger("dbehavior.entry")
        robot = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        # 从当前位姿沿机身前方 WALK_DIST_CM 算出全局目标点
        fwd_body = VecPos(self.WALK_DIST_CM, 0, 0)
        goal_xy = VecPos.calc_global_position(fwd_body, robot)
        self._goal = VecPos(goal_xy.x, goal_xy.y, robot.z)  # 保持当前朝向
        self._timer = Timer()
        _log.info("[WalkOntoField] on_start: robot=(%.0f,%.0f) goal=(%.0f,%.0f)",
                  robot.x, robot.y, self._goal.x, self._goal.y)

    def execute(self):
        import logging
        _log = logging.getLogger("dbehavior.entry")
        elapsed = self._timer.elapsed()
        if elapsed < self.WALK_DURATION:
            self.look_at(0, 10)   # 平视前方，覆盖之前的扫场头姿
            self.goto_global(self._goal)
            return Status.RUNNING
        self.crouch()
        _log.info("[WalkOntoField] DONE! elapsed=%.2fs -> SUCCEEDED", elapsed)
        return Status.SUCCEEDED


class InitialEntry(DynamicGuardSelector):
    """Entry at initial time for GC."""

    def __init__(self, bb):
        children = [
            (Parallel(Do(bb), FindBall(bb, look_down=True)), GCPenalised()),
            (EntryScanField(bb), GCNormalInitial()),
            (
                Sequence(
                    DynamicGuardSelector([
                        # has_entered_field=False → 首次上场 / pickup 后重新上场
                        (Sequence(
                            # pickup 后粒子滤波位置已完全偏移，重新初始化到 start_pos
                            ReinitParticles(bb),
                            WalkOntoField(bb),
                            _SetFlag(bb, 'has_entered_field'),
                        ), Invert(HasEnteredField())),
                        # has_entered_field=True → 已在场上（进球后重启），跳过直走
                        (Do(bb), None),
                    ]),
                    Wait(0.5),
                    # Step 1: 进球重定位：先转到全局180°（背离场地），
                    #          停留几秒让粒子滤波收敛，再转到全局0°
                    #          （正常面向角度，与 GoToInitPos 时的朝向一致），
                    #          保证重定位后机头朝向就是正常走回 init_pos 的方向。
                    #          使用 Sequence 保证先后顺序：
                    #          先 relocalize（或跳过）→ 再 GoToInitPos，
                    #          选择器做不到"做完A再做B"。
                    DynamicGuardSelector([
                        (Sequence(
                            # Step 1: 抬着头转到背离场地的方向
                            # 右攻：180° = 背离，左攻：0° = 背离（镜像对称）
                            TurnAroundAbs(bb,
                                          target_angle=180 if bb.param.attack_right else 0,
                                          look_down=False, angle_tol=15),
                            # Step 2: 低头扫一圈，确认脚下球/地标
                            ScanFieldDown(bb),
                            # Step 3: 保持蹲姿 + 平视前方，等待粒子滤波收敛
                            Parallel(Wait(4),
                                     # crouch 发送 BodyCmd
                                     Do(bb, cmd='crouch'),
                                     # crouch 发送 HeadCmd
                                     Do(bb, cmd='look', pitch=10, yaw=0)),
                            # Step 4: 抬着头转回正常面向角度（朝向对方球门）
                            # 无需加入这个动作，后续会自动调整yaw
                            # # 右攻：0° = 面向，左攻：180° = 面向（镜像对称）
                            # TurnAroundAbs(bb,
                            #               target_angle=0 if bb.param.attack_right else 180,
                            #               look_down=False, angle_tol=30),
                            ClearReentryPending(bb),
                        ), GoalRelocalizeNeeded()),
                        # 无操作 fallthrough：
                        # 当不需要重定位时（GoalRelocalizeNeeded=False），
                        # DynamicGuardSelector 至少需要一个 guard=True 的节点才能通过，
                        # Wait(0) 延迟0秒 → 立即 SUCCEEDED，保证透传。
                        (Wait(0), None),
                    ]),
                    Sequence(
                        TurnTowardInitPos(bb),
                        Parallel(
                            GoTowardInitPos(bb),
                            # ScanFieldNew(bb)
                            Do(bb, cmd='look', pitch=10, yaw=0),
                            # DynamicGuardSelector([
                            #     (TrackCircle(bb), CircleSeen()),
                            #     (TrackGoal(bb), GoalSeen()),
                            #     (ScanFieldNew(bb), None)])
                            ),
                        # \FIXME:   怎样让这个 TurnAroundAbs 只在真正执行GoTowardInitPos后有效？
                        #           是否可以拉一个单独的条件判断器？
                        TurnAroundAbs(bb, target_angle=0 if bb.param.attack_right else 180,
                                          look_down=False, angle_tol=35),
                        Wait(1),
                        Parallel(
                            DynamicGuardSelector(
                                [
                                    (GoToInitPos(bb),
                                    #  GotOutOfInitPos(dis_tol=10, angle_tol=10),
                                     GotOutOfInitPos(),
                                     GotInitPos(dis_tol=10))
                                ],
                                use_exit=True),
                            # DynamicGuardSelector([
                            #     (TrackCircle(bb), CircleSeen()),
                            #     (TrackGoal(bb), GoalSeen()),
                            #     (ScanFieldNew(bb), None)])
                            Do(bb, cmd='look', pitch=10, yaw=0),
                                ))),
                GCNormalReady()),
            (Parallel(Do(bb), FindBall(bb, look_down=True)),
             GuardSelector(GCNormalSet())),
            # 兜底：未被 GCPenalised/GCNormalInitial/GCNormalReady/GCNormalSet
            # 处理的未上场状态。最常见场景：pickup 后 GC 跳过 READY、直接回到
            # PLAYING，此时 has_entered_field==False 但状态相关的守卫都不匹配，
            # 走这个兜底完成粒子复位 + 直走上场。
            (Sequence(
                ReinitParticles(bb),
                WalkOntoField(bb),
                _SetFlag(bb, 'has_entered_field'),
            ), Invert(HasEnteredField())),
        ]
        super(InitialEntry, self).__init__(children)


class ReEntry(DynamicGuardSelector):
    """Re-entry for GC."""

    def __init__(self, bb):
        children = [
            (Parallel(GoToInitPos(bb), ScanField(bb)), None),
        ]
        super(ReEntry, self).__init__(children)
