from collections import deque
from math import fabs, sqrt

import rospy

from dbehavior.btree.branch import Parallel, DynamicGuardSelector, GuardSequence, GuardSelector
from dbehavior.btree.core import Status
from dbehavior.btree.decorator import Invert
from dbehavior.btree.leaf import (ConditionLeaf, LowerBoardReconnected,
                                  IMUInitialized, ReEntryOccurred,
                                  ReEntryLocalization, BallSeen, TeamBallSeen,
                                  GotInitPos, GotOutOfInitPos, GotPos,
                                  MotionReStable, Kicking)
from dbehavior.core import Skill, Role, Do
from dbehavior.skill import (PrepareIMU, ScanField, ScanFieldNew, ScanFieldDown,
                             SeekBall, FindBall, TrackBall, Attack, AttackBall,
                             InitialParticles, GoToInitPos, ScanField)
from dbehavior.util import VecPos, Timer
from dbehavior.util.mathutil import degree_between, get_magnitude, get_dis, abs_angle_diff
from dmsgs.msg import BodyCommand
from dbehavior.skill.entry import Walk
"""
Ball velocity high(in danger): Save ball.
                    (far)   Align
Ball velocity low: {
                    (align) Attack
"""


class GoalKeeper(Role):
    """
    A goalie is positioned inside the penalty box, and the last line
    of defense. It may touch the ball, and it has special protection.
    """

    def __init__(self, bb):
        super(GoalKeeper, self).__init__(bb)
        # yapf: disable
        root = DynamicGuardSelector([
            (Parallel(
                PrepareIMU(bb),
                InitialParticles(bb)), LowerBoardReconnected()),
            (DynamicGuardSelector([
                (Parallel(
                    # 不用 Attack(bb) 而直接用 AttackBall(bb)：
                    # Attack 内部有 MateBallHandling guard，
                    # 队友（如 ShadowStriker）即使踢不到球也会让 bb.mate_ball_handling=True，
                    # 导致 Attack 选了 AssistBall 而站桩不动。
                    # 守门员在己方禁区时应直接清球，不受队友状态影响。
                    AttackBall(bb),
                    GoalKeeperBrain(bb)),
                 GuardSelector(BallInGoalieAttackZone(), Kicking()),
                 # exit: 锁机制——守门员一旦进入出击，只要 dplanner 还在盘球
                 # 阶段（phase 1~4），就锁定出击状态，不因球位置变化退出。
                 # 仅当看不到球 或 dplanner phase=0（盘球结束=完成/丢球）时解锁。
                 # 彻底消除定位漂移导致的进攻↔后撤振荡。
                 KeeperAttackLockedExitCondition()),
                (Parallel(
                    TrackBall(bb, speed=1),
                    GoalKeeperStayHome(bb)), None, None)
            ], use_exit=True), BallSeen()),
            (Parallel(
                GoalKeeperScan(bb),
                GoalKeeperStayHome(bb)), None)
        ])
        # yapf: enable
        self.add_child(root)


class GoalKeeperBase():
    """
    A goal keeper is positioned inside the penalty zone, and the last line
    of defense. It may touch the ball, and it has special protection.
    """

    def __init__(self):
        self.get_attr()
        # super(GoalKeeperBase, self).__init__(bb)

    def get_attr(self):
        # if ball in margin position regarding to goal area, then attack [cm]
        self.attack_margin = VecPos(50, 130)
        # attack margin hysteresis (value added to attack margin) [cm]
        self.attack_margin_hys = VecPos(25, 15)

        self.home_pos = None
        # distance to goal line for waiting [cm]
        self.home_x = 50
        self.home_y = 0
        # distance to home position acceptable for waiting
        # (in front of home_x line) [cm]
        self.home_dis_max = 50
        self.home_angle_max = 30
        # hysteresis distance to home position acceptable for waiting [cm]
        self.home_dis_max_hys = 50
        self.home_angle_max_hys = 25

        # length of the buffer used to smooth next state change
        self.next_state_size = 5
        self.next_state = deque(maxlen=self.next_state_size)

        # ignore ball if ball is out of this position [cm]
        self.ball_ignore_x = 450
        # hysteresis distance to ignore ball [cm]
        self.ball_ignore_x_hys = 50

        # consider is align is distance with optimal point is below
        # this value (is added to placer tolerance) [deg]
        self.align_tol = 10

        # Enemy's adversary maximum shoot distance [cm]
        self.kick_dis_max = 300

        # target [cm]
        self.target = VecPos()
        # target smoothing coffecient
        self.target_smoothing_coff = 0.95

        # FIXME from placer
        self.margin_xy = 50

        self.state = 'start_wait'
        self.timer = Timer()
        self.home_pos = None

    def buffered_set_state(self, state):
        self.next_state.append(state)
        ok = True
        for s in self.next_state:
            if s != self.next_state[0]:
                ok = False
        if ok:
            self.state = state


class SaveBall(Skill, GoalKeeperBase):

    def __init__(self, bb):
        super(SaveBall, self).__init__(bb)
        GoalKeeperBase.__init__(self)
        self.intercept_margin = 20.0

    def _goalie_home_x(self):
        half = self.bb.param.field_length / 2.0
        if self.bb.param.attack_right:
            return -half + self.home_x
        return half - self.home_x

    def _goalie_home_z(self):
        return 0 if self.bb.param.attack_right else 180

    def _predict_intercept_target(self):
        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        ball_global = VecPos.from_vector3(self.bb.vision_info.ball_global)
        ball_velocity_field = VecPos.from_vector3(self.bb.vision_info.ball_velocity)
        ball_velocity_global = ball_velocity_field.copy()
        ball_velocity_global.rotate(robot_pos.z)

        goal_x = self._goalie_home_x()
        vx = ball_velocity_global.x

        if abs(vx) < 1e-6:
            target_y = ball_global.y
        else:
            t = (goal_x - ball_global.x) / vx
            target_y = ball_global.y if t <= 0 else ball_global.y + ball_velocity_global.y * t

        y_limit = max(0.0, self.bb.param.goal_width / 2.0 - self.intercept_margin)
        target_y = max(-y_limit, min(y_limit, target_y))
        return VecPos(goal_x, target_y, self._goalie_home_z()), ball_velocity_field, ball_velocity_global, y_limit

    # TODO: More accurate ball model
    def execute(self):
        if not self.bb.vision_info.see_ball:
            rospy.logerr_throttle(1.0, '[Goalie][SaveBall] see_ball=False')
            return Status.RUNNING

        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        ball_field = VecPos.from_vector3(self.bb.vision_info.ball_field)
        ball_global = VecPos.from_vector3(self.bb.vision_info.ball_global)
        target, ball_velocity_field, ball_velocity_global, y_limit = self._predict_intercept_target()
        self.bb.behavior_info.dest = target
        self.bb.behavior_info.final_dest = target

        dist = get_dis(target, robot_pos)
        angle_err = abs_angle_diff(target.z - robot_pos.z)
        rospy.logerr_throttle(
            0.5,
            '[Goalie][SaveBall] robot=(%.1f, %.1f, %.1f) ball_field=(%.1f, %.1f, %.1f) '
            'ball_global=(%.1f, %.1f, %.1f) ball_v_field=(%.1f, %.1f, %.1f) '
            'ball_v_global=(%.1f, %.1f, %.1f) goal_x=%.1f y_limit=%.1f target=(%.1f, %.1f, %.1f) '
            'dist=%.1f angle=%.1f',
            robot_pos.x, robot_pos.y, robot_pos.z,
            ball_field.x, ball_field.y, ball_field.z,
            ball_global.x, ball_global.y, ball_global.z,
            ball_velocity_field.x, ball_velocity_field.y, ball_velocity_field.z,
            ball_velocity_global.x, ball_velocity_global.y, ball_velocity_global.z,
            target.x, y_limit, target.x, target.y, target.z,
            dist, angle_err)

        if self._got_dest_simple(target,
                                 dis_tol=30,
                                 angle_tol=30,
                                 x_tol=20,
                                 y_tol=20):
            rospy.logerr_throttle(0.5,
                                  '[Goalie][SaveBall] at intercept -> crouch')
            self.crouch()
        else:
            rospy.logerr_throttle(0.5,
                                  '[Goalie][SaveBall] moving to intercept target')
            self.goto_global(target)
        return Status.RUNNING


class BallInDanger(ConditionLeaf):
    '''
    Save ball when it's in a high speed
    '''

    def __init__(self):
        super(BallInDanger, self).__init__()
        # Adversary acceleration for ball rolling on the grass.
        # The lower, the earlier.
        # TODO: Take it as a param and test for every field
        self.adv_acc = 70

        # Reaction time from sending command to lying down
        self.reac_time = 2

    def condition(self):
        if not self.get_bb().vision_info.see_ball:
            rospy.logerr_throttle(1.0, '[Goalie][BallInDanger] see_ball=False')
            return False
        ball_field = VecPos.from_vector3(self.get_bb().vision_info.ball_field)
        ball_velocity = VecPos.from_vector3(self.get_bb().vision_info.ball_velocity)
        ball_dist = abs(ball_field.x)

        # \TODO:    救球逻辑：暂时修改成只用 x 坐标判断
        ball_global_x = self.get_bb().ball_global.x
        result = ball_global_x < -150 if self.get_bb().param.attack_right else ball_global_x > 150
        # ball_v = ball_velocity.x
        # # if ball_v > -30:
        # if ball_v > -10:
        #     rospy.logerr_throttle(
        #         1.0,
        #         '[Goalie][BallInDanger] ball_field=(%.1f, %.1f) ball_vx=%.1f -> False',
        #         ball_field.x, ball_field.y, ball_v)
        #     return False
        # ball_v = abs(ball_v)
        # if ball_v / self.adv_acc < self.reac_time:
        #     adv_dist = ball_v**2 / (2 * self.adv_acc)
        # else:
        #     adv_dist = ball_v * self.reac_time - \
        #         self.adv_acc * self.reac_time * self.reac_time / 2
        # result = adv_dist > ball_dist
        rospy.logerr_throttle(
            1.0,
            # '[Goalie][BallInDanger] ball_field=(%.1f, %.1f) ball_vx=%.1f adv_dist=%.1f ball_dist=%.1f adv_acc=%.1f reac_time=%.1f result=%s',
            # ball_field.x, ball_field.y, ball_velocity.x, adv_dist, ball_dist,
            '[Goalie][BallInDanger] ball_field=(%.1f, %.1f) ball_vx=%.1f ball_dist=%.1f adv_acc=%.1f reac_time=%.1f result=%s',
            ball_field.x, ball_field.y, ball_velocity.x, ball_dist,
            self.adv_acc, self.reac_time, result)
        return result


class GoalKeeperScan(ScanField):

    def __init__(self, bb, timeout=1):
        super(GoalKeeperScan, self).__init__(bb, timeout=0)
        self.pitch_speed = 1
        self.gaze_plats = []
        for i in range(-75, 76, 10):
            self.gaze_plats.append(VecPos(15, i))
        for i in range(75, -76, -10):
            self.gaze_plats.append(VecPos(45, i))
        # for i in range(1, 31, 5):
        #     self.gaze_plats.append(VecPos(15 + i, 90 - 3 * i))
        # for i in range(1, 31, 5):
        #     self.gaze_plats.append(VecPos(45 - i, -3 * i))

    def execute(self):
        if self.bb.falled:
            self.bb.falled = False
            pos = len(self.gaze_plats) // 2
            self.iter = iter(self.gaze_plats)
            if self.bb.ball_field_last.y > 0:
                for _ in range(pos):
                    self.cur_plat = next(self.iter)

        ret = super(GoalKeeperScan, self).execute()
        return ret


class GoalKeeperStayHome(DynamicGuardSelector):

    def __init__(self, bb):
        children = [(GoalKeeperGoHome(bb), GotOutOfGoalKeeperHomePos(),
                     GotGoalKeeperHomePos()), (Do(bb), None, None)]
        super(GoalKeeperStayHome, self).__init__(children,
                                                 buffer_size=1,
                                                 use_exit=True)


class GoalKeeperGoHome(Walk, GoalKeeperBase):
    """Go to guard position with lateral ball tracking."""

    def __init__(self, bb):
        self.get_attr()
        # 可调参数：从 role.yml -> goalkeeper 读取，fallback 到硬编码默认值
        self.home_x = int(
            bb.param.get_role_param('goalkeeper', 'home_x') or self.home_x)
        self.home_y = int(
            bb.param.get_role_param('goalkeeper', 'home_y') or self.home_y)
        self.home_dis_max = float(
            bb.param.get_role_param('goalkeeper', 'home_dis_max') or self.home_dis_max)
        self.lateral_limit = float(
            bb.param.get_role_param('goalkeeper', 'lateral_limit') or 50)
        self.lateral_smoothing = float(
            bb.param.get_role_param('goalkeeper', 'lateral_smoothing') or 0.93)
        super(GoalKeeperGoHome, self).__init__(bb,
                                               walk_type='normal',
                                               dist_tol=30,
                                               angle_tol=30)
        self.x_tol = 20
        # self.y_tol = 30  # relaxed for lateral tracking tolerance
        self.y_tol = 20  # relaxed for lateral tracking tolerance
        self.lateral_target = 0.0    # smoothed lateral position
        rospy.logerr(
            '[Goalie][GoHome] ACTUAL_TOL dist_tol=%.1f angle_tol=%.1f x_tol=%.1f y_tol=%.1f '
            '(note: Walk.__init__ hardcodes dist_tol=10 angle_tol=10, '
            'tolerance passed via constructor is IGNORED)',
            self.dist_tol, self.angle_tol, self.x_tol, self.y_tol)

    def execute(self):
        if self.home_pos is None:
            home_x = self.bb.param.field_length / 2 - self.home_x
            if self.bb.param.attack_right:
                self.home_pos = VecPos(-home_x, self.home_y, 0)
            else:
                self.home_pos = VecPos(home_x, self.home_y, 180)

        # Lateral tracking: shift y based on ball position
        # Conservative: heavy smoothing + dead zone for localization noise
        see_ball = self.bb.vision_info.see_ball or self.bb.team_ball_seen
        self._dbg_raw_target = 0.0  # for observation log
        if see_ball and self.bb.ball_global is not None:
            bally = self.bb.ball_global.y
            # if abs(bally) < 30:
            if abs(bally) < 20:
                target_y = 0.0
            else:
                # raw_target = bally * 0.4
                raw_target = bally * 0.6
                self._dbg_raw_target = raw_target
                target_y = max(-self.lateral_limit,
                               min(self.lateral_limit, raw_target))
            self.lateral_target = self.lateral_target * self.lateral_smoothing + target_y * (1 - self.lateral_smoothing)

        self.home_pos.y = self.lateral_target

        robot_pos = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        ball_global = VecPos.from_vector3(self.bb.ball_global) if self.bb.ball_global is not None else None
        dist_to_home = get_dis(self.home_pos, robot_pos)
        angle_err = abs_angle_diff(self.home_pos.z - robot_pos.z)
        rospy.logerr_throttle(
            0.5,
            '[Goalie][GoHome] robot=(%.1f, %.1f, %.1f) ball_global=(%.1f, %.1f, %.1f) '
            'see_ball=%s team_ball_seen=%s home=(%.1f, %.1f, %.1f) lateral=%.1f '
            'walk_type=%d dist=%.1f angle=%.1f tol=(%.1f, %.1f, %.1f, %.1f)',
            robot_pos.x, robot_pos.y, robot_pos.z,
            ball_global.x if ball_global is not None else 0.0,
            ball_global.y if ball_global is not None else 0.0,
            ball_global.z if ball_global is not None else 0.0,
            self.bb.vision_info.see_ball, self.bb.team_ball_seen,
            self.home_pos.x, self.home_pos.y, self.home_pos.z,
            self.lateral_target, self.walk_type,
            dist_to_home, angle_err,
            self.dist_tol, self.angle_tol, self.x_tol, self.y_tol)

        if abs(robot_pos.y) < self.bb.param.goal_width / 2:
            self.walk_type = BodyCommand.WALK_POS

        got_home = self._got_dest_simple(self.home_pos,
                                 dis_tol=self.dist_tol,
                                 angle_tol=self.angle_tol,
                                 x_tol=self.x_tol,
                                 y_tol=self.y_tol)
        rospy.logerr_throttle(
            0.5,
            '[Goalie][GoHome] got_home=%s home=(%.1f, %.1f, %.1f)',
            got_home, self.home_pos.x, self.home_pos.y, self.home_pos.z)

        # 观测：各轴偏差分量，用于诊断 x 振荡 / yaw 漂移
        robot_xx, robot_yy, robot_zz = robot_pos.x, robot_pos.y, robot_pos.z
        dev_x = abs(self.home_pos.x - robot_xx)
        dev_y = abs(self.home_pos.y - robot_yy)
        dev_dis = get_dis(self.home_pos, robot_pos)
        dev_angle = abs_angle_diff(self.home_pos.z - robot_zz)
        ball_yy = ball_global.y if ball_global is not None else 0.0
        rospy.logerr_throttle(
            0.5,
            '[Goalie][GoHome_DEV] got=%s dev_x=%.1f/%.1f dev_y=%.1f/%.1f '
            'dev_dis=%.1f/%.1f dev_ang=%.1f/%.1f '
            'ball_y=%.1f lat_raw=%.1f lat_sm=%.1f',
            got_home,
            dev_x, self.x_tol, dev_y, self.y_tol,
            dev_dis, self.dist_tol, dev_angle, self.angle_tol,
            ball_yy, self._dbg_raw_target,
            self.lateral_target)

        if got_home:
            self.crouch()
            return Status.SUCCEEDED
        else:
            self.bb.action_cmd.bodyCmd = BodyCommand(self.home_pos.x,
                                                     self.home_pos.y,
                                                     self.home_pos.z,
                                                     self.walk_type, 0)
            self.bb.behavior_info.dest = self.home_pos
            self.bb.behavior_info.final_dest = self.home_pos
            rospy.logerr_throttle(
                0.5,
                '[Goalie][GoHome] command walk to home=(%.1f, %.1f, %.1f) walk_type=%d',
                self.home_pos.x, self.home_pos.y, self.home_pos.z,
                self.walk_type)
            return Status.RUNNING


class GotGoalKeeperHomePos(ConditionLeaf, GoalKeeperBase):

    def __init__(self):
        super(GotGoalKeeperHomePos, self).__init__()
        self.get_attr()

    def condition(self):
        """
        Check if robot is near home line

        :return: whether robot is near home with hysteresis
        :rtype: bool
        """
        if self.home_pos is None:
            home_x = self.get_bb().param.field_length / 2 - self.home_x
            if self.get_bb().param.attack_right:
                self.home_pos = VecPos(-home_x, self.home_y, 0)
            else:
                self.home_pos = VecPos(home_x, self.home_y, 180)

        robot_pos = self.get_bb().vision_info.robot_pos

        # if self.get_bb().param.attack_right:
        #     robot_x_near = robot_pos.x > self.home_pos.x
        # else:
        #     robot_x_near = robot_pos.x < self.home_pos.x
        robot_dis_near = get_dis(self.home_pos, robot_pos) <= self.home_dis_max
        robot_angle_near = fabs(robot_pos.z -
                                self.home_pos.z) < self.home_angle_max
        result = robot_dis_near and robot_angle_near
        rospy.logerr_throttle(
            1.0,
            '[Goalie][ReadyToSave] robot=(%.1f, %.1f, %.1f) home=(%.1f, %.1f, %.1f) '
            'dis=%.1f<=%.1f angle=%.1f<=%.1f result=%s',
            robot_pos.x, robot_pos.y, robot_pos.z,
            self.home_pos.x, self.home_pos.y, self.home_pos.z,
            get_dis(self.home_pos, robot_pos), self.home_dis_max,
            fabs(robot_pos.z - self.home_pos.z), self.home_angle_max, result)
        return result


class GotOutOfGoalKeeperHomePos(ConditionLeaf, GoalKeeperBase):

    def __init__(self):
        super(GotOutOfGoalKeeperHomePos, self).__init__()
        self.get_attr()

    def condition(self):
        """
        Check if robot is near home line with hysteresis

        :return: whether robot is near home with hysteresis
        :rtype: bool
        """
        if self.home_pos is None:
            home_x = self.get_bb().param.field_length / 2 - self.home_x
            if self.get_bb().param.attack_right:
                self.home_pos = VecPos(-home_x, self.home_y, 0)
            else:
                self.home_pos = VecPos(home_x, self.home_y, 180)
        robot_pos = self.get_bb().vision_info.robot_pos

        robot_dis_near = get_dis(
            self.home_pos,
            robot_pos) <= self.home_dis_max + self.home_dis_max_hys
        angle = abs_angle_diff(robot_pos.z - self.home_pos.z)
        robot_angle_near = angle < self.home_angle_max + self.home_angle_max_hys

        return not (robot_dis_near and robot_angle_near)


class GoalKeeperAlign(GoalKeeperBase):

    def execute(self):
        if not self.bb.see_ball:
            return Status.FAILED

        p = self.get_align_point(self.kick_line_center)

        if self._got_dest_simple(p):
            self.crouch()
            return Status.SUCCEEDED
        else:
            self.goto_global(p)
            return Status.RUNNING


class KeepGoal(DynamicGuardSelector):

    def __init__(self, bb):
        children = [
            # TODO: Save ball if it's too fast
            # Go to attack if ball is in the attack zone
            (Attack(bb), GuardSelector(BallInGoalieAttackZone(), Kicking()),
             GuardSequence(BallOutOfGoalieAttackZone(), Invert(Kicking()))),
            # Align to ball
            (GoalKeeperAlign(bb), None, None)
            # GuardSelector(GotGoalHomePos(), BallInGoalieAttackZone()),
            # GotOutOfGoalHomePos())
        ]
        super(KeepGoal, self).__init__(children, buffer_size=3, use_exit=True)


class GoalKeeperBrain(Skill):
    '''
    Set attack target for goalie.
    '''

    def __init__(self, bb):
        super(GoalKeeperBrain, self).__init__(bb)
        self.defend_radius = 75
        self.default_attack_target = bb.attack_target
        self.magic_y = 30
        self.clear_y = int(
            bb.param.get_role_param('goalkeeper', 'clear_y') or 150)
        if bb.param.attack_right:
            self.target = VecPos(0, 300)
        else:
            self.target = VecPos(0, -300)

    def execute(self):
        bb = self.bb

        # set default target
        bb.attack_target = self.target

        # check ball
        if not bb.see_ball:
            return Status.RUNNING

        # ball position
        bally = bb.ball_global.y

        # enable kicking
        bb.kick_enabled = True

        # 根据 attack_right 决定解围方向（正 x = 向前场，负 x = 向后场）
        forward_x = 400 if bb.param.attack_right else -400

        # set target
        if bally > 75:
            self.target = VecPos(forward_x, self.clear_y)
        elif bally < -75:
            self.target = VecPos(forward_x, -self.clear_y)
        bb.attack_target = self.target
        return Status.RUNNING


class KeepGoalLogic(Parallel):

    def __init__(self, bb):
        # args = (GoalKeeperBrain(bb), SimpleKeepGoal(bb))
        args = (
            GoalKeeperBrain(bb),
            DynamicGuardSelector([
                # See ball
                (Parallel(TrackBall(bb), KeepGoal(bb)), BallSeen()),
                # TODO: Handle TeamBallSeen()
                # Find ball if it's not in my own sight and go home
                (Parallel(FindBall(bb, look_down=True),
                          GoalKeeperGoHome(bb)), None)
            ]),
        )

        super(KeepGoalLogic, self).__init__(*args)


class SimpleKeepGoal(DynamicGuardSelector):

    def __init__(self, bb):
        children = [
            (DynamicGuardSelector([
                (Attack(bb), GuardSelector(BallSeen(), TeamBallSeen(),
                                           Kicking())),
                (SeekBall(bb), None),
            ]), BallInGoalieAttackZone(), BallOutOfGoalieAttackZone()),
            (Parallel(
                DynamicGuardSelector([(TrackBall(bb), BallSeen()),
                                      (ScanFieldDown(bb), None)]),
                GoalKeeperGoHome(bb)), GotOutOfGoalHomePos(),
             GuardSelector(BallInGoalieAttackZone(), GotGoalHomePos())),
            (TrackBall(bb), BallSeen(), None),
            (ScanFieldDown(bb), None, None),
        ]
        super(SimpleKeepGoal, self).__init__(children,
                                             buffer_size=5,
                                             use_exit=True)


class SimpleGoalKeeper(Role):

    def __init__(self, bb):
        super(SimpleGoalKeeper, self).__init__(bb)
        root = DynamicGuardSelector([(Parallel(PrepareIMU(bb),
                                               InitialParticles(bb)),
                                      LowerBoardReconnected()),
                                     (Do(bb, cmd='look'), IMUInitialized()),
                                     (ScanField(bb), ReEntryLocalization()),
                                     (ScanFieldNew(bb), MotionReStable()),
                                     (SimpleKeepGoal(bb), None)])
        self.add_child(root)


class GoalieReadyToSave(ConditionLeaf, GoalKeeperBase):
    """
    Check whether goalie pos y in goal area(Whether able to save ball)
    """

    def __init__(self):
        super(GoalieReadyToSave, self).__init__()
        self.get_attr()

    def condition(self):
        if self.home_pos is None:
            home_x = self.get_bb().param.field_length / 2 - self.home_x
            if self.get_bb().param.attack_right:
                self.home_pos = VecPos(-home_x, self.home_y, 0)
            else:
                self.home_pos = VecPos(home_x, self.home_y, 180)
        robot_pos = self.get_bb().vision_info.robot_pos
        return abs(robot_pos.y) < self.get_bb(
        ).param.goal_width / 2 and abs_angle_diff(robot_pos.z -
                                                  self.home_pos.z) < 90


class BallOutOfGoalieAttackZone(ConditionLeaf):
    """
    Check whether to ignore ball cuz ball is invisible or too far
    """

    def __init__(self):
        super(BallOutOfGoalieAttackZone, self).__init__()
        # ignore ball if ball is out of this position [cm]
        self.ball_ignore_x = 150
        # hysteresis distance to ignore ball [cm]
        self.ball_ignore_x_hys = 70

    def condition(self):
        if not self.get_bb().see_ball:
            rospy.logerr_throttle(1.0, '[Goalie][AttackZone] see_ball=False')
            return False

        ball_global = self.get_bb().ball_global
        if self.get_bb().param.attack_right:
            ball_dis_near = ball_global.x < (
                -self.get_bb().param.field_length / 2 + self.ball_ignore_x +
                self.ball_ignore_x_hys)
        else:
            ball_dis_near = ball_global.x > (
                self.get_bb().param.field_length / 2 - self.ball_ignore_x -
                self.ball_ignore_x_hys)

        result = not ball_dis_near
        rospy.logerr_throttle(
            1.0,
            '[Goalie][AttackZone] attack_right=%s ball_global=(%.1f, %.1f, %.1f) '
            'ball_dis_near=%s result=%s',
            self.get_bb().param.attack_right,
            ball_global.x, ball_global.y, ball_global.z,
            ball_dis_near, result)
        return result


class KeeperAttackLockedExitCondition(ConditionLeaf):
    """
    Lock-based exit condition for goalkeeper AttackBall branch.

    守门员一旦进入出击，只要 dplanner 还在盘球阶段（phase 1~4），
    就锁定出击状态，不因球位置变化退出（消除定位漂移导致的振荡）。

    Unlock (exit) only when:
    1. Ball not seen from vision
    2. dplanner phase dropped from 4 (push) to anything lower
       → kick completed or ball lost during committed push
    3. dplanner phase == 0 (dribble idle, only after having seen phase > 0)
    """

    def __init__(self):
        super(KeeperAttackLockedExitCondition, self).__init__()
        self._prev_phase = 0

    def condition(self):
        bb = self.get_bb()
        curr_phase = bb.dribble_phase

        # 1. 看不到球 → 解锁
        if not bb.see_ball:
            return True

        # 2. Phase 4→X：守门员已完成推球（踢出/丢球）
        if self._prev_phase == 4 and curr_phase < 4:
            self._prev_phase = curr_phase
            return True

        # 3. Phase 0（且之前见过 >0）：盘球完全结束
        if curr_phase == 0 and self._prev_phase != 0:
            self._prev_phase = curr_phase
            return True

        self._prev_phase = curr_phase
        return False


class BallInGoalieAttackZone(ConditionLeaf):

    def __init__(self):
        super(BallInGoalieAttackZone, self).__init__()
        # if ball in margin position regarding to goal area, then attack [cm]
        self.attack_margin = VecPos(50, 130)
        # attack margin hysteresis (value added to attack margin) [cm]
        self.attack_margin_hys = VecPos(25, 15)
        # Attack radius for defender
        self.attack_area = VecPos(100, 130)
        self.is_ball_near = False

    def ball_near_by(self):
        ball_field = self.get_bb().ball_field
        if not self.is_ball_near:
            if abs(ball_field.x) < self.attack_area.x and abs(
                    ball_field.y) < self.attack_area.y:
                self.is_ball_near = True
        else:
            if abs(ball_field.x
                  ) > self.attack_area.x + self.attack_margin_hys.x or abs(
                      ball_field.y
                  ) > self.attack_area.y + self.attack_margin_hys.y:
                self.is_ball_near = False

        return self.is_ball_near

    def ball_in_zone(self, xd, yd):
        """
        Check whether ball is in extended goal zone

        :param xd: extending position x
        :type xd: float
        :param yd: extending position y
        :type yd: float
        :return: whether ball is in desired zone
        :rtype: bool
        """
        if not self.get_bb().see_ball:
            return False

        ball_global = self.get_bb().ball_global
        if self.get_bb().param.attack_right:
            line_x = -self.get_bb().param.field_length / 2 + self.get_bb(
            ).param.goal_area_length + xd
            ball_in_zone_x = ball_global.x < line_x
        else:
            line_x = self.get_bb().param.field_length / 2 - self.get_bb(
            ).param.goal_area_length - xd
            ball_in_zone_x = ball_global.x > line_x

        line_y = self.get_bb().param.goal_area_width / 2 + yd
        ball_in_zone_y = fabs(ball_global.y) < line_y

        rospy.logerr_throttle(0.5, "[ball_in_zone] - res: %d: ball_global: %.3f, %.3f; line: %.3f, %.3f",
                              1 if ball_in_zone_x and ball_in_zone_y else 0,
                              ball_global.x, ball_global.y, line_x, line_y)

        return ball_in_zone_x and ball_in_zone_y

    def condition(self):
        bb = self.get_bb()
        if not bb.see_ball:
            return False

        # 从 YAML（role.yml -> goalkeeper）读取可调出击余量，运行时生效
        margin_x = int(bb.param.get_role_param('goalkeeper', 'attack_margin_x')
                       or self.attack_margin.x)
        margin_y = int(bb.param.get_role_param('goalkeeper', 'attack_margin_y')
                       or self.attack_margin.y)
        return self.ball_in_zone(margin_x + 150, margin_y + 75)
