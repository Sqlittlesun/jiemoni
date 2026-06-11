from dbehavior.core import Skill, Role, Do
from dbehavior.skill import (PrepareIMU, Attack, ScanField, ScanFieldNew,
                             FindBall, SeekBall, SearchBall, InitialParticles,
                             GoToInitPos, ScanFieldSlow,
                             FindLastBall, EntryScanField,
                             NearbySearchStep)
from dbehavior.skill.kick_strategy import (KickStrategy, SimpleKickStrategy,
                                           KickStrategyInput, KickStrategyOutput,
                                           safe_mid_angle)
from dbehavior.btree.core import Status
from dbehavior.btree.branch import (Parallel, DynamicGuardSelector,
                                    GuardSequence, GuardSelector, Sequence)
from dbehavior.btree.decorator import Invert
from dbehavior.btree.leaf import (LowerBoardReconnected, IMUInitialized,
                                  ReEntryOccurred, ReEntryLocalization,
                                  BallSeen, TeamBallSeen, MotionReStable,
                                  BallLostRecent, Kicking, Wait, ReEntrying)
from dbehavior.util import VecPos, Timer
from dbehavior.util.mathutil import degree_between, get_magnitude
from dmsgs.msg import TeamInfo
from math import fabs, cos, sin, radians
import random
import rospy


class StrikerBrain(Skill):
    """
    Determine attack target using a pluggable KickStrategy.
    """

    def __init__(self, bb, goal_time_out=30, strategy=None):
        super(StrikerBrain, self).__init__(bb)
        # Kick strategy (default: original hardcoded logic)
        self.strategy = strategy if strategy is not None else SimpleKickStrategy()
        self.goals_mid = []
        self.num_to_determine = 5
        self.goal_timer = Timer()
        self.goal_time_out = goal_time_out
        self.use_goal_target = False
        self.left_coef = 1
        self.right_coef = 1
        self.random_side = (random.randint(0,1)-0.5)*2

    def _build_input(self) -> KickStrategyInput:
        """Build KickStrategyInput from blackboard state."""
        bb = self.bb
        ball_pos = VecPos.from_vector3(bb.vision_info.ball_global)
        robot_pos = VecPos.from_vector3(bb.vision_info.robot_pos)
        robot_heading = bb.vision_info.robot_pos.z

        # Opponent goal posts from fixed field geometry
        # (replace with vision-based positions when available)
        half_w = bb.param.goal_width / 2.0
        if bb.param.attack_right:
            goal_left = VecPos(550.0, half_w)
            goal_right = VecPos(550.0, -half_w)
        else:
            goal_left = VecPos(-550.0, -half_w)
            goal_right = VecPos(-550.0, half_w)

        # TODO: populate opponents / teammates when needed by strategy
        return KickStrategyInput(
            robot_heading=robot_heading,
            ball_pos=ball_pos,
            robot_pos=robot_pos,
            opponents=[],
            teammates=[],
            goal_posts=(goal_left, goal_right),
            attack_right=bb.param.attack_right,
        )

    def execute(self):
        bb = self.bb
        ballx = bb.vision_info.ball_global.x
        bally = bb.vision_info.ball_global.y

        if self.goal_timer.elapsed() > self.goal_time_out:
            self.use_goal_target = False
            self.goals_mid = []
            self.goal_timer.restart()
        my_goal = None
        if bb.vision_info.see_goal:
            if bb.param.attack_right:
                my_goal = bb.vision_info.goal_global.x < 0
            else:
                my_goal = bb.vision_info.goal_global.x > 0

        # --- Run kick strategy ---
        inp = self._build_input()
        output = self.strategy.evaluate(inp)
        bb.kick_strategy_output = output

        # --- Backward-compatible attack_target (point form) ---
        mid = safe_mid_angle(output.angle_start, output.angle_end)
        rad = radians(mid)
        bb.attack_target = VecPos(
            ballx + cos(rad) * 500.0,
            bally + sin(rad) * 500.0,
        )

        # --- Enable kicking ---
        bb.kick_enabled = True

        # Don't kick straight when kickoff
        if bb.gc_info.kickoff and bb.timer_gc_playing.elapsed() < 15:
            if bb.param.attack_right:
                bb.attack_target = VecPos(550, 320 * self.random_side)
            else:
                bb.attack_target = VecPos(-550, 320 * self.random_side)

        return Status.RUNNING


class Strike(Parallel):

    def __init__(self, bb):
        args = (StrikerBrain(bb),
                DynamicGuardSelector([
                    (Attack(bb),
                     GuardSelector(BallSeen(), TeamBallSeen(), Kicking())),
                    # (FindLastBall(bb), BallLostRecent()),
                    # (Parallel(GoToInitPos(bb), FindBall(bb)),
                    #  GuardSequence(ReEntrying(), Invert(BallSeen()))),
                    (SeekBall(bb), None),
                ]))
        super(Strike, self).__init__(*args)

class StrikeTestBranch(Sequence):
    """
    借助 Striker 的壳，执行测试的事情
    """

    def __init__(self, bb):
        args = (
            NearbySearchStep(bb, offset=VecPos(-30, 0, 0), dis_tol=10),
            Do(bb, "look", pitch=-30)
        )
        super(Strike, self).__init__(*args)

class Striker(Role):
    """
    A striker is actively pursuing the ball.
    """

    def __init__(self, bb):
        super(Striker, self).__init__(bb)
        root = DynamicGuardSelector([(Parallel(PrepareIMU(bb),
                                               InitialParticles(bb)),
                                      LowerBoardReconnected()),
                                     (Sequence(
                                         Wait(1),
                                         EntryScanField(bb),
                                     ), IMUInitialized()),
                                    #  (Parallel(GoToInitPos(bb), FindBall(bb)),
                                    #   BallSeen()),
                                    #  (ScanFieldNew(bb), MotionReStable()),
                                     (Strike(bb), None)])
                                    #  (StrikeTestBranch(bb), None)])

        self.add_child(root)


class FakeStriker(Role):
    """
    Fake GCStriker pretend to be listening to GC
    """

    def __init__(self, bb):
        super(FakeStriker, self).__init__(bb)
        root = DynamicGuardSelector([(Parallel(PrepareIMU(bb),
                                               InitialParticles(bb)),
                                      LowerBoardReconnected()),
                                     (Do(bb, cmd='look'), IMUInitialized()),
                                     (EntryScanField(bb),
                                      GuardSelector(IMUInitialized(),
                                                    ReEntryLocalization())),
                                     (Parallel(GoToInitPos(bb), FindBall(bb)),
                                      GuardSequence(ReEntryOccurred(),
                                                    Invert(BallSeen()))),
                                     (ScanFieldNew(bb), MotionReStable()),
                                     (Strike(bb), None)])

        self.add_child(root)
