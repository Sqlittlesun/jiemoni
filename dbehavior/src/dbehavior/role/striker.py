from dbehavior.core import Skill, Role, Do
from dbehavior.skill import (PrepareIMU, Attack, ScanField, ScanFieldNew,
                             FindBall, SeekBall, SearchBall, InitialParticles,
                             GoToInitPos, ScanFieldSlow,
                             FindLastBall, EntryScanField,
                             NearbySearchStep)
from dbehavior.skill.kick_strategy import (KickStrategy, SimpleKickStrategy,
                                           KickStrategyInput, KickStrategyOutput,
                                           PlayerInfo, Vec2,
                                           safe_mid_angle)
from dbehavior.skill.striker_action_advisor import StrikerActionAdvisor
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
import os
from typing import List, Optional
import random
import rospy


# Path to StrikerActionAdvisor YAML config (ext/striker-drx/config/).
# Compute relative to this file so it works regardless of CWD.
_ADVISOR_CONFIG_DIR = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    '..', '..', '..', '..', '..', '..',   # role→dbehavior→src→dbehavior→core→ws_root (6级)
    'ext', 'striker-drx', 'config',
))
_ADVISOR_CONFIG_PATH = os.path.join(_ADVISOR_CONFIG_DIR, 'advisor_config.yaml')


class StrikerBrain(Skill):
    """
    Determine attack target using a pluggable KickStrategy.
    """

    def __init__(self, bb, goal_time_out=30, strategy=None):
        super(StrikerBrain, self).__init__(bb)
        # Kick strategy (default: original hardcoded logic)
        # \TODO:    后续用ROS参数选择
        # self.strategy = strategy if strategy is not None else SimpleKickStrategy()
        self.strategy = strategy if strategy is not None else SimpleKickStrategy()
        self.goals_mid = []
        self.num_to_determine = 5
        self.goal_timer = Timer()
        self.goal_time_out = goal_time_out
        self.use_goal_target = False
        self.left_coef = 1
        self.right_coef = 1
        self.random_side = (random.randint(0,1)-0.5)*2

        # === Manual injection interface (for testing / debugging) ===
        # Set to a list of PlayerInfo to override automatic data sourcing.
        # Leave as None to derive from blackboard automatically.
        self.injected_opponents: Optional[List[PlayerInfo]] = None
        self.injected_teammates: Optional[List[PlayerInfo]] = None
        # self.injected_mode: Optional[str] = None
        self.injected_mode: Optional[str] = "DRIBBLE"

    def _build_input(self) -> KickStrategyInput:
        """Build KickStrategyInput from blackboard state.

        Opponent / teammate data is sourced via :meth:`_get_opponents` and
        :meth:`_get_teammates`, which respect the ``injected_*`` overrides.
        """
        bb = self.bb
        ball_pos = VecPos.from_vector3(bb.vision_info.ball_global)
        robot_pos = VecPos.from_vector3(bb.vision_info.robot_pos)
        robot_heading = bb.vision_info.robot_pos.z

        # Opponent goal posts from fixed field geometry
        half_w = bb.param.goal_width / 2.0
        if bb.param.attack_right:
            goal_left = VecPos(550.0, half_w)
            goal_right = VecPos(550.0, -half_w)
            own_left = VecPos(-550.0, half_w)
            own_right = VecPos(-550.0, -half_w)
        else:
            goal_left = VecPos(-550.0, -half_w)
            goal_right = VecPos(-550.0, half_w)
            own_left = VecPos(550.0, half_w)
            own_right = VecPos(550.0, -half_w)

        opponents = self._get_opponents()
        teammates = self._get_teammates()
        mode = self.injected_mode or "NORMAL"

        return KickStrategyInput(
            robot_heading=robot_heading,
            ball_pos=ball_pos,
            robot_pos=robot_pos,
            opponents=opponents,
            teammates=teammates,
            goal_posts=(goal_left, goal_right),
            own_goal_posts=(own_left, own_right),
            attack_right=bb.param.attack_right,
            mode=mode,
        )

    # ------------------------------------------------------------------
    # Data sourcing helpers (override or inject for custom behaviour)
    # ------------------------------------------------------------------

    def _get_opponents(self) -> List[PlayerInfo]:
        """Return opponent list for the current frame.

        Priority:
        1. If ``self.injected_opponents`` is set, return it directly.
        2. Otherwise use hardcoded test point / real obstacle data.

        Override this method in subclasses for custom opponent sourcing.
        """
        if self.injected_opponents is not None:
            return self.injected_opponents

        # ---- Phase 1: hardcoded test point (verify algorithm works) ----
        # Place a single opponent 100cm ahead of the ball position
        # (roughly between ball and goal).  Remove after basic validation.
        ball = self.bb.vision_info.ball_global
        # return [PlayerInfo(pos=VecPos(ball.x + 100.0, ball.y + 10.0), sigma=80.0)]
        # return [PlayerInfo(pos=VecPos(ball.x - 100.0, ball.y - 5.0), sigma=90.0)]

        # ---- Phase 2: real obstacle data (switch to this after Phase 1) ----
        obs = self.bb.vision_info.obstacles_global
        if not obs:
            return []
        return [PlayerInfo(pos=VecPos(o.x, o.y)) for o in obs]

    def _get_teammates(self) -> List[PlayerInfo]:
        """Return teammate list for the current frame.

        Priority:
        1. If ``self.injected_teammates`` is set, return it directly.
        2. Otherwise derive from team communication.

        Override this method in subclasses for custom teammate sourcing.
        """
        if self.injected_teammates is not None:
            return self.injected_teammates
        teammates = []
        for robot_id in range(1, self.bb.param.num_player + 1):
            if robot_id == self.bb.id:
                continue
            info = self.bb.get_team_info(robot_id)
            if info is None:
                continue
            teammates.append(
                PlayerInfo(
                    pos=VecPos.from_vector3(info.robot_pos),
                    sigma=120.0,
                    id=robot_id,
                ))
        return teammates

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
        # \TODO:    测试新算法阶段，先跳过这个
        # if bb.gc_info.kickoff and bb.timer_gc_playing.elapsed() < 15:
        #     if bb.param.attack_right:
        #         bb.attack_target = VecPos(550, 320 * self.random_side)
        #     else:
        #         bb.attack_target = VecPos(-550, 320 * self.random_side)

        # --- Debug: print intermediate quantities (throttled ~0.5 Hz) ---
        opp_str = ",".join("({:.0f},{:.0f})".format(o.pos.x, o.pos.y) for o in inp.opponents) or "none"
        rospy.logerr_throttle(
            2.0,
            "[StrikerBrain] ball=({:.0f},{:.0f}) robot=({:.0f},{:.0f}) heading={:.0f}° | "
            "opponents=[{}] teammates={} mode={} | "
            "action={} power={} angle=[{:.0f}°,{:.0f}°] mid={:.0f}° → target=({:.0f},{:.0f})".format(
                inp.ball_pos.x, inp.ball_pos.y,
                inp.robot_pos.x, inp.robot_pos.y,
                inp.robot_heading,
                opp_str, len(inp.teammates), inp.mode,
                output.action_type, output.power,
                output.angle_start, output.angle_end,
                mid,
                bb.attack_target.x, bb.attack_target.y,
            ))

        return Status.RUNNING


class Strike(Parallel):

    def __init__(self, bb):
        # Use potential-field advisor with YAML config from ext/striker-drx.
        # Switch back to SimpleKickStrategy() for the old hardcoded logic.
        advisor = StrikerActionAdvisor(config_path=_ADVISOR_CONFIG_PATH)
        args = (StrikerBrain(bb, strategy=advisor),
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
