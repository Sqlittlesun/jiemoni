import rospy

from dbehavior.core import Role, Do, Skill
from dbehavior.btree.branch import (GuardSelector, GuardSequence,
                                    DynamicGuardSelector, Parallel)
from dbehavior.btree.leaf import (LowerBoardReconnected, IMUInitialized,
                                  GCLost, GCReEntry, GCInitialEntry,
                                  GCNormalPlaying, GCFinished, GCSet,
                                  GCFreeKick, GCPenaltyShoot, ResetPos,
                                  GCConnectionInited, GCNonKickOffPending,
                                  MotionReStable, BallSeen, TeamBallSeen,
                                  GCKickOffShadowStrikerDelay, GCNonKickOffPlaying,
                                  GCOurThrowIn, GCEnemyThrowIn,
                                  GCEnemyFreeKick)
from dbehavior.btree.decorator import Invert
from dbehavior.btree.core import Status
from dbehavior.skill import (PrepareIMU, PenaltyShoot,
                             InitialParticles, ReEntry, InitialEntry,
                             ScanField, ScanFieldNew, AssistBall,
                             GoFuckPos, FindBall)

from dbehavior.role.striker import Strike
from dbehavior.role.defender import Defend, SimpleDefend
from dbehavior.role.goal_keeper import KeepGoalLogic, GoalKeeper

from functools import partial


class Recorder(Skill):
    """Writes a fixed name into bb.gc_active_guard every tick (for TUI GC-Guard display).
    Runs in parallel with dispatch children via Parallel()."""

    def __init__(self, bb, name=""):
        super().__init__(bb)
        self._recorder_name = name

    def execute(self):
        self.get_bb().gc_active_guard = self._recorder_name
        return Status.SUCCEEDED


class GCPlay(DynamicGuardSelector):

    def __init__(self, bb, playing_role=Strike):
        children = [
            (Parallel(Recorder(bb, "GCInitialEntry"), InitialEntry(bb)), GCInitialEntry()),
            (Parallel(Recorder(bb, "GCPenaltyShoot"), PenaltyShoot(bb)), GCPenaltyShoot()),
            # 对方定位球 → 先冻结，后续升级为距离保持
            (Parallel(Recorder(bb, "GCEnemyFreeKick"), Do(bb, 'crouch'), FindBall(bb)),
             GCEnemyFreeKick()),
            (Parallel(
                Recorder(bb, "GCFinished"),
                Do(bb),
                ScanField(bb)
            ), GCFinished()),
            (Parallel(Recorder(bb, "GCReEntry"), ReEntry(bb)), GuardSequence(
                GCReEntry(),
                Invert(GuardSelector(BallSeen(), TeamBallSeen()))
            )),
            (Parallel(Recorder(bb, "GCKickOffShadowStrikerDelay"), GoFuckPos(bb)), GCKickOffShadowStrikerDelay()),
            # (Parallel(Recorder(bb, "GCNonKickOffPending"), FindBall(bb)), GCNonKickOffPending()),
            (Parallel(Recorder(bb, "GCNonKickOffPlaying"), FindBall(bb)), GCNonKickOffPlaying()),
            (Parallel(Recorder(bb, "GCNormalPlaying"), playing_role(bb)), GCNormalPlaying()),
            (Parallel(
                Recorder(bb, "fallback(None guard)"),
                Do(bb),
                ScanField(bb)
            ), None)
        ]
        super(GCPlay, self).__init__(children)

    def run(self):
        super(GCPlay, self).run()
        bb = self.get_bb()
        # DEBUG_RETURN_TREE_BEGIN
        # rospy.logerr_throttle(
        #     1.0,
        #     'GCPlay: role={}, gc=[{}], route={}'.format(
        #         bb.current_role_name,
        #         bb.describe_gc_info(),
        #         self.get_running_route()))
        # DEBUG_RETURN_TREE_END


class Game(Role):

    def __init__(self, bb, playing_role=Strike):
        super(Game, self).__init__(bb)
        self.add_child(DynamicGuardSelector([
            (Parallel(
                PrepareIMU(bb),
                # DynamicGuardSelector([(InitialParticles(bb), ResetPos())]),
                InitialParticles(bb)
            ), LowerBoardReconnected()),
            # (Do(bb, cmd='look'), IMUInitialized()),
            # (Parallel(
            #     Do(bb),
            #     ScanField(bb)
            # ), Invert(GCConnectionInited())),
            (ScanFieldNew(bb), MotionReStable()),
            (GCPlay(bb, playing_role), Invert(GCLost())),
            (playing_role(bb), None)
        ]))


# WSH's GCSupporter mapped to GCShadowStriker
GCStriker = partial(Game, playing_role=Strike)
GCShadowStriker = partial(Game, playing_role=Strike)
GCGoalKeeper = partial(Game, playing_role=GoalKeeper)
GCDefender = partial(Game, playing_role=SimpleDefend)
# Alternative: GCDefender = partial(Game, playing_role=DefenderSwitch)


class GCMiss(Skill):

    def __init__(self, bb):
        super(GCMiss, self).__init__(bb)
        self.total = 0
        self.lost = 0

    def on_start(self):
        super(GCMiss, self).on_start()
        self.total = 0
        self.lost = 0

    def execute(self):
        # if not self.bb.gc_info.connected:
        if self.bb.gc_lost:
            self.lost += 1
        self.total += 1

        print('Total: {}\tMiss: {} ({}%)'.format(self.total, self.lost, self.lost * 100. / self.total))
        return Status.RUNNING


class GCCheck(Role):

    def __init__(self, bb):
        super(GCCheck, self).__init__(bb)
        self.add_child(GCMiss(bb))
