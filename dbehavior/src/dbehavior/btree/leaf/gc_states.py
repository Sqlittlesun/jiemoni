from dbehavior.btree.leaf import ConditionLeaf
from dmsgs.msg import GCInfo
from dbehavior.util import VecPos


class GCConnected(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.connected


class GCLost(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_lost


class GCConnectionInited(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_connection_inited


class GCInitial(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_INITIAL


class GCReady(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_READY


class GCSet(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_SET


class GCPlaying(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_PLAYING and \
               not self.get_bb().gc_info.stopped


class GCFinished(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_FINISHED


class GCReEntry(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state is GCInfo.STATE_PLAYING and \
               not self.get_bb().gc_info.stopped and \
               self.get_bb().timer_re_entry.elapsed() <= 10


class GCInitialEntry(ConditionLeaf):

    def condition(self):
        if self.get_bb().whistle_detected:
            return self.get_bb().gc_info.penalised
        # penalised 优先级最高，即使 stopped 也要蹲着等罚下结束
        if self.get_bb().gc_info.penalised:
            return True
        # 裁判盒点 Stop Play 后 GC 把 state 切到 INITIAL 并置 stopped=1，
        # 此时不应进入 InitialEntry（走 fallback 站立不动即可）。
        if self.get_bb().gc_info.stopped:
            return False
        return (self.get_bb().gc_info.state in [
                    GCInfo.STATE_INITIAL, GCInfo.STATE_READY, GCInfo.STATE_SET
                ] or
                # penalty 清除后 GC 直接回到 PLAYING（不经过 READY），
                # 但 has_entered_field 已被清零，仍需执行 InitialEntry
                # 来完成 ReinitParticles + WalkOntoField。
                not self.get_bb().has_entered_field)


class GCFreeKick(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.secondaryState in [GCInfo.STATE2_DIRECT_FREEKICK,
                                                        GCInfo.STATE2_INDIRECT_FREEKICK,
                                                        GCInfo.STATE2_PENALTYKICK,
                                                        GCInfo.STATE2_CORNER_KICK,
                                                        GCInfo.STATE2_GOAL_KICK,
                                                        GCInfo.STATE2_THROW_IN] or \
               self.get_bb().enemy_free_kick


class GCPenaltyShoot(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.secondaryState is GCInfo.STATE2_PENALTYSHOOT


class GCTimeout(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.secondaryState is GCInfo.STATE2_TIMEOUT


class GCNormal(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.secondaryState is GCInfo.STATE2_NORMAL


class GCOurFreeKick(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.ourIndirectFreeKick or \
               gc_info.ourDirectFreeKick or \
               gc_info.ourCornerKick or \
               gc_info.ourGoalKick or \
               gc_info.ourThrowIn or \
               gc_info.ourPenaltyKick


class GCEnemyFreeKick(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.enemyIndirectFreeKick or \
               gc_info.enemyDirectFreeKick or \
               gc_info.enemyPenaltyKick or \
               gc_info.enemyCornerKick or \
               gc_info.enemyGoalKick or \
               gc_info.enemyThrowIn


class GCOurCornerKick(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.ourCornerKick


class GCEnemyCornerKick(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.enemyCornerKick


class GCOurGoalKick(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.ourGoalKick


class GCEnemyGoalKick(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.enemyGoalKick


class GCOurThrowIn(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.ourCornerKick or \
               gc_info.ourGoalKick or \
               gc_info.ourThrowIn


class GCEnemyThrowIn(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.enemyCornerKick or \
               gc_info.enemyGoalKick or \
               gc_info.enemyThrowIn


class GCState2Freeze(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state2Freeze


class GCState2Ready(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.state2Ready


class GCPenalised(ConditionLeaf):

    def condition(self):
        return self.get_bb().gc_info.penalised


class GCNormalInitial(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_INITIAL and \
               gc_info.secondaryState is GCInfo.STATE2_NORMAL


class GCNormalReady(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_READY and \
               gc_info.secondaryState is GCInfo.STATE2_NORMAL


class GCNormalSet(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_SET and \
               gc_info.secondaryState is GCInfo.STATE2_NORMAL


class GCNormalPlaying(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        # WSH: whistle_detected overrides GC stop (unused without dwhistle)
        if self.get_bb().whistle_detected:
            return gc_info.state in [GCInfo.STATE_SET, GCInfo.STATE_PLAYING]
        return gc_info.state is GCInfo.STATE_PLAYING and \
               not gc_info.stopped and \
               gc_info.secondaryState is GCInfo.STATE2_NORMAL


class GCPenaltyShootInitial(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_INITIAL and \
               gc_info.secondaryState is GCInfo.STATE2_PENALTYSHOOT


class GCPenaltyShootSet(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_SET and \
               gc_info.secondaryState is GCInfo.STATE2_PENALTYSHOOT


class GCPenaltyShootPlaying(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.state is GCInfo.STATE_PLAYING and \
               not gc_info.stopped and \
               gc_info.secondaryState is GCInfo.STATE2_PENALTYSHOOT


class GCKickOffShadowStrikerDelay(ConditionLeaf):
    """WSH equivalent: GCKickOffSupporterDelay, with role mapped to shadow_striker."""

    def condition(self):
        # WSH: kickoff_bypassed flag (unused without dwhistle)
        if self.get_bb().kickoff_bypassed:
            import rospy
            rospy.loginfo_throttle(0.2, "!!! BYPASS GCKickOffShadowStrikerDelay !!!")
            return False
        gc_info = self.get_bb().gc_info
        return gc_info.kickoff and \
               self.get_bb().current_role_name == 'shadow_striker' and \
               gc_info.state is GCInfo.STATE_PLAYING and \
               not gc_info.stopped and \
               gc_info.secondaryTime != 0


class GCNonKickOffPlaying(ConditionLeaf):

    def condition(self):
        # WSH: kickoff_bypassed flag (unused without dwhistle)
        if self.get_bb().kickoff_bypassed:
            import rospy
            rospy.logerr_throttle(0.4, "!!! BYPASS GCNonKickOffPlaying !!!")
            return False
        gc_info = self.get_bb().gc_info
        # WSH 在通信层直接屏蔽了定位球（secondaryState = gamePhase，丢了 setPlay），
        # 所以 WSH 的 GCFreeKick 永远 false，定位球期间直接走到 GCNormalPlaying。
        # 这里用 *FreeKick booleans 补偿（它们来自 data_.setPlay，不受 mapping 影响），
        # 防止定位球期间 secondaryTime 残留导致 GCNonKickOffPlaying 误触发。
        if gc_info.ourIndirectFreeKick or gc_info.ourDirectFreeKick or \
           gc_info.ourPenaltyKick or gc_info.ourCornerKick or \
           gc_info.ourGoalKick or gc_info.ourThrowIn or \
           gc_info.enemyIndirectFreeKick or gc_info.enemyDirectFreeKick or \
           gc_info.enemyPenaltyKick or gc_info.enemyCornerKick or \
           gc_info.enemyGoalKick or gc_info.enemyThrowIn:
            return False
        striker_delay = not gc_info.kickoff and \
                        self.get_bb().current_role_name == 'striker' and \
                        gc_info.state is GCInfo.STATE_PLAYING and \
                        not gc_info.stopped and \
                        gc_info.secondaryTime > 0
        shadow_striker_delay = not gc_info.kickoff and \
                        self.get_bb().current_role_name == 'shadow_striker' and \
                        gc_info.state is GCInfo.STATE_PLAYING and \
                        not gc_info.stopped and \
                        gc_info.secondaryTime > 0
        return striker_delay or shadow_striker_delay


class GCNonKickOffPending(ConditionLeaf):

    def condition(self):
        # WSH: kickoff_bypassed flag (unused without dwhistle)
        if self.get_bb().kickoff_bypassed:
            import rospy
            rospy.logerr_throttle(0.4, "!!! BYPASS GCNonKickOffPending !!!")
            return False
        gc_info = self.get_bb().gc_info
        robot_pos = VecPos.from_vector3(self.get_bb().vision_info.robot_pos)
        see_circle = self.get_bb().vision_info.see_circle
        circle_field = VecPos.from_vector3(
            self.get_bb().vision_info.circle_field)

        non_kick_off = not gc_info.kickoff and \
                       gc_info.state is GCInfo.STATE_PLAYING and \
                       not gc_info.stopped and \
                       self.get_bb().timer_gc_playing.elapsed() <= 10
        pos_near_circle = \
            robot_pos.length() <= self.get_bb().param.center_circle_diameter / 2.0 + 20
        circle_field_near = \
            see_circle and circle_field.length() <= self.get_bb().param.center_circle_diameter / 2.0 + 10

        return non_kick_off and (pos_near_circle or circle_field_near)


class GCThrowInWait(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.secondaryState == GCInfo.STATE2_THROW_IN and \
               gc_info.secondaryTime < 1


class GCThrowInPlacing(ConditionLeaf):

    def condition(self):
        gc_info = self.get_bb().gc_info
        return gc_info.secondaryState == GCInfo.STATE2_THROW_IN and \
               gc_info.secondaryTime >= 1


class GCBallNotInPlay(ConditionLeaf):

    def condition(self):
        # NOTE(daiz): Less wait time(10s) for log of start walking.
        return self.get_bb().timer_state2_normal.elapsed() < 10
