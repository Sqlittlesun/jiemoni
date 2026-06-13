from dbehavior.core import Skill, Do
from dbehavior.btree.leaf import BallSeen, BallLostRecent, Wait
from dbehavior.btree.core import Status
from dbehavior.btree.branch import Selector, Sequence, DynamicGuardSelector, Parallel
from dbehavior.util import Timer, VecPos
from dbehavior.util.mathutil import abs_angle_diff, angle_normalization, get_angle
from math import fabs
import rospy


class TurnAround(Skill):
    """
    Turn Around.
    """

    def __init__(self, bb, look_down=True, follow_ball=True, target_angle=150,
                 pitch=None, angle_tol=20):
        super(TurnAround, self).__init__(bb)
        self.started_angle = 0
        self.look_down = look_down
        self.follow_ball = follow_ball
        self.pitch = pitch if pitch is not None else (40 if look_down else 0)
        self.angle_tol = angle_tol

        self.TARGET_ANGLE_DELTA = target_angle

    def on_start(self):
        self.started_angle = self.bb.vision_info.robot_pos.z
        self.target_angle = self.started_angle + self.TARGET_ANGLE_DELTA

    def reset(self):
        super(TurnAround, self).reset()
        self.started_angle = 0

    def execute(self):
        self.look_at(self.pitch, 0)
        if self._turned_to_target(self.target_angle, self.angle_tol):
            self.crouch()
            # rospy.logerr_throttle(0.3, "turn_around succeed!"
            #                       "start: {:.3f}, target: {:.3f}".format(self.started_angle, self.target_angle)
            #                     )
            return Status.SUCCEEDED
        else:
            # x = self.bb.vision_info.robot_pos.x
            # y = self.bb.vision_info.robot_pos.y
            # yaw = self.bb.vision_info.robot_pos.z + 180
            # self.bb.action_cmd.bodyCmd = self.action_generator.walk_pos(
            #     x, y, yaw)
            rospy.logerr_throttle(0.3, "turn_around running!"
                                  "start: {:.3f}, target: {:.3f}".format(self.started_angle, self.target_angle)
                                  )
            self.bb.action_cmd.bodyCmd = self.action_generator.turn(
                self.target_angle)
            return Status.RUNNING


class TurnTo(Skill):

    def __init__(self, bb, target_angle):
        super(TurnTo, self).__init__(bb)

        self.target_angle = target_angle
        self.angle_tol = 10
        self.angel_per_turn = 8

    def execute(self):
        if abs_angle_diff(self.bb.vision_info.robot_pos.z -
                          self.target_angle) <= self.angle_tol:
            return Status.SUCCEEDED
        else:
            angle = angle_normalization(self.bb.vision_info.robot_pos.z -
                                        self.target_angle)

            if angle > 0:
                self.turn(self.angel_per_turn)
                # self.walk(-1, 0, self.angel_per_turn)
            else:
                self.turn(-self.angel_per_turn)
                # self.walk(-1, 0, -self.angel_per_turn)
            return Status.RUNNING


class ScanField(Skill):
    """
    Scan field by rotating head.
    """

    # def __init__(self, bb, timeout=1):
    def __init__(self, bb, timeout=0.75):
        """
        Initialize ScanField.

        :param bb: blackboard from behavior tree
        :type bb: DBlackboard
        :param timeout: timeout for timer (used for debug)
        :type timeout: float, int
        """
        super(ScanField, self).__init__(bb)
        # \FIXME:   给名字，确认是这个
        self.skill_name = "ScanField"
        self.timeout = timeout
        self.timer = Timer(timeout)
        # self.gaze_plats = [VecPos(15, 75), VecPos(15, 50), VecPos(15, 25), VecPos(15, 0), VecPos(15, -25), VecPos(15, -50), VecPos(15, -75)]
        self.gaze_plats = [
            VecPos(15, 75), VecPos(15, 50), VecPos(15, 25), VecPos(15, 0), VecPos(15, -25), VecPos(15, -50), VecPos(15, -75)
            ]
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.cur_target = VecPos(self.cur_plat.x, self.cur_plat.y)
        self.keep = False
        self.pitch_speed = 10
        # Fallback timeout for one scan point to avoid stalling forever when
        # the commanded head angle is unreachable or actuator feedback is stuck.
        self.max_point_duration = max(0.6, timeout * 6)
        self.point_timer = Timer(self.max_point_duration)
        self._point_started = False

    def _clamp_head_target(self, pitch, yaw):
        max_pitch = self.bb.param.max_pitch
        min_pitch = self.bb.param.min_pitch
        max_yaw = self.bb.param.max_yaw
        pitch = max(min_pitch, min(max_pitch, pitch))
        yaw = max(-max_yaw, min(max_yaw, yaw))
        return pitch, yaw

    def _set_cur_target(self):
        pitch, yaw = self._clamp_head_target(self.cur_plat.x, self.cur_plat.y)
        self.cur_target = VecPos(pitch, yaw)

    def _ensure_point_timer_started(self):
        # Start timeout once per point; do not restart repeatedly on re-entry.
        if not self._point_started:
            self.point_timer.restart()
            self._point_started = True

    def _advance_target(self):
        self.keep = False
        try:
            self.cur_plat = next(self.iter)
            self._set_cur_target()
            self._point_started = False
            self._ensure_point_timer_started()
            return Status.RUNNING
        except StopIteration:
            return Status.SUCCEEDED

    def reset(self):
        super(ScanField, self).reset()
        self.timer = Timer(time_target=self.timeout)
        self.iter = iter(self.gaze_plats)
        print("reset gaze_plats:")
        self.cur_plat = next(self.iter)
        self._set_cur_target()
        self.keep = False
        self.point_timer = Timer(self.max_point_duration)
        self._point_started = False

    def on_start(self):
        super(ScanField, self).on_start()
        self._set_cur_target()
        self._ensure_point_timer_started()
        if self.head_got_dest(self.cur_target.x, self.cur_target.y):
            try:
                self.cur_plat = next(self.iter)
                self._set_cur_target()
                self._point_started = False
                self._ensure_point_timer_started()
            except StopIteration:
                pass

    def on_end(self):
        if self.gaze_plats[0].y - self.gaze_plats[-1].y > 30:
            self.gaze_plats.reverse()
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self._set_cur_target()
        self.keep = False
        self._point_started = False

    def execute(self):
        rospy.logerr_throttle(2, '[{}] scanning for landmarks, target pitch={:.0f} yaw={:.0f}'.format(
            self.skill_name, self.cur_target.x, self.cur_target.y))
        if self._status == Status.FRESH:
            self.timer.restart()
            self._ensure_point_timer_started()
        self.look_at(self.cur_target.x, self.cur_target.y, self.pitch_speed,
                     self.pitch_speed)
        cur_plat = self.bb.motion_info.curPlat
        got_dest = self.head_got_dest(self.cur_target.x, self.cur_target.y)
        # FIXME:
        # rospy.loginfo(
        #     # 1.0,
        #     '[ScanField][dbg] target=({:.1f},{:.1f}) cur=({:.1f},{:.1f}) '
        #     'got_dest={} point_elapsed={:.2f}/{:.2f} started={} keep={}'.
        #     format(self.cur_target.x, self.cur_target.y, cur_plat.pitch,
        #            cur_plat.yaw, got_dest, self.point_timer.elapsed(),
        #            self.max_point_duration, self._point_started, self.keep))
        # rospy.logerr(f"Name: {self.skill_name}, gaze at: [{self.cur_target.x}, {self.cur_target.y}];"
        #             #  f"gaze_plats: {self.gaze_plats}"
        #              )
        if got_dest:
            print('got dest', self.cur_target.x, self.cur_target.y)
            if not self.keep:
                self.keep = True
                self.timer.restart()
            elif self.timer.finished():
                return self._advance_target()
        elif self.point_timer.finished():
            # rospy.logwarn(
            # TODO  只是为了便于观测，实际上WARNING就够了
            rospy.logerr(
                '[ScanField] head target timeout at pitch={:.1f}, yaw={:.1f}, '
                'skip to next point'.format(self.cur_target.x,
                                            self.cur_target.y))
            return self._advance_target()
        return Status.RUNNING


class ScanFieldSlow(ScanField):

    def __init__(self, bb, timeout=1):
        super(ScanFieldSlow, self).__init__(bb, timeout)
        self.pitch_speed = 0.5


# yapf: disable
class EntryScanField(ScanField):

    def __init__(self, bb, timeout=0.7):
        super(EntryScanField, self).__init__(bb, timeout=timeout)
        self.gaze_plats = [
            VecPos(15, 60), VecPos(15, 30),
            VecPos(15, 0), VecPos(15, -30), VecPos(15, -60)]
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.cur_target = VecPos(self.cur_plat.x, self.cur_plat.y)
        self._point_started = False


class ScanFieldNew(ScanField):

    def __init__(self, bb, timeout=0.3):
        super(ScanFieldNew, self).__init__(bb, timeout)
        self.skill_name = "ScanFieldNew"
        self.customized_plats = [
            VecPos(15, 75),
            VecPos(15, 60),
            VecPos(15, 30),
            VecPos(15, 0),
            VecPos(15, -30),
            VecPos(15, -60),
            VecPos(15, -75)
        ]
        self.gaze_plats = self.customized_plats
        # Reset iterator after overriding gaze_plats — super.__init__ already
        # created self.iter from the base class list.
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.cur_target = VecPos(self.cur_plat.x, self.cur_plat.y)
        self._point_started = False

    def on_start(self):
        self.gaze_plats = self.customized_plats
        super(ScanFieldNew, self).on_start()
        self.gaze_plats = self.customized_plats


class ScanFieldDown(ScanField):

    # def __init__(self, bb, timeout=0.3):
    def __init__(self, bb, timeout=0.4):
        super(ScanFieldDown, self).__init__(bb, timeout)
        self.skill_name = "ScanFieldDown"
        self.customized_plats = [
            VecPos(0, -80),
            VecPos(60, -75), VecPos(10, -50),
            VecPos(60, -25), VecPos(10, 0),
            VecPos(60, 25), VecPos(10, 50),
            VecPos(60, 75),
            VecPos(0, 80),
        ]
        self.gaze_plats = self.customized_plats
        # Reset iterator after overriding gaze_plats — super.__init__ already
        # created self.iter from the base class list.
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.cur_target = VecPos(self.cur_plat.x, self.cur_plat.y)
        self._point_started = False

    def on_start(self):
        self.gaze_plats = self.customized_plats
        super(ScanFieldDown, self).on_start()
        self.gaze_plats = self.customized_plats

class FastScanFieldDown(ScanField):

    # def __init__(self, bb, timeout=0.3):
    def __init__(self, bb, timeout=0.3):
        self.customized_plats = [
            VecPos(60, -70), VecPos(10, -35),
            VecPos(60, 0), VecPos(10, 35),
            VecPos(60, 70)
        ]
        super(FastScanFieldDown, self).__init__(bb, timeout)
        self.skill_name = "ScanFieldDown"
        self.gaze_plats = self.customized_plats
        # Reset iterator after overriding gaze_plats — super.__init__ already
        # created self.iter from the base class list.
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.cur_target = VecPos(self.cur_plat.x, self.cur_plat.y)
        self._point_started = False

    def on_start(self):
        self.gaze_plats = self.customized_plats
        super(FastScanFieldDown, self).on_start()
        self.gaze_plats = self.customized_plats

# yapf: enable

"""

class TrackBall(Skill):
    
    #Track ball by rotating head and centering the ball in FOV.
    

    def __init__(self, bb, speed=1,scan_timeout = 3.5, timeout = 0.8 , times = 3):
        super(TrackBall, self).__init__(bb)
        self.times = times
        self.now_times = 0
        self.TRACK_THRESH = 3
        self.speed = speed
        self.scan_timeout = scan_timeout
        self.scan_timer = Timer(self.scan_timeout)
        self.scan =  False
        self.gaze_plats = [VecPos(15, 90), VecPos(15, 0), VecPos(15, -90)]
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        #for scan
        self.timeout = timeout
        self.timer = Timer(timeout)

        self.keep = False
        self.pitch_speed = 10
        self.scan_status = False
        
    def on_start(self):
        super(TrackBall, self).on_start()
        if self.head_got_dest(self.cur_plat.x, self.cur_plat.y):
            self.cur_plat = next(self.iter)
        

    def on_end(self):
        if self.gaze_plats[0].y - self.gaze_plats[-1].y > 30:
            self.gaze_plats.reverse()
        self.iter = iter(self.gaze_plats)
        self.cur_plat = next(self.iter)
        self.keep = False


    def execute(self):
        if self.scan_timer.finished():
            self.now_times += 1
            if self.now_times == self.times:
                self.scan = False
                self.bb.continue_ball_seen = True
            else:
                self.scan =  True
            
            
        if self.scan:
            if self.scan_status == False:
                self.scan_status = True
                self.timer.restart()
            self.look_at(self.cur_plat.x, self.cur_plat.y, self.pitch_speed,
                        self.pitch_speed)
            if self.head_got_dest(self.cur_plat.x, self.cur_plat.y):
                if not self.keep:
                    self.keep = True
                    self.timer.restart()
                elif self.timer.finished():
                    self.keep = False
                    try:
                        self.cur_plat = next(self.iter)
                    except StopIteration:
                        self.scan = False
                        self.scan_timer.restart()
                        #return Status.SUCCEEDED
            
            return Status.RUNNING

        
        ball = self.bb.vision_info.ball_field
        if ball.x > 10 and ball.x < 50 and fabs(ball.y) < 30:
            self.look_at(45, 0)
            self.scan = False
            self.scan_timer = Timer(self.scan_timeout)
        else:
            track = self.bb.vision_info.ballTrack
            cur_plat = self.bb.motion_info.curPlat

            pitch = track.pitch \
                if fabs(track.pitch - cur_plat.pitch) > self.TRACK_THRESH else cur_plat.pitch
            yaw = track.yaw \
                if fabs(track.yaw - cur_plat.yaw) > self.TRACK_THRESH else cur_plat.yaw
            #if self.scan == False:
                
            self.look_at(pitch, yaw, self.speed, self.speed)
            #self.bb.last_look = [pitch, yaw, self.speed, self.speed]
        return Status.SUCCEEDED

""" 
class TrackBall(Skill):


    def __init__(self, bb, speed=1):
        super(TrackBall, self).__init__(bb)
        self.TRACK_THRESH = 3
        self.speed = speed
        self.yaw_min = -85      
        self.yaw_max = 85  

    def execute(self):
        ball = self.bb.vision_info.ball_field
        if ball.x > 20 and ball.x < 40 and fabs(ball.y) < 25:
            self.look_at(45, 0)
        else:
            track = self.bb.vision_info.ballTrack
            cur_plat = self.bb.motion_info.curPlat

            pitch = track.pitch \
                if fabs(track.pitch - cur_plat.pitch) > self.TRACK_THRESH else cur_plat.pitch
            yaw = track.yaw \
                if fabs(track.yaw - cur_plat.yaw) > self.TRACK_THRESH else cur_plat.yaw

            yaw = max(self.yaw_min, min(self.yaw_max, yaw))

            self.look_at(pitch, yaw, self.speed, self.speed)
        return Status.SUCCEEDED



class GoToLastBall(Skill):
    """
    Go to the last ball global position in memory
    """

    def __init__(self, bb):
        super(GoToLastBall, self).__init__(bb)
        self.TRACK_THRESH = 3

    def execute(self):
        if not self.bb.ball_global_last:
            self.crouch()
            self.look_at(15, 0)
            rospy.warn('Lost ball_global_last!')
            return Status.FAILED

        pos = self.bb.ball_global_last
        self.final_dest = pos
        self.dest = pos
        if self._got_dest_simple(pos, dis_tol=50, angle_tol=15):
            self.crouch()
            return Status.SUCCEEDED
        else:
            self.goto_global(pos)
            return Status.RUNNING
        return Status.SUCCEEDED


class NearbySearchStep(Skill):
    """
    Move a small offset around current pose to search the blind area under/near feet.
    """

    def __init__(self, bb, offset=None, dis_tol=36, angle_tol=30, timeout=3.0):
        super(NearbySearchStep, self).__init__(bb)
        self.offset = VecPos(0, 0, 0) if offset is None else offset
        self.dis_tol = dis_tol
        self.angle_tol = angle_tol
        self.goal = None
        self._nearby_timer = Timer(timeout)

    def on_start(self):
        robot = VecPos.from_vector3(self.bb.vision_info.robot_pos)
        # `offset` is defined in robot/body frame; convert it to global frame
        # before calling goto_global.
        goal_xy = VecPos.calc_global_position(self.offset, robot)
        self.goal = VecPos(goal_xy.x, goal_xy.y,
                           angle_normalization(robot.z + self.offset.z))
        self._nearby_timer.restart()

    def reset(self):
        super(NearbySearchStep, self).reset()
        self.goal = None

    def execute(self):
        # Keep looking down while translating around.
        self.look_at(40, 0)
        if self._got_dest_simple(self.goal,
                                 dis_tol=self.dis_tol,
                                 angle_tol=self.angle_tol):
            self.crouch()
            rospy.logwarn("NearbySearchStep: FINISHED!")
            return Status.SUCCEEDED
        if self._nearby_timer.finished():
            rospy.logwarn("NearbySearchStep: TIMEOUT, give up.")
            self.crouch()
            # \TODO:    由于行为层死区，dis_tol必须设置得比较大！
            # \FIXME:   后续是否有更好的做法？
            # return Status.FAILED
            return Status.SUCCEEDED
        self.goto_global(self.goal)
        return Status.RUNNING


class NearbySearchPattern(Sequence):
    """
    A short translation pattern to recover ball under-body blind area.
    """

    def __init__(self, bb):
        # lateral = 25
        # lateral = 50
        # forward = 30
        # backward = -60
        backward = -70
        # backward_step_1 = -25
        # backward_step_1 = -60
        # backward_step_2 = -35
        
        # TODO  这里以机器人上的版本为准
        # TODO  由于前向视野不小，因此第一次的forward其实没必要
        #       一般触发NearbySearch的时候，往往是超过球/脚底球/偏移球
        args = (
            # \NOTE: \BUG:  这里的timeout如果太小了会导致整个后续节点因为Sequence被跳过！
            # \FIXME:   修复这里的bug！
            # \NOTE: \BUG:  dplanner的死区决定了NearbySearchStep的死区也必须大！
            # NearbySearchStep(bb, VecPos(backward, 0, 0), timeout=7.0),
            NearbySearchStep(bb, VecPos(backward, 0, 0), timeout=6.0),
            FastScanFieldDown(bb),
            # Step 3: 保持蹲姿 + 平视前方，等待粒子滤波收敛
            Parallel(Wait(1),
                        # crouch 发送 BodyCmd
                        Do(bb, cmd='crouch'),
                        # crouch 发送 HeadCmd
                        Do(bb, cmd='look', pitch=10, yaw=0)),
            TurnAround(bb, target_angle=120),
            FastScanFieldDown(bb),
            # Step 3: 保持蹲姿 + 平视前方，等待粒子滤波收敛
            Parallel(Wait(1),
                        # crouch 发送 BodyCmd
                        Do(bb, cmd='crouch'),
                        # crouch 发送 HeadCmd
                        Do(bb, cmd='look', pitch=10, yaw=0)),
            TurnAround(bb, target_angle=120),
            # Step 3: 保持蹲姿 + 平视前方，等待粒子滤波收敛
            Parallel(Wait(1),
                        # crouch 发送 BodyCmd
                        Do(bb, cmd='crouch'),
                        # crouch 发送 HeadCmd
                        Do(bb, cmd='look', pitch=10, yaw=0)),
            FastScanFieldDown(bb),
        )
        super(NearbySearchPattern, self).__init__(*args)


class SeekBall(DynamicGuardSelector):
    """
    Track ball if see ball, or scan field with turn around
    """

    def __init__(self, bb):
        children = [
            (TrackBall(bb), BallSeen()),
            # (FindLastBall(bb), BallLostRecent()),
            # (Sequence(ScanFieldDown(bb), NearbySearchPattern(bb), TurnAround(bb)), None),
            (Sequence(FastScanFieldDown(bb), NearbySearchPattern(bb)), None),
        ]
        super(SeekBall, self).__init__(children)

    def run(self):
        self.get_bb().set_state('searching')
        super(SeekBall, self).run()


class FindBall(DynamicGuardSelector):
    """
    Track ball if see ball, or scan field without turn around
    """

    def __init__(self, bb, look_down=False):
        if look_down:
            children = [(TrackBall(bb), BallSeen()), (ScanFieldDown(bb), None)]
        else:
            children = [(TrackBall(bb), BallSeen()), (ScanFieldNew(bb), None)]
        super(FindBall, self).__init__(children)

    def run(self):
        self.get_bb().set_state('searching')
        super(FindBall, self).run()


class FindLastBall(Sequence):
    """
    Go to last seen ball position and scan for ball
    """

    def __init__(self, bb):
        args = (Parallel(ScanFieldDown(bb),
                         GoToLastBall(bb)), ScanFieldDown(bb),
                TurnAround(bb, target_angle=180), ScanFieldDown(bb))
        super(FindLastBall, self).__init__(*args)

    def run(self):
        self.get_bb().set_state('searching')
        super(FindLastBall, self).run()
