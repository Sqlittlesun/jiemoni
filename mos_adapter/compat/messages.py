from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import List


@dataclass
class SimTime:
    secs: float = field(default_factory=time.time)

    @staticmethod
    def now() -> "SimTime":
        return SimTime()

    def to_sec(self) -> float:
        return float(self.secs)

    def __sub__(self, other: "SimTime") -> "SimDuration":
        return SimDuration(float(self.secs) - float(other.secs))


@dataclass
class SimDuration:
    secs: float = 0.0

    def to_sec(self) -> float:
        return float(self.secs)


@dataclass
class Vector3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Header:
    stamp: SimTime = field(default_factory=SimTime.now)
    frame_id: str = ""


@dataclass
class BodyCommand:
    x: float = 0.0
    y: float = 0.0
    t: float = 0.0
    gait_type: int = 0
    power: float = 0.0

    CROUCH: int = 0
    WALK_POS: int = 1
    KICK_BALL: int = 2
    DRIBBLE: int = 3
    TURN: int = 4


@dataclass
class HeadCommand:
    pitch: float = 0.0
    yaw: float = 0.0
    pitchSpeed: float = 0.0
    yawSpeed: float = 0.0


@dataclass
class ActionCommand:
    bodyCmd: BodyCommand = field(default_factory=BodyCommand)
    headCmd: HeadCommand = field(default_factory=HeadCommand)


@dataclass
class FieldFeature:
    feature: int = 0
    x: float = 0.0
    y: float = 0.0

    T_INTXN: int = 1
    X_INTXN: int = 2
    L_INTXN: int = 3
    PENALTY_MARK: int = 4
    GOAL_POST: int = 5


@dataclass
class Line:
    start: Vector3 = field(default_factory=Vector3)
    end: Vector3 = field(default_factory=Vector3)


@dataclass
class ParticleMsg:
    pose: Vector3 = field(default_factory=Vector3)
    weight: float = 0.0


@dataclass
class BehaviorInfo:
    current_role: int = 0
    skill: str = ""
    dest: Vector3 = field(default_factory=Vector3)
    final_dest: Vector3 = field(default_factory=Vector3)
    attack_target: Vector3 = field(default_factory=Vector3)
    save_image: bool = False
    more_lines: bool = False
    vision_correct_yaw: bool = False
    striker_role_locked: bool = False
    attack_right: bool = True
    team_play_state: int = 0
    kicker_id: int = 0
    team_play_priority: bool = False
    mates_online: List[bool] = field(default_factory=lambda: [False] * 6)
    time_since_last_kick: float = 0.0

    ROLE_STRIKER: int = 1
    ROLE_DEFENDER: int = 2
    ROLE_SHADOW_STRIKER: int = 3
    ROLE_GOALIE: int = 4
    ROLE_OTHER: int = 5


@dataclass
class VisionInfo:
    see_field: bool = True
    see_line: bool = False
    see_circle: bool = False
    see_corner: bool = False
    see_goal: bool = False
    see_ball: bool = False
    see_obstacle: bool = False
    loc_ok: bool = True
    correct_yaw: bool = False
    ball_quality: float = 1.0
    field_quality: float = 1.0
    field_consistency: float = 1.0
    robot_pos: Vector3 = field(default_factory=Vector3)
    ball_field: Vector3 = field(default_factory=Vector3)
    ball_global: Vector3 = field(default_factory=Vector3)
    ball_velocity: Vector3 = field(default_factory=Vector3)
    circle_field: Vector3 = field(default_factory=Vector3)
    circle_global: Vector3 = field(default_factory=Vector3)
    goal_field: Vector3 = field(default_factory=Vector3)
    goal_global: Vector3 = field(default_factory=Vector3)
    obstacles_field: List[Vector3] = field(default_factory=list)
    obstacles_global: List[Vector3] = field(default_factory=list)
    features_field: List[FieldFeature] = field(default_factory=list)
    corner_global: Vector3 = field(default_factory=Vector3)
    lines_field: List[Line] = field(default_factory=list)
    viewRange: List[Vector3] = field(default_factory=list)
    particles: List[ParticleMsg] = field(default_factory=list)
    ballTrack: HeadCommand = field(default_factory=HeadCommand)
    circleTrack: HeadCommand = field(default_factory=HeadCommand)
    goalTrack: HeadCommand = field(default_factory=HeadCommand)
    redGoalTrack: HeadCommand = field(default_factory=HeadCommand)
    blueGoalTrack: HeadCommand = field(default_factory=HeadCommand)
    behaviorInfo: BehaviorInfo = field(default_factory=BehaviorInfo)


@dataclass
class MotionInfo:
    stable: bool = True
    forward_or_backward: bool = True
    timestamp: SimTime = field(default_factory=SimTime.now)
    lower_board_connected: bool = True
    support_stablizer_flag: bool = True
    curPlat: HeadCommand = field(default_factory=HeadCommand)
    odometry: Vector3 = field(default_factory=Vector3)
    imuRPY: Vector3 = field(default_factory=Vector3)
    status: int = 0
    joint_feedback: List[float] = field(default_factory=list)
    neck_to_foot: List[float] = field(default_factory=list)

    STANDBY: int = 0
    WALKING: int = 1
    KICKING: int = 2


@dataclass
class PlannerInfo:
    striker_role_locked: bool = False
    dribble_phase: int = 0


@dataclass
class Joy:
    l_horizontal: float = 0.0
    l_vertical: float = 0.0
    lt: float = 1.0
    r_horizontal: float = 0.0
    r_vertical: float = 0.0
    rt: float = 0.0
    dpad_horizontal: float = 0.0
    dpad_vertical: float = 0.0
    a: float = 0.0
    b: float = 0.0
    x: float = 0.0
    y: float = 0.0
    lb: float = 0.0
    rb: float = 0.0
    back: float = 0.0
    start: float = 0.0
    center: float = 0.0
    L: float = 0.0
    R: float = 0.0


@dataclass
class GCInfo:
    connected: bool = True
    gameType: int = 0
    state: int = 3
    stopped: bool = False
    firstHalf: bool = True
    kickoff: bool = False
    secondaryState: int = 0
    secsRemaining: int = 0
    secondaryTime: int = 0
    ourIndirectFreeKick: bool = False
    ourDirectFreeKick: bool = False
    ourPenaltyKick: bool = False
    ourCornerKick: bool = False
    ourGoalKick: bool = False
    ourThrowIn: bool = False
    enemyIndirectFreeKick: bool = False
    enemyDirectFreeKick: bool = False
    enemyPenaltyKick: bool = False
    enemyCornerKick: bool = False
    enemyGoalKick: bool = False
    enemyThrowIn: bool = False
    state2Ready: bool = False
    state2Freeze: bool = False
    penalised: bool = False
    secsTillUnpenalised: int = 0
    teamCyan: bool = False
    ourScore: int = 0
    enemyScore: int = 0

    STATE_INITIAL: int = 0
    STATE_READY: int = 1
    STATE_SET: int = 2
    STATE_PLAYING: int = 3
    STATE_FINISHED: int = 4
    STATE2_NORMAL: int = 0
    STATE2_PENALTYSHOOT: int = 1
    STATE2_OVERTIME: int = 2
    STATE2_TIMEOUT: int = 3
    STATE2_DIRECT_FREEKICK: int = 4
    STATE2_INDIRECT_FREEKICK: int = 5
    STATE2_PENALTYKICK: int = 6
    STATE2_CORNER_KICK: int = 7
    STATE2_GOAL_KICK: int = 8
    STATE2_THROW_IN: int = 9


@dataclass
class TeamInfo:
    txp_timestamp: SimTime = field(default_factory=SimTime.now)
    recv_timestamp: SimTime = field(default_factory=SimTime.now)
    player_number: int = 0
    team_number: int = 0
    test: int = 0
    incapacitated: bool = False
    role: int = 0
    attack_right: bool = True
    striker_role_locked: bool = False
    dest: Vector3 = field(default_factory=Vector3)
    final_dest: Vector3 = field(default_factory=Vector3)
    attack_target: Vector3 = field(default_factory=Vector3)
    time_since_last_kick: float = 0.0
    state: int = 1
    priority: bool = False
    kicker_id: int = 0
    mates_online: List[bool] = field(default_factory=lambda: [False] * 6)
    see_ball: bool = False
    see_circle: bool = False
    see_goal: bool = False
    robot_pos: Vector3 = field(default_factory=Vector3)
    ball_field: Vector3 = field(default_factory=Vector3)
    ball_global: Vector3 = field(default_factory=Vector3)
    circle_field: Vector3 = field(default_factory=Vector3)
    circle_global: Vector3 = field(default_factory=Vector3)
    goal_field: Vector3 = field(default_factory=Vector3)
    goal_global: Vector3 = field(default_factory=Vector3)
    ball_quality: float = 1.0
    field_quality: float = 1.0
    field_consistency: float = 1.0
    gc_connected: bool = True
    gc_state: int = 3
    gc_state2: int = 0

    INACTIVE: int = 0
    PLAYING: int = 1
    BALL_HANDLING: int = 2
    PLACING: int = 3
    SEARCHING: int = 4
    INITIALIZING: int = 5
    ASSISTING: int = 6

