# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Dataclass replacements for ROS dmsgs message types.

All position/distance fields use **centimeters** (cm).
Coordinate system: X+ forward, Y+ left, yaw in degrees.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional


# ──────────────────────────────────────────────────────────────
# Vector3 — drop-in for geometry_msgs.msg.Vector3
# ──────────────────────────────────────────────────────────────

class Vector3:
    __slots__ = ("x", "y", "z")

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    def __repr__(self):
        return f"Vector3({self.x:.3f}, {self.y:.3f}, {self.z:.3f})"

    def __iter__(self):
        yield self.x
        yield self.y
        yield self.z

    def __getitem__(self, idx):
        return (self.x, self.y, self.z)[idx]

    def __eq__(self, other):
        if isinstance(other, Vector3):
            return self.x == other.x and self.y == other.y and self.z == other.z
        if isinstance(other, (tuple, list)):
            return (self.x, self.y, self.z) == tuple(other)
        return NotImplemented

    @staticmethod
    def from_tuple(v):
        if isinstance(v, Vector3):
            return v
        if isinstance(v, (tuple, list)):
            if len(v) == 3:
                return Vector3(v[0], v[1], v[2])
            if len(v) == 2:
                return Vector3(v[0], v[1], 0.0)
        return Vector3()


def _v3(*args, **kwargs):
    """Convenience: _v3(1,2,3) or _v3() → Vector3."""
    return Vector3(*args, **kwargs)


# ──────────────────────────────────────────────────────────────
# Message types
# ──────────────────────────────────────────────────────────────

@dataclass
class HeadCommand:
    pitch: float = 0.0
    yaw: float = 0.0
    pitchSpeed: float = 1.0
    yawSpeed: float = 1.0


@dataclass
class BodyCommand:
    x: float = 0.0
    y: float = 0.0
    t: float = 0.0
    gait_type: int = 0

    CROUCH: int = 0
    WALK_POS: int = 1
    KICK_BALL: int = 2
    DRIBBLE: int = 3
    TURN: int = 4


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
class ParticleMsg:
    pose: Vector3 = field(default_factory=Vector3)
    weight: float = 0.0


@dataclass
class MotionInfo:
    stable: bool = True
    forward_or_backward: bool = True
    timestamp: float = 0.0
    lower_board_connected: bool = True
    support_stablizer_flag: bool = True
    curPlat: HeadCommand = field(default_factory=HeadCommand)
    odometry: Vector3 = field(default_factory=Vector3)
    imuRPY: Vector3 = field(default_factory=Vector3)
    status: int = 0
    joint_feedback: list[float] = field(default_factory=list)
    neck_to_foot: list[float] = field(default_factory=list)

    STANDBY: int = 0
    WALKING: int = 1
    KICKING: int = 2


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

    ROLE_STRIKER: int = 1
    ROLE_DEFENDER: int = 2
    ROLE_SHADOW_STRIKER: int = 3
    ROLE_GOALIE: int = 4
    ROLE_OTHER: int = 5

    attack_right: bool = False
    team_play_state: int = 0
    kicker_id: int = 0
    team_play_priority: bool = False
    mates_online: list[bool] = field(default_factory=lambda: [False] * 6)
    time_since_last_kick: float = 0.0


@dataclass
class VisionInfo:
    see_field: bool = False
    see_line: bool = False
    see_circle: bool = False
    see_corner: bool = False
    see_goal: bool = False
    see_ball: bool = False
    see_obstacle: bool = False
    loc_ok: bool = False
    correct_yaw: bool = False
    ball_quality: float = 0.0
    field_quality: float = 0.0
    field_consistency: float = 0.0

    robot_pos: Vector3 = field(default_factory=Vector3)
    ball_field: Vector3 = field(default_factory=Vector3)
    ball_global: Vector3 = field(default_factory=Vector3)
    ball_velocity: Vector3 = field(default_factory=Vector3)

    circle_field: Vector3 = field(default_factory=Vector3)
    circle_global: Vector3 = field(default_factory=Vector3)

    goal_field: Vector3 = field(default_factory=Vector3)
    goal_global: Vector3 = field(default_factory=Vector3)

    obstacles_field: list[Vector3] = field(default_factory=list)
    obstacles_global: list[Vector3] = field(default_factory=list)

    features_field: list[FieldFeature] = field(default_factory=list)
    corner_global: Vector3 = field(default_factory=Vector3)

    lines_field: list = field(default_factory=list)
    viewRange: list[Vector3] = field(default_factory=list)

    particles: list[ParticleMsg] = field(default_factory=list)

    ballTrack: HeadCommand = field(default_factory=HeadCommand)
    circleTrack: HeadCommand = field(default_factory=HeadCommand)
    goalTrack: HeadCommand = field(default_factory=HeadCommand)
    redGoalTrack: HeadCommand = field(default_factory=HeadCommand)
    blueGoalTrack: HeadCommand = field(default_factory=HeadCommand)

    behaviorInfo: Optional[BehaviorInfo] = None


@dataclass
class GCInfo:
    connected: bool = False
    gameType: int = 0
    state: int = 0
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
    txp_timestamp: float = 0.0
    recv_timestamp: float = 0.0
    player_number: int = 0
    team_number: int = 0
    test: int = 0
    incapacitated: bool = False
    role: int = 0
    attack_right: bool = False
    striker_role_locked: bool = False
    dest: Vector3 = field(default_factory=Vector3)
    final_dest: Vector3 = field(default_factory=Vector3)
    attack_target: Vector3 = field(default_factory=Vector3)
    time_since_last_kick: float = 0.0
    state: int = 0

    INACTIVE: int = 0
    PLAYING: int = 1
    BALL_HANDLING: int = 2
    PLACING: int = 3
    SEARCHING: int = 4
    INITIALIZING: int = 5
    ASSISTING: int = 6

    priority: bool = False
    kicker_id: int = 0
    mates_online: list[bool] = field(default_factory=lambda: [False] * 6)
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
    ball_quality: float = 0.0
    field_quality: float = 0.0
    field_consistency: float = 0.0
    gc_connected: bool = False
    gc_state: int = 0
    gc_state2: int = 0


@dataclass
class PlannerInfo:
    striker_role_locked: bool = False
    dribble_phase: int = 0
