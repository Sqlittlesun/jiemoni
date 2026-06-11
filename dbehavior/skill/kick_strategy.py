"""
Kick strategy abstraction for striker decision-making.

Defines a unified interface for kick direction recommendation.
Input: world state (robot, ball, opponents, teammates, goal posts).
Output: recommended kick angle range and power.

Usage:
    strategy = SimpleKickStrategy(magic_y=10, retreat_y=-80)
    inp = KickStrategyInput(...)
    out = strategy.evaluate(inp)
    # GoKick reads out.angle_start / out.angle_end, takes midpoint.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List, Tuple

from dbehavior.util import VecPos


# ============================================================
# Data structures
# ============================================================

@dataclass
class KickStrategyInput:
    """Input for kick strategy evaluation (all fields are global coordinates)."""
    robot_heading: float       # robot yaw (°), atan2 convention
    ball_pos: VecPos           # ball global position
    robot_pos: VecPos          # robot global position
    opponents: List[VecPos]    # opponent positions (may be empty)
    teammates: List[VecPos]    # teammate positions (may be empty)
    goal_posts: Tuple[VecPos, VecPos]  # opponent goal (left_post, right_post)
    attack_right: bool         # True = attacking toward +x


@dataclass
class KickStrategyOutput:
    """Output from kick strategy evaluation."""
    angle_start: float    # recommended kick angle interval start (°)
    angle_end: float      # recommended kick angle interval end (°)
    power: str            # "SOFT" | "MEDIUM" | "HARD"
    action_type: str      # "SHOOT" | "PASS" | "DRIBBLE" | "RETREAT" | "FORCED_ATTACK"


# ============================================================
# Utility: safe midpoint of an angle interval
# ============================================================

def safe_mid_angle(start: float, end: float) -> float:
    """Return the midpoint of [start, end] (°), normalized to [-180, +180).

    Handles intervals that cross the 0°/360° wraparound
    (e.g. start=350, end=10 → mid=0).
    """
    s, e = start, end
    if e < s:
        e += 360.0
    mid = (s + e) / 2.0
    # Normalize to [-180, +180)
    while mid >= 180.0:
        mid -= 360.0
    while mid < -180.0:
        mid += 360.0
    return mid


# ============================================================
# Abstract base class
# ============================================================

class KickStrategy(ABC):
    """Abstract interface for kick direction decision strategies."""

    @abstractmethod
    def evaluate(self, inp: KickStrategyInput) -> KickStrategyOutput:
        """Evaluate kick direction given world state.

        Args:
            inp: World state snapshot (robot, ball, opponents, etc.).

        Returns:
            Recommended angle interval + power + action type.
        """
        ...


# ============================================================
# SimpleKickStrategy — current StrikerBrain logic, extracted
# ============================================================

class SimpleKickStrategy(KickStrategy):
    """Migrated copy of StrikerBrain's hardcoded coordinate-based logic.

    Internally computes a target point via the same if-else rules,
    then converts the point into a direction angle and outputs a
    narrow (±1°) interval.  Does not use opponent/teammate/heading
    fields from the input — only ball_pos, robot_pos, attack_right.

    Stateful: maintains ``_target`` across calls to replicate the
    original incremental-update behaviour of StrikerBrain.
    """

    def __init__(self, magic_y: float = 10.0, retreat_y: float = -80.0):
        self.magic_y = magic_y
        self.retreat_y = retreat_y
        self._target: VecPos = VecPos(430.0, magic_y)  # overwritten on first call
        self._initialized = False

    # ----------------------------------------------------------
    # Public interface
    # ----------------------------------------------------------

    def evaluate(self, inp: KickStrategyInput) -> KickStrategyOutput:
        """Run one tick of the original StrikerBrain logic."""
        ballx = inp.ball_pos.x
        bally = inp.ball_pos.y
        x = inp.robot_pos.x

        # Lazy init: set default target.x sign from attack_right
        if not self._initialized:
            sign = 1.0 if inp.attack_right else -1.0
            self._target = VecPos(sign * 430.0, self.magic_y)
            self._initialized = True

        # --- target.x ---
        if math.fabs(ballx) < 250 or math.fabs(bally) < 100:
            if inp.attack_right:
                self._target.x = 550.0
            else:
                self._target.x = -430.0
        elif math.fabs(ballx) > 250 and math.fabs(bally) > 100:
            if inp.attack_right:
                self._target.x = 350.0
            else:
                self._target.x = -350.0
        else:
            if math.fabs(x) > math.fabs(self._target.x):
                self._target.x += (self._target.x / abs(self._target.x)) * 70.0

        # --- target.y ---
        if math.fabs(ballx) > 300 and math.fabs(bally) > 100:
            self._target.y = (bally / abs(bally)) * self.retreat_y
        elif math.fabs(ballx) < 250:
            if bally > 70:
                self._target.y = -self.magic_y
            elif bally < -70:
                self._target.y = self.magic_y

        # Convert target point → bearing angle from ball
        dx = self._target.x - ballx
        dy = self._target.y - bally
        angle = math.degrees(math.atan2(dy, dx))

        return KickStrategyOutput(
            angle_start=angle - 10.0,
            angle_end=angle + 10.0,
            power="MEDIUM",
            action_type="SHOOT",
        )

    # ----------------------------------------------------------
    # Reset (for testing / role switch)
    # ----------------------------------------------------------

    def reset(self):
        """Forget internal state so next evaluate() does lazy init."""
        self._initialized = False
        self._target = VecPos(430.0, self.magic_y)
