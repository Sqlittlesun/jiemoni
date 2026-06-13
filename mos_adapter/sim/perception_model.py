from __future__ import annotations

import copy
import math
import random
from dataclasses import dataclass
from typing import Optional, Tuple

from mos_adapter.compat.messages import VisionInfo


@dataclass
class PerceptionConfig:
    ball_visible: str = "always"  # always | never | fov
    ball_fov_deg: float = 120.0
    ball_max_distance_m: float = 10.0
    ball_dropout_prob: float = 0.0
    robot_pose_noise_std_cm: float = 0.0
    robot_yaw_noise_std_deg: float = 0.0
    ball_global_noise_std_cm: float = 0.0
    ball_field_noise_std_cm: float = 0.0
    obstacle_from_robots: bool = True
    seed: Optional[int] = None


class PerceptionModel:
    """Turns simulator truth into configurable MOS-like perception."""

    def __init__(self, config: Optional[PerceptionConfig] = None) -> None:
        self.config = config or PerceptionConfig()
        self._rng = random.Random(self.config.seed)

    def apply(self, vision: VisionInfo) -> VisionInfo:
        out = copy.deepcopy(vision)
        self._apply_pose_noise(out)
        self._apply_ball_noise(out)
        self._apply_ball_visibility(out)
        if not self.config.obstacle_from_robots:
            out.see_obstacle = False
            out.obstacles_field = []
            out.obstacles_global = []
        return out

    def _gauss(self, std: float) -> float:
        if std <= 0:
            return 0.0
        return self._rng.gauss(0.0, std)

    def _apply_pose_noise(self, vision: VisionInfo) -> None:
        vision.robot_pos.x += self._gauss(self.config.robot_pose_noise_std_cm)
        vision.robot_pos.y += self._gauss(self.config.robot_pose_noise_std_cm)
        vision.robot_pos.z += self._gauss(self.config.robot_yaw_noise_std_deg)

    def _apply_ball_noise(self, vision: VisionInfo) -> None:
        vision.ball_global.x += self._gauss(self.config.ball_global_noise_std_cm)
        vision.ball_global.y += self._gauss(self.config.ball_global_noise_std_cm)
        vision.ball_field.x += self._gauss(self.config.ball_field_noise_std_cm)
        vision.ball_field.y += self._gauss(self.config.ball_field_noise_std_cm)

    def _ball_angle_and_distance(self, vision: VisionInfo) -> Tuple[float, float]:
        angle = math.atan2(vision.ball_field.y, vision.ball_field.x)
        distance_m = math.hypot(vision.ball_field.x, vision.ball_field.y) / 100.0
        return angle, distance_m

    def _apply_ball_visibility(self, vision: VisionInfo) -> None:
        mode = str(self.config.ball_visible).lower()
        if mode == "never":
            self._hide_ball(vision)
            return
        if self.config.ball_dropout_prob > 0 and self._rng.random() < self.config.ball_dropout_prob:
            self._hide_ball(vision)
            return
        if mode == "fov":
            angle, distance_m = self._ball_angle_and_distance(vision)
            half_fov = math.radians(self.config.ball_fov_deg) / 2.0
            if abs(angle) > half_fov or distance_m > self.config.ball_max_distance_m:
                self._hide_ball(vision)

    @staticmethod
    def _hide_ball(vision: VisionInfo) -> None:
        vision.see_ball = False
        vision.ball_quality = 0.0

