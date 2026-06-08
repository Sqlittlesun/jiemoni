"""
Global pose → body-frame velocity controller.

Faithful port of MOS dplanner ``generate_velocity()`` in
``core/src/dplanner/src/motion_hub_communicator.cpp``.

Input poses use sim_soccer2 conventions:
  - position: meters (map frame, X toward opponent goal, Y left)
  - yaw: radians internally; helpers accept degrees for convenience

Output is physical velocity (m/s, rad/s). Use ``to_sim_cmd_input()`` before
``agent.cmd_vel()`` because SimAgent scales commands by ``max_walk_vel_*``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence, Tuple


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def normalize_angle_rad(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def normalize_angle_deg(angle: float) -> float:
    while angle >= 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


Pose3 = Tuple[float, float, float]


@dataclass
class VelocityPlannerConfig:
    """Defaults mirror MOS dplanner (meters / radians / seconds)."""

    deadband_lin: float = 0.05
    deadband_yaw: float = 0.3491  # 20 deg
    kp_lin: float = 0.5
    kp_yaw: float = 0.55
    ki_yaw: float = 0.02
    integral_max_yaw: float = 0.15
    dt: float = 0.1

    vx_min: float = 0.4
    vx_max: float = 1.5
    vy_min: float = 0.4
    vy_max: float = 1.0
    wz_min: float = 0.35
    wz_max: float = 1.2

    # WALK_POS arrival: plane distance < arrive_pos_tol (m)
    arrive_pos_tol: float = 0.1
    arrive_yaw_tol: float = 0.2


@dataclass
class VelocityPlanner:
    config: VelocityPlannerConfig = field(default_factory=VelocityPlannerConfig)
    _integral_yaw: float = 0.0

    def reset(self) -> None:
        self._integral_yaw = 0.0

    @staticmethod
    def pose_from_deg(x: float, y: float, yaw_deg: float) -> Pose3:
        return (x, y, math.radians(yaw_deg))

    def generate_velocity(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
    ) -> Pose3:
        """
        Compute body-frame walk velocity to reach a global target pose.

        Returns:
            (vx, vy, wz) in m/s and rad/s (same semantics as MOS /cmd_vel).
        """
        if len(current_pose) < 3 or len(target_pose) < 3:
            return (0.0, 0.0, 0.0)

        cfg = self.config
        cx, cy, cyaw = float(current_pose[0]), float(current_pose[1]), float(current_pose[2])
        tx, ty, tyaw = float(target_pose[0]), float(target_pose[1]), float(target_pose[2])

        ex_global = tx - cx
        ey_global = ty - cy
        angle_error = normalize_angle_rad(tyaw - cyaw)

        cos_yaw = math.cos(cyaw)
        sin_yaw = math.sin(cyaw)
        ex_local = ex_global * cos_yaw + ey_global * sin_yaw
        ey_local = -ex_global * sin_yaw + ey_global * cos_yaw

        vx = 0.0
        if abs(ex_local) >= cfg.deadband_lin:
            vx = cfg.kp_lin * ex_local
            if vx > 0:
                vx = _clamp(vx, cfg.vx_min, cfg.vx_max)
            else:
                vx = _clamp(vx, -cfg.vx_max, -cfg.vx_min)

        vy = 0.0
        if abs(ey_local) >= cfg.deadband_lin:
            vy = cfg.kp_lin * ey_local
            if vy > 0:
                vy = _clamp(vy, cfg.vy_min, cfg.vy_max)
            else:
                vy = _clamp(vy, -cfg.vy_max, -cfg.vy_min)

        wz = 0.0
        if abs(angle_error) >= cfg.deadband_yaw:
            self._integral_yaw += angle_error * cfg.dt
            self._integral_yaw = _clamp(
                self._integral_yaw, -cfg.integral_max_yaw, cfg.integral_max_yaw
            )
            wz = cfg.kp_yaw * angle_error + cfg.ki_yaw * self._integral_yaw
            if wz > 0:
                wz = _clamp(wz, cfg.wz_min, cfg.wz_max)
            else:
                wz = _clamp(wz, -cfg.wz_max, -cfg.wz_min)
        else:
            self._integral_yaw = 0.0

        return (vx, vy, wz)

    def generate_velocity_deg(
        self,
        current_x: float,
        current_y: float,
        current_yaw_deg: float,
        target_x: float,
        target_y: float,
        target_yaw_deg: float,
    ) -> Pose3:
        current = self.pose_from_deg(current_x, current_y, current_yaw_deg)
        target = self.pose_from_deg(target_x, target_y, target_yaw_deg)
        return self.generate_velocity(current, target)

    def apply_arrival_gate(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
        vx: float,
        vy: float,
        wz: float,
    ) -> Pose3:
        """
        Zero velocity components when within MOS WALK_POS arrival bands.

        Mirrors the post-processing in motion_hub_communicator gait_type==1.
        """
        cfg = self.config
        cx, cy, cyaw = float(current_pose[0]), float(current_pose[1]), float(current_pose[2])
        tx, ty, tyaw = float(target_pose[0]), float(target_pose[1]), float(target_pose[2])

        dist = math.hypot(tx - cx, ty - cy)
        dyaw = abs(normalize_angle_rad(tyaw - cyaw))

        if dist < cfg.arrive_pos_tol:
            vx, vy = 0.0, 0.0
        if dyaw < cfg.arrive_yaw_tol:
            wz = 0.0
        return (vx, vy, wz)

    def is_at_target(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
        pos_tol: float = None,
        yaw_tol: float = None,
    ) -> bool:
        cfg = self.config
        pos_tol = cfg.arrive_pos_tol if pos_tol is None else pos_tol
        yaw_tol = cfg.arrive_yaw_tol if yaw_tol is None else yaw_tol

        cx, cy, cyaw = float(current_pose[0]), float(current_pose[1]), float(current_pose[2])
        tx, ty, tyaw = float(target_pose[0]), float(target_pose[1]), float(target_pose[2])
        dist = math.hypot(tx - cx, ty - cy)
        dyaw = abs(normalize_angle_rad(tyaw - cyaw))
        return dist < pos_tol and dyaw < yaw_tol

    @staticmethod
    def to_sim_cmd_input(
        vx: float,
        vy: float,
        wz: float,
        max_walk_vel_x: float,
        max_walk_vel_y: float,
        max_walk_vel_theta: float,
    ) -> Pose3:
        """
        Convert physical velocity to SimAgent.cmd_vel() input.

        SimAgent does ``out = clip(in * max_walk_vel_*, -1, 1)`` before ZMQ.
        """
        def _norm(v: float, vmax: float) -> float:
            if vmax <= 0:
                return 0.0
            return _clamp(v / vmax, -1.0, 1.0)

        return (
            _norm(vx, max_walk_vel_x),
            _norm(vy, max_walk_vel_y),
            _norm(wz, max_walk_vel_theta),
        )

    @classmethod
    def from_config_dict(cls, cfg: dict) -> "VelocityPlanner":
        section = cfg.get("velocity_planner", {})
        if "arrive_pos_tol" in section:
            arrive_pos_tol = section["arrive_pos_tol"]
        elif "arrive_pos_tol_sq" in section:
            arrive_pos_tol = math.sqrt(float(section["arrive_pos_tol_sq"]))
        else:
            arrive_pos_tol = 0.1

        planner_cfg = VelocityPlannerConfig(
            deadband_lin=section.get("deadband_lin", 0.05),
            deadband_yaw=section.get("deadband_yaw", 0.3491),
            kp_lin=section.get("kp_lin", 0.5),
            kp_yaw=section.get("kp_yaw", 1.0),
            ki_yaw=section.get("ki_yaw", 0.05),
            integral_max_yaw=section.get("integral_max_yaw", 0.3),
            dt=section.get("dt", 0.1),
            vx_min=section.get("vx_min", 0.4),
            vx_max=section.get("vx_max", 1.5),
            vy_min=section.get("vy_min", 0.4),
            vy_max=section.get("vy_max", 1.0),
            wz_min=section.get("wz_min", 0.35),
            wz_max=section.get("wz_max", 1.2),
            arrive_pos_tol=arrive_pos_tol,
            arrive_yaw_tol=section.get("arrive_yaw_tol", 0.2),
        )
        return cls(config=planner_cfg)
