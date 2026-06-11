# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Python port of MOS ``motion_hub_communicator.cpp``.

Converts dbehavior ``BodyCommand`` (global target pose in cm, gait_type)
into velocity commands ``[vx, vy, wz]`` (m/s) for the simulation.

Internal processing uses **meters** (identical to the C++ version which
divides incoming cm values by 100).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import yaml

from dbehavior.messages import PlannerInfo

# ──────────────────────────────────────────────────────────────
# Configuration (ported from MotionCommConfig)
# ──────────────────────────────────────────────────────────────

@dataclass
class MotionCommConfig:
    # generate_velocity
    vel_gen_deadband: float = 0.2
    vel_gen_deadband_yaw: float = 0.3
    vel_gen_kp: float = 0.5
    vel_gen_kp_yaw: float = 0.57
    vel_gen_vx_min: float = 0.4
    vel_gen_vx_max: float = 1.5
    vel_gen_vy_min: float = 0.4
    vel_gen_vy_max: float = 1.0
    vel_gen_wz_min: float = 0.5
    vel_gen_wz_max: float = 1.0

    # Gait 1 (WALK_POS)
    gait1_distance_stop: float = 0.3
    gait1_yaw_deadband: float = 0.3

    # Gait 2 & 3 shared
    close_to_ball: float = 0.8
    dribble_face_ball_tolerance_deg: float = 20.0
    dribble_face_goal_tolerance_deg: float = 10.0
    dribble_kp_angle: float = 1.5
    max_angular_speed: float = 1.0
    min_angular_speed: float = 0.5
    min_linear_speed: float = 0.4
    rotate_vy: float = 0.5
    x_add: float = 0.0
    yaw_add: float = 0.0

    # Gait 4
    turn_angle_tolerance: float = 0.174

    # Kick
    lateral_offset_left: float = 0.15
    longitudinal_offset_back: float = 0.3

    # Control
    loop_rate: int = 10

    # Unused but kept for config completeness
    linear_tolerance: float = 0.2
    angular_tolerance: float = 0.03
    dribble_dist_to_line_tolerance: float = 0.1
    ball_to_target_tolerance: float = 0.2
    dribble_kp_linear: float = 1.0
    dx: float = 0.3
    dyaw_deg: float = 10.0

    # Dribble closed-loop
    rotate_ball_x_target: float = 0.5
    rotate_x_kp: float = 1.0
    push_y_kp: float = 2.0

    # Dribble face-goal hysteresis
    dribble_face_goal_enter_tol_y: float = 0.15
    dribble_face_goal_exit_tol_y: float = 0.08
    dribble_face_goal_large_vy: float = 0.5
    dribble_face_goal_small_vy: float = 0.25

    # y-z coupling factors
    dribble_face_goal_wz_factor_large: float = 1.4
    dribble_face_goal_wz_factor_small: float = 0.8
    kick_face_goal_wz_factor_large: float = 1.333
    kick_face_goal_wz_factor_small: float = 1.0

    # APF
    obs_default_radius: float = 0.5


def load_dplanner_config(path: str | Path) -> MotionCommConfig:
    """Load dplanner params from YAML (motion_comm_params.yaml)."""
    path = Path(path)
    if not path.exists():
        print(f"[dplanner] config not found: {path}, using defaults")
        return MotionCommConfig()
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    cfg = MotionCommConfig()
    for key, val in data.items():
        if hasattr(cfg, key):
            setattr(cfg, key, val)
    return cfg


# ──────────────────────────────────────────────────────────────
# Math helpers (ported 1:1)
# ──────────────────────────────────────────────────────────────

def _adjust_rad_range(angle: float) -> float:
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def _rad2deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def _deg2rad(deg: float) -> float:
    return deg * math.pi / 180.0


def _vec_mag(v: list[float]) -> float:
    return math.sqrt(sum(x * x for x in v))


# ──────────────────────────────────────────────────────────────
# APF debug snapshot
# ──────────────────────────────────────────────────────────────

@dataclass
class APFDebug:
    lateral_shift: float = 0.0
    decay: float = 1.0
    offset_x: float = 0.0
    offset_y: float = 0.0
    target_orig_x: float = 0.0
    target_orig_y: float = 0.0
    target_eff_x: float = 0.0
    target_eff_y: float = 0.0
    obs_count: int = 0


# ──────────────────────────────────────────────────────────────
# Main planner class
# ──────────────────────────────────────────────────────────────

class MotionHubCommunicator:
    """Python port of motion_hub_communicator.cpp main loop."""

    def __init__(self, config: Optional[MotionCommConfig] = None):
        self.cfg = config or MotionCommConfig()

        # Internal state (persistent across steps)
        self.prev_dribble_phase: int = 0
        self.goal_yaw_locked: bool = False
        self.locked_goal_yaw: float = 0.0
        self.face_goal_hysteresis_active: bool = False

        # APF debug (read-only for external inspection)
        self.apf_debug: Optional[APFDebug] = None

    # ── generate_velocity (P-controller) ───────────────────

    def generate_velocity(self,
                          current_pose: list[float],  # [x, y, yaw] in meters
                          target_pose: list[float],   # [x, y, yaw] in meters
                          ) -> list[float]:           # [vx, vy, wz] m/s
        """P-controller: global pose error → body-frame velocity."""
        if len(current_pose) < 3 or len(target_pose) < 3:
            return [0.0, 0.0, 0.0]

        cx, cy, cyaw = current_pose
        tx, ty, tyaw = target_pose

        c = self.cfg
        e_x_global = tx - cx
        e_y_global = ty - cy
        angle_error = _adjust_rad_range(tyaw - cyaw)

        # Rotate error into robot-local frame
        cos_yaw = math.cos(cyaw)
        sin_yaw = math.sin(cyaw)
        e_x_local = e_x_global * cos_yaw + e_y_global * sin_yaw
        e_y_local = -e_x_global * sin_yaw + e_y_global * cos_yaw

        # X velocity
        vx = 0.0
        if abs(e_x_local) >= c.vel_gen_deadband:
            vx = c.vel_gen_kp * e_x_local
            if vx > 0:
                vx = max(min(vx, c.vel_gen_vx_max), c.vel_gen_vx_min)
            else:
                vx = max(min(vx, -c.vel_gen_vx_min), -c.vel_gen_vx_max)

        # Y velocity
        vy = 0.0
        if abs(e_y_local) >= c.vel_gen_deadband:
            vy = c.vel_gen_kp * e_y_local
            if vy > 0:
                vy = max(min(vy, c.vel_gen_vy_max), c.vel_gen_vy_min)
            else:
                vy = max(min(vy, -c.vel_gen_vy_min), -c.vel_gen_vy_max)

        # Yaw velocity
        wz = 0.0
        if abs(angle_error) >= c.vel_gen_deadband_yaw:
            wz = c.vel_gen_kp_yaw * angle_error
            if wz > 0:
                wz = max(min(wz, c.vel_gen_wz_max), c.vel_gen_wz_min)
            else:
                wz = max(min(wz, -c.vel_gen_wz_min), -c.vel_gen_wz_max)

        return [vx, vy, wz]

    # ── APF obstacle avoidance ──────────────────────────────

    def avoid_obstacles_apf(self,
                            current_pose: list[float],
                            target_pose: list[float],
                            obstacles: list[list[float]],
                            influence_radius: float = 2.0,
                            rep_gain: float = 0.4,
                            ) -> list[float]:
        """Lateral APF: shift target sideways to avoid obstacles."""
        if len(current_pose) < 3 or len(target_pose) < 3 or not obstacles:
            return target_pose

        cx, cy, cyaw = current_pose
        tx, ty = target_pose[0], target_pose[1]

        dx = tx - cx
        dy = ty - cy
        target_dist = math.hypot(dx, dy)

        if target_dist < 0.3:
            return target_pose

        # Target direction unit vector (global)
        tx_g = dx / target_dist
        ty_g = dy / target_dist

        # Lateral (left) unit vector
        lx_g = -ty_g
        ly_g = tx_g

        # Target direction in robot-local frame
        cos_yaw = math.cos(cyaw)
        sin_yaw = math.sin(cyaw)
        e_x_local = dx * cos_yaw + dy * sin_yaw
        e_y_local = -dx * sin_yaw + dy * cos_yaw
        tx_l = e_x_local / target_dist
        ty_l = e_y_local / target_dist

        lateral_shift = 0.0
        obs_count = 0

        for obs in obstacles:
            if len(obs) < 3:
                continue
            ox, oy, orad = obs

            d_long = ox * tx_l + oy * ty_l      # along-target projection
            if d_long < 0:
                continue                          # behind us, ignore

            rho = math.hypot(ox, oy) - orad       # distance to obstacle surface
            if rho >= influence_radius or rho < 0.01:
                continue

            d_perp = ox * ty_l - oy * tx_l        # signed lateral distance

            F = rep_gain * (1.0 / rho - 1.0 / influence_radius) / (rho * rho)

            if abs(d_perp) < 0.05:
                direction = 1.0                    # symmetry break: default left
            else:
                direction = 1.0 if d_perp > 0 else -1.0

            lateral_shift += F * direction
            obs_count += 1

        # Decay near target
        decay = min(1.0, target_dist / 1.0)
        lateral_shift *= decay

        MAX_SHIFT = 1.0
        lateral_shift = max(-MAX_SHIFT, min(MAX_SHIFT, lateral_shift))

        offset_x = lateral_shift * lx_g
        offset_y = lateral_shift * ly_g

        effective_target = [tx + offset_x, ty + offset_y, target_pose[2]]

        self.apf_debug = APFDebug(
            lateral_shift=lateral_shift, decay=decay,
            offset_x=offset_x, offset_y=offset_y,
            target_orig_x=tx, target_orig_y=ty,
            target_eff_x=effective_target[0], target_eff_y=effective_target[1],
            obs_count=obs_count,
        )
        return effective_target

    # ── Main step (the state machine from main()) ───────────

    def step(self,
             action_global_cm: tuple[float, float, float],   # BodyCommand target (cm)
             gait_type: int,
             robot_global_cm: tuple[float, float, float],    # VisionInfo robot_pos (cm)
             ball_global_cm: tuple[float, float, float],     # VisionInfo ball_global (cm)
             ball_field_cm: tuple[float, float, float],      # VisionInfo ball_field (cm)
             obstacles_cm: Optional[list[list[float]]] = None,
             ) -> tuple[list[float], PlannerInfo, float]:
        """
        One decision step.

        All position inputs are **cm** (MOS convention).  Internally
        converted to meters immediately (matching the C++ callbacks).

        Returns:
            vel_cmd:     [vx, vy, wz] in m/s
            planner_info: PlannerInfo for dbehavior feedback
            joy_x:       float, 1.0 = trigger kick
        """
        # ── cm → m (exactly like C++ callbacks) ──────────
        robot_global = [robot_global_cm[0] / 100.0,
                        robot_global_cm[1] / 100.0,
                        _deg2rad(robot_global_cm[2])]    # VisionInfo.z is degrees
        ball_global = [ball_global_cm[0] / 100.0,
                       ball_global_cm[1] / 100.0,
                       ball_global_cm[2] / 100.0]
        ball_field = [ball_field_cm[0] / 100.0,
                      ball_field_cm[1] / 100.0,
                      ball_field_cm[2] / 100.0]
        action_global = [action_global_cm[0] / 100.0,
                         action_global_cm[1] / 100.0,
                         _deg2rad(action_global_cm[2])]  # BodyCommand.t is degrees

        obstacles: list[list[float]] = []
        if obstacles_cm:
            for obs in obstacles_cm:
                if len(obs) >= 3:
                    obstacles.append([obs[0] / 100.0, obs[1] / 100.0, obs[2] / 100.0])
                elif len(obs) == 2:
                    obstacles.append([obs[0] / 100.0, obs[1] / 100.0,
                                      self.cfg.obs_default_radius])

        c = self.cfg
        vel_cmd: list[float] = [0.0, 0.0, 0.0]
        joy_x: float = 0.0

        # ── gait type switch (exact C++ logic) ──────────────

        if gait_type == 0:  # CROUCH
            vel_cmd = [0.0, 0.0, 0.0]

        elif gait_type == 1:  # WALK_POS
            apf_target = action_global
            if obstacles:
                apf_target = self.avoid_obstacles_apf(robot_global, action_global, obstacles)
            vel_cmd = self.generate_velocity(robot_global, apf_target)

            # Deadband at small errors
            dx = robot_global[0] - action_global[0]
            dy = robot_global[1] - action_global[1]
            dz = _adjust_rad_range(robot_global[2] - action_global[2])
            dist = math.hypot(dx, dy)
            if dist < c.vel_gen_deadband:
                vel_cmd[0] = 0.0
                vel_cmd[1] = 0.0
            if abs(dz) < c.vel_gen_deadband_yaw:
                vel_cmd[2] = 0.0
            # Arrival → switch to crouch (gait_type modified in-place for caller)
            if dist < c.gait1_distance_stop and abs(dz) < c.gait1_yaw_deadband:
                pass  # caller reads gait_type from bodyCmd; we don't mutate it

        elif gait_type == 2:  # KICK_BALL
            face_ball_angle = math.atan2(ball_global[1] - robot_global[1],
                                         ball_global[0] - robot_global[0])
            face_ball_angle_error = _adjust_rad_range(face_ball_angle - robot_global[2])
            face_goal_angle_error = _adjust_rad_range(action_global[2] - robot_global[2])

            ball_dist = _vec_mag(ball_field)

            if ball_dist > c.close_to_ball:
                # Phase 1: approach ball, facing it
                current_goal = [ball_global[0], ball_global[1], face_ball_angle]
                vel_cmd = self.generate_velocity(robot_global, current_goal)
            elif abs(face_ball_angle_error) > _deg2rad(c.dribble_face_ball_tolerance_deg):
                # Phase 2: close, turn to face ball
                wz = abs(face_ball_angle_error) * c.dribble_kp_angle
                wz = max(min(wz, c.max_angular_speed), c.min_angular_speed)
                if face_ball_angle_error < 0:
                    wz = -wz
                vel_cmd = [0.0, 0.0, wz]
            elif abs(face_goal_angle_error) > _deg2rad(c.dribble_face_goal_tolerance_deg):
                # Phase 3: facing ball, rotate around it to face goal
                sign = -1.0 if face_goal_angle_error > 0 else 1.0
                vy = sign * abs(face_goal_angle_error) / abs(face_goal_angle_error) * c.rotate_vy
                if abs(face_goal_angle_error) < 1e-6:
                    vy = 0.0
                else:
                    vy = -abs(face_goal_angle_error) / face_goal_angle_error * c.rotate_vy
                wz = -vy / (c.close_to_ball * 0.75)
                vel_cmd = [c.x_add, vy, wz + c.yaw_add]
            elif ball_field[0] > 0.3:
                # Phase 4: push forward
                vel_cmd = [c.min_linear_speed, 0.0, 0.0]
            else:
                # Trigger kick
                vel_cmd = [0.0, 0.0, 0.0]
                joy_x = 1.0

        elif gait_type == 3:  # DRIBBLE
            face_ball_angle = math.atan2(ball_global[1] - robot_global[1],
                                         ball_global[0] - robot_global[0])
            face_ball_angle_error = _adjust_rad_range(face_ball_angle - robot_global[2])
            face_goal_angle_error = _adjust_rad_range(action_global[2] - robot_global[2])

            dribble_face_ball_tol = _deg2rad(c.dribble_face_ball_tolerance_deg)
            dribble_face_goal_tol = _deg2rad(c.dribble_face_goal_tolerance_deg)

            ball_dist = _vec_mag(ball_field)

            # Goal-yaw locking (prevents oscillation from vision jitter)
            if (not self.goal_yaw_locked
                    and ball_dist <= c.close_to_ball
                    and abs(face_ball_angle_error) <= dribble_face_ball_tol
                    and abs(face_goal_angle_error) > dribble_face_goal_tol):
                self.locked_goal_yaw = action_global[2]
                self.goal_yaw_locked = True

            effective_goal_yaw = (self.locked_goal_yaw if self.goal_yaw_locked
                                  else action_global[2])
            effective_face_goal_angle_error = _adjust_rad_range(
                effective_goal_yaw - robot_global[2])

            if ball_dist > c.close_to_ball:
                # Phase 1: approach ball
                self.goal_yaw_locked = False
                self.face_goal_hysteresis_active = False
                current_goal = [ball_global[0], ball_global[1], face_ball_angle]
                if obstacles:
                    apf_goal = self.avoid_obstacles_apf(robot_global, current_goal, obstacles)
                    vel_cmd = self.generate_velocity(robot_global, apf_goal)
                else:
                    vel_cmd = self.generate_velocity(robot_global, current_goal)

            elif abs(face_ball_angle_error) > dribble_face_ball_tol:
                # Phase 2: face ball
                self.goal_yaw_locked = False
                wz = abs(face_ball_angle_error) * c.dribble_kp_angle
                wz = max(min(wz, c.max_angular_speed), c.min_angular_speed)
                if face_ball_angle_error < 0:
                    wz = -wz
                vx = c.rotate_x_kp * (ball_field[0] - c.rotate_ball_x_target)
                vel_cmd = [vx, 0.0, wz]

            elif abs(effective_face_goal_angle_error) > dribble_face_goal_tol:
                # Phase 3: face goal (with hysteresis)
                ball_y = effective_face_goal_angle_error / 3.0
                if abs(ball_y) > c.dribble_face_goal_enter_tol_y:
                    self.face_goal_hysteresis_active = True
                elif abs(ball_y) < c.dribble_face_goal_exit_tol_y:
                    self.face_goal_hysteresis_active = False

                vy_mag = (c.dribble_face_goal_large_vy if self.face_goal_hysteresis_active
                          else c.dribble_face_goal_small_vy)
                wz_factor = (c.dribble_face_goal_wz_factor_large
                             if self.face_goal_hysteresis_active
                             else c.dribble_face_goal_wz_factor_small)

                vy = -vy_mag if effective_face_goal_angle_error > 0 else vy_mag
                wz = -vy / c.close_to_ball * wz_factor
                vx = c.rotate_x_kp * (ball_field[0] - c.rotate_ball_x_target)
                vel_cmd = [vx, vy, wz + c.yaw_add]

            else:
                # Phase 4: push ball forward
                vx = c.min_linear_speed * 2.0
                vy = c.push_y_kp * ball_field[1]
                vel_cmd = [vx, vy, 0.0]

        elif gait_type == 4:  # TURN
            turn_angle_error = _adjust_rad_range(action_global[2] - robot_global[2])
            wz = turn_angle_error * c.dribble_kp_angle
            if abs(turn_angle_error) <= c.turn_angle_tolerance:
                wz = 0.0
            else:
                if wz >= 0:
                    wz = max(min(wz, c.max_angular_speed), c.min_angular_speed)
                else:
                    wz = max(min(wz, -c.min_angular_speed), -c.max_angular_speed)
            vel_cmd = [0.0, 0.0, wz]

        # ── Dribble phase detection + striker role lock ──────
        curr_phase = 0
        if gait_type == 3:
            ball_dist = _vec_mag(ball_field)
            face_ball_angle = math.atan2(ball_global[1] - robot_global[1],
                                         ball_global[0] - robot_global[0])
            face_ball_angle_error = _adjust_rad_range(face_ball_angle - robot_global[2])
            face_goal_angle_error = _adjust_rad_range(action_global[2] - robot_global[2])

            if ball_dist > c.close_to_ball:
                curr_phase = 1
            elif abs(face_ball_angle_error) > _deg2rad(c.dribble_face_ball_tolerance_deg):
                curr_phase = 2
            elif abs(face_goal_angle_error) > _deg2rad(c.dribble_face_goal_tolerance_deg):
                curr_phase = 3
            else:
                curr_phase = 4

        striker_role_locked = False
        if curr_phase >= 3:
            striker_role_locked = True
        elif self.prev_dribble_phase >= 3 and curr_phase < self.prev_dribble_phase:
            striker_role_locked = False

        self.prev_dribble_phase = curr_phase

        planner_info = PlannerInfo(
            striker_role_locked=striker_role_locked,
            dribble_phase=curr_phase,
        )

        return vel_cmd, planner_info, joy_x
