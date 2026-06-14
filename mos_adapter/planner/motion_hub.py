from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from mos_adapter.compat.messages import ActionCommand, BodyCommand, Joy, PlannerInfo, Vector3, VisionInfo


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _adjust_rad(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


@dataclass
class MotionCommConfig:
    vel_gen_deadband: float = 0.14
    vel_gen_deadband_yaw: float = 0.2
    vel_gen_kp: float = 0.5
    vel_gen_kp_yaw: float = 0.57
    vel_gen_vx_min: float = 0.4
    vel_gen_vx_max: float = 1.5
    vel_gen_vy_min: float = 0.4
    vel_gen_vy_max: float = 1.0
    vel_gen_wz_min: float = 0.75
    vel_gen_wz_max: float = 1.0
    gait1_distance_stop: float = 0.14
    gait1_yaw_deadband: float = 0.2
    close_to_ball: float = 0.75
    dribble_face_ball_tolerance_deg: float = 20.0
    dribble_face_goal_tolerance_deg: float = 10.0
    dribble_kp_angle: float = 1.5
    max_angular_speed: float = 1.0
    min_angular_speed: float = 0.75
    min_linear_speed: float = 0.4
    rotate_vy: float = 0.5
    x_add: float = 0.0
    yaw_add: float = 0.0
    turn_angle_tolerance: float = 0.174
    rotate_ball_x_target: float = 0.45
    rotate_x_kp: float = 1.0
    push_y_kp: float = 2.0
    dribble_push_vx_min: float = 0.4
    dribble_push_vx_max: float = 1.2
    dribble_face_goal_enter_tol_y: float = 0.15
    dribble_face_goal_exit_tol_y: float = 0.08
    dribble_face_goal_large_vy: float = 0.45
    dribble_face_goal_small_vy: float = 0.32
    dribble_face_goal_wz_factor_large: float = 1.3
    dribble_face_goal_wz_factor_small: float = 1.1
    obs_default_radius: float = 0.5


@dataclass
class PlannerOutput:
    cmd_vel: Tuple[float, float, float]
    joy: Joy
    planner_info: PlannerInfo
    kick: bool = False
    head_cmd: object = None
    gait_type: int = 0
    dribble_phase: int = 0


class MotionHubPlanner:
    """Python port of MOS dplanner motion_hub_communicator gait logic.

    The real robot source remains ``MOS/core/src/dplanner/src/motion_hub_communicator.cpp``.
    Keep units at this class boundary compatible with MOS messages:
    VisionInfo and ActionCommand use cm / deg, planner output uses m/s and rad/s.
    """

    def __init__(self, config: MotionCommConfig | None = None) -> None:
        self.config = config or MotionCommConfig()
        self.prev_dribble_phase = 0
        self.goal_yaw_locked = False
        self.locked_goal_yaw = 0.0
        self.face_goal_hysteresis_active = False

    def step(self, vision: VisionInfo, action: ActionCommand) -> PlannerOutput:
        joy = Joy()
        body = action.bodyCmd if action.bodyCmd is not None else BodyCommand()
        robot = self._robot_global(vision.robot_pos)
        ball_global = [vision.ball_global.x / 100.0, vision.ball_global.y / 100.0]
        ball_field = [vision.ball_field.x / 100.0, vision.ball_field.y / 100.0]
        action_global = [body.x / 100.0, body.y / 100.0, _deg_to_rad(body.t), float(getattr(body, "power", 0.0))]
        gait_type = int(getattr(body, "gait_type", BodyCommand.CROUCH))
        obstacles = self._obstacles(vision)
        vel = [0.0, 0.0, 0.0]
        phase = 0

        if gait_type == BodyCommand.CROUCH:
            vel = [0.0, 0.0, 0.0]
        elif gait_type == BodyCommand.WALK_POS:
            target = action_global[:3]
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            vel = self.generate_velocity(robot, target)
            dx = robot[0] - action_global[0]
            dy = robot[1] - action_global[1]
            dz = _adjust_rad(robot[2] - action_global[2])
            dist = math.hypot(dx, dy)
            if dist < self.config.vel_gen_deadband:
                vel[0] = 0.0
                vel[1] = 0.0
            if abs(dz) < self.config.vel_gen_deadband_yaw:
                vel[2] = 0.0
        elif gait_type == BodyCommand.DRIBBLE:
            vel, phase = self._dribble(robot, ball_global, ball_field, action_global, obstacles)
        elif gait_type == BodyCommand.TURN:
            err = _adjust_rad(action_global[2] - robot[2])
            wz = err * self.config.dribble_kp_angle
            if abs(err) <= self.config.turn_angle_tolerance:
                wz = 0.0
            elif err >= 0:
                wz = _clamp(wz, self.config.min_angular_speed, self.config.max_angular_speed)
            else:
                wz = _clamp(wz, -self.config.max_angular_speed, -self.config.min_angular_speed)
            vel = [0.0, 0.0, wz]
        elif gait_type == BodyCommand.KICK_BALL:
            vel, kick = self._kick_ball(robot, ball_global, ball_field, action_global)
            joy.x = 1.0 if kick else 0.0
        else:
            vel = [0.0, 0.0, 0.0]

        striker_role_locked = phase >= 3
        planner_info = PlannerInfo(striker_role_locked=striker_role_locked, dribble_phase=phase)
        self.prev_dribble_phase = phase
        return PlannerOutput(
            cmd_vel=(float(vel[0]), float(vel[1]), float(vel[2])),
            joy=joy,
            planner_info=planner_info,
            kick=bool(joy.x > 0.5),
            head_cmd=action.headCmd,
            gait_type=gait_type,
            dribble_phase=phase,
        )

    def generate_velocity(self, current_pose: Sequence[float], target_pose: Sequence[float]) -> List[float]:
        if len(current_pose) < 3 or len(target_pose) < 3:
            return [0.0, 0.0, 0.0]
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y, target_yaw = target_pose[:3]
        e_x_global = target_x - current_x
        e_y_global = target_y - current_y
        angle_error = _adjust_rad(target_yaw - current_yaw)
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = e_x_global * cos_yaw + e_y_global * sin_yaw
        e_y_local = -e_x_global * sin_yaw + e_y_global * cos_yaw

        vx = self._axis_velocity(e_x_local, self.config.vel_gen_deadband, self.config.vel_gen_kp, self.config.vel_gen_vx_min, self.config.vel_gen_vx_max)
        vy = self._axis_velocity(e_y_local, self.config.vel_gen_deadband, self.config.vel_gen_kp, self.config.vel_gen_vy_min, self.config.vel_gen_vy_max)
        wz = self._axis_velocity(angle_error, self.config.vel_gen_deadband_yaw, self.config.vel_gen_kp_yaw, self.config.vel_gen_wz_min, self.config.vel_gen_wz_max)
        return [vx, vy, wz]

    @staticmethod
    def _axis_velocity(error: float, deadband: float, kp: float, v_min: float, v_max: float) -> float:
        if abs(error) < deadband:
            return 0.0
        raw = kp * error
        if raw > 0:
            return _clamp(raw, v_min, v_max)
        return _clamp(raw, -v_max, -v_min)

    def avoid_obstacles_apf(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
        obstacles: Sequence[Sequence[float]],
        influence_radius: float = 1.7,
        rep_gain: float = 0.5,
    ) -> List[float]:
        if len(current_pose) < 3 or len(target_pose) < 3 or not obstacles:
            return list(target_pose)
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y = target_pose[:2]
        dx = target_x - current_x
        dy = target_y - current_y
        target_dist = math.hypot(dx, dy)
        if target_dist < 0.3:
            return list(target_pose)

        tx_g = dx / target_dist
        ty_g = dy / target_dist
        lx_g = -ty_g
        ly_g = tx_g
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = dx * cos_yaw + dy * sin_yaw
        e_y_local = -dx * sin_yaw + dy * cos_yaw
        tx_l = e_x_local / target_dist
        ty_l = e_y_local / target_dist

        f_left = 0.0
        f_right = 0.0
        for obs in obstacles:
            if len(obs) < 3:
                continue
            ox, oy, radius = obs[:3]
            d_long = ox * tx_l + oy * ty_l
            if d_long < 0:
                continue
            rho = math.hypot(ox, oy) - radius
            if rho >= influence_radius or rho < 0.01:
                continue
            d_perp = ox * ty_l - oy * tx_l
            force = rep_gain * (1.0 / rho - 1.0 / influence_radius) / (rho * rho)
            if abs(d_perp) < 0.05 or d_perp > 0:
                f_right += force
            else:
                f_left += force

        lateral_shift = 0.0
        if f_left > f_right:
            lateral_shift = -f_left
        elif f_right > f_left:
            lateral_shift = f_right
        elif f_left > 0:
            lateral_shift = f_right
        lateral_shift *= min(1.0, target_dist / 1.0)
        lateral_shift = _clamp(lateral_shift, -1.0, 1.0)
        out = list(target_pose)
        out[0] = target_x + lateral_shift * lx_g
        out[1] = target_y + lateral_shift * ly_g
        return out

    def _dribble(
        self,
        robot: Sequence[float],
        ball_global: Sequence[float],
        ball_field: Sequence[float],
        action_global: Sequence[float],
        obstacles: Sequence[Sequence[float]],
    ) -> Tuple[List[float], int]:
        cfg = self.config
        close_to_ball = cfg.close_to_ball
        face_ball_angle = math.atan2(ball_global[1] - robot[1], ball_global[0] - robot[0])
        face_ball_error = _adjust_rad(face_ball_angle - robot[2])
        face_goal_error = _adjust_rad(action_global[2] - robot[2])
        ball_distance = math.hypot(ball_field[0], ball_field[1])
        face_ball_tol = _deg_to_rad(cfg.dribble_face_ball_tolerance_deg)
        face_goal_tol = _deg_to_rad(cfg.dribble_face_goal_tolerance_deg)

        if (
            not self.goal_yaw_locked
            and ball_distance <= close_to_ball
            and abs(face_ball_error) <= face_ball_tol
            and abs(face_goal_error) > face_goal_tol
        ):
            self.locked_goal_yaw = action_global[2]
            self.goal_yaw_locked = True

        effective_goal_yaw = self.locked_goal_yaw if self.goal_yaw_locked else action_global[2]
        effective_face_goal_error = _adjust_rad(effective_goal_yaw - robot[2])

        if ball_distance > close_to_ball:
            self.goal_yaw_locked = False
            self.face_goal_hysteresis_active = False
            target = [ball_global[0], ball_global[1], face_ball_angle]
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            return self.generate_velocity(robot, target), 1

        # if abs(face_ball_error) > face_ball_tol:
        if (abs(face_ball_error) > face_ball_tol and self.prev_dribble_phase != 3) or \
            (abs(face_ball_error) > 3 * face_ball_tol and self.prev_dribble_phase == 3):
            wz = _clamp(abs(face_ball_error) * cfg.dribble_kp_angle, cfg.min_angular_speed, cfg.max_angular_speed)
            if face_ball_error < 0:
                wz = -wz
            vx = cfg.rotate_x_kp * (ball_field[0] - cfg.rotate_ball_x_target)
            print(f"PHASE 2: {vx}, 0.0, {wz}")
            return [vx, 0.0, wz], 2

        if abs(effective_face_goal_error) > face_goal_tol:
            ball_y = effective_face_goal_error / 3.0
            # if abs(ball_y) > cfg.dribble_face_goal_enter_tol_y:
            #     self.face_goal_hysteresis_active = True
            # elif abs(ball_y) < cfg.dribble_face_goal_exit_tol_y:
            #     self.face_goal_hysteresis_active = False
            face_goal_hysteresis_active = True
            vy_mag = cfg.dribble_face_goal_large_vy if self.face_goal_hysteresis_active else cfg.dribble_face_goal_small_vy
            wz_factor = cfg.dribble_face_goal_wz_factor_large if self.face_goal_hysteresis_active else cfg.dribble_face_goal_wz_factor_small
            vy = -vy_mag if effective_face_goal_error > 0 else vy_mag
            wz = -vy / close_to_ball * wz_factor + cfg.yaw_add
            vx = cfg.rotate_x_kp * (ball_field[0] - cfg.rotate_ball_x_target)
            # return [vx, vy, wz], 3
            print(f"PHASE 3: {vx}, {vy}, {wz}")
            return [vx, vy, wz], 3

        push_power = _clamp(action_global[3] if len(action_global) > 3 else 0.5, 0.0, 1.0)
        vx = cfg.dribble_push_vx_min + (cfg.dribble_push_vx_max - cfg.dribble_push_vx_min) * push_power
        vy = cfg.push_y_kp * ball_field[1]
        return [vx, vy, 0.0], 4

    def _kick_ball(
        self,
        robot: Sequence[float],
        ball_global: Sequence[float],
        ball_field: Sequence[float],
        action_global: Sequence[float],
    ) -> Tuple[List[float], bool]:
        cfg = self.config
        close_to_ball = cfg.close_to_ball
        face_ball_angle = math.atan2(ball_global[1] - robot[1], ball_global[0] - robot[0])
        face_ball_error = _adjust_rad(face_ball_angle - robot[2])
        face_goal_error = _adjust_rad(action_global[2] - robot[2])
        ball_distance = math.hypot(ball_field[0], ball_field[1])
        face_ball_tol = _deg_to_rad(cfg.dribble_face_ball_tolerance_deg)
        face_goal_tol = _deg_to_rad(cfg.dribble_face_goal_tolerance_deg)

        if ball_distance > close_to_ball:
            return self.generate_velocity(robot, [ball_global[0], ball_global[1], face_ball_angle]), False
        if abs(face_ball_error) > face_ball_tol:
            wz = _clamp(abs(face_ball_error) * cfg.dribble_kp_angle, cfg.min_angular_speed, cfg.max_angular_speed)
            return [0.0, 0.0, -wz if face_ball_error < 0 else wz], False
        if abs(face_goal_error) > face_goal_tol:
            vy = -math.copysign(cfg.rotate_vy, face_goal_error)
            wz = -vy / (close_to_ball * 0.75)
            return [cfg.x_add, vy, wz + cfg.yaw_add], False
        if ball_field[0] > 0.3:
            return [cfg.min_linear_speed, 0.0, 0.0], False
        return [0.0, 0.0, 0.0], True

    @staticmethod
    def _robot_global(robot_pos: Vector3) -> List[float]:
        return [robot_pos.x / 100.0, robot_pos.y / 100.0, _deg_to_rad(robot_pos.z)]

    def _obstacles(self, vision: VisionInfo) -> List[List[float]]:
        if not vision.see_obstacle:
            return []
        return [[obs.x / 100.0, obs.y / 100.0, self.config.obs_default_radius] for obs in vision.obstacles_field]

