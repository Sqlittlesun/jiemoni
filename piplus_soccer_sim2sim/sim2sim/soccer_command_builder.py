# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Soccer command builder for PiPlus sim2sim transfer.

Reproduces the (7,) SoccerCommand used at training time, evaluated live
against the actual MuJoCo robot + ball state.

Command layout (per env, all in robot yaw-base frame):

    [0] vx_b              linear-x velocity command
    [1] vy_b              linear-y velocity command
    [2] wz_b              yaw-rate command
    [3] ball_x_b          ball x in robot yaw-base frame   (ALWAYS live)
    [4] ball_y_b          ball y in robot yaw-base frame   (ALWAYS live)
    [5] kick_dir_yaw_b    desired kick yaw in robot yaw-base frame
    [6] kick_speed_target desired ball speed

Three roles match the training env:
    * "walk"           : (vx, vy, wz) command, ball far away, kick slot 0.
    * "kick"           : vel = 0, ball in front, kick_dir / kick_speed live.
    * "approach_kick"  : closed-loop heading toward the ball; once the robot
                         is within `kick_zone_radius` it latches into kick
                         mode (vel = 0, kick slot live), exactly like training.
"""

from __future__ import annotations

import math

import numpy as np


def _wrap_to_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class SoccerCommandBuilder:
    """Build the live 7-dim soccer command, mirroring the training SoccerCommand."""

    NUM_COMMANDS = 7

    def __init__(
        self,
        mode: str = "kick",
        vel_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0),
        kick_dir_yaw_w: float = 0.0,
        kick_speed: float = 1.5,
        # approach_kick closed-loop gains (match SoccerCommandCfg defaults)
        approach_kick_zone_radius: float = 1.0,
        approach_speed_vx: float = 0.8,
        approach_kp_wz: float = 2.0,
        approach_max_wz: float = 1.5,
    ):
        mode = str(mode).lower()
        if mode not in ("walk", "kick", "approach_kick"):
            raise ValueError(f"Unknown soccer mode '{mode}'")
        self.mode = mode

        self.vel_cmd = np.asarray(vel_cmd, dtype=np.float32).reshape(3)
        # The user-facing kick direction is given in WORLD yaw; the target is a
        # point `kick_speed` metres along that heading from the ball, frozen at
        # the moment the kick becomes active (matches training `target_pos_w`).
        self.kick_dir_yaw_w = float(kick_dir_yaw_w)
        self.kick_speed = float(kick_speed)

        self.kick_zone_radius = float(approach_kick_zone_radius)
        self.approach_speed_vx = float(approach_speed_vx)
        self.approach_kp_wz = float(approach_kp_wz)
        self.approach_max_wz = float(approach_max_wz)

        self._in_kick_zone = False
        self._target_pos_w = np.zeros(2, dtype=np.float64)
        self._target_frozen = False

    # ------------------------------------------------------------------
    def reset(self):
        self._in_kick_zone = False
        self._target_frozen = False
        self._target_pos_w[:] = 0.0

    def set_velocity(self, vel_cmd: np.ndarray):
        self.vel_cmd = np.asarray(vel_cmd, dtype=np.float32).reshape(3)

    # ------------------------------------------------------------------
    def _freeze_target(self, ball_xy_w: np.ndarray):
        """Freeze the kick target point = ball + kick_speed along kick heading."""
        self._target_pos_w[0] = ball_xy_w[0] + self.kick_speed * math.cos(self.kick_dir_yaw_w)
        self._target_pos_w[1] = ball_xy_w[1] + self.kick_speed * math.sin(self.kick_dir_yaw_w)
        self._target_frozen = True

    # ------------------------------------------------------------------
    def compute(
        self,
        robot_pos_w: np.ndarray,
        robot_yaw_w: float,
        ball_pos_w: np.ndarray,
    ) -> np.ndarray:
        """Return the live (7,) soccer command.

        Args:
            robot_pos_w: robot base (root) world position (3,).
            robot_yaw_w: robot base yaw angle in world frame (rad).
            ball_pos_w:  ball world position (3,).
        """
        robot_xy = np.asarray(robot_pos_w, dtype=np.float64)[:2]
        ball_xy = np.asarray(ball_pos_w, dtype=np.float64)[:2]

        cos_y = math.cos(robot_yaw_w)
        sin_y = math.sin(robot_yaw_w)

        # Ball position in robot yaw-base frame (Rz(-yaw) @ (ball - robot)).
        dx = ball_xy[0] - robot_xy[0]
        dy = ball_xy[1] - robot_xy[1]
        ball_x_b = cos_y * dx + sin_y * dy
        ball_y_b = -sin_y * dx + cos_y * dy

        cmd = np.zeros(self.NUM_COMMANDS, dtype=np.float32)
        cmd[3] = ball_x_b
        cmd[4] = ball_y_b

        dist_ball = math.hypot(dx, dy)

        # -------------------- role-dependent slots --------------------
        if self.mode == "walk":
            cmd[0:3] = self.vel_cmd
            # kick slot stays 0
            return cmd

        if self.mode == "approach_kick":
            # Update the kick-zone latch FIRST (matches training: the latch is
            # refreshed before the phase decision, so the entry step already
            # behaves as a kick step).
            if not self._in_kick_zone and dist_ball < self.kick_zone_radius:
                self._in_kick_zone = True
                self._freeze_target(ball_xy)

            if not self._in_kick_zone:
                # Closed-loop heading control toward the ball (approach phase).
                yaw_err = math.atan2(ball_y_b, ball_x_b)
                wz_face = float(np.clip(self.approach_kp_wz * yaw_err,
                                        -self.approach_max_wz, self.approach_max_wz))
                vx_face = max(math.cos(yaw_err), 0.0) * self.approach_speed_vx
                cmd[0] = vx_face
                cmd[1] = 0.0
                cmd[2] = wz_face
                return cmd
            # else: fall through to kick slot below

        # ---- kick mode, OR approach_kick after latching into the zone ----
        if not self._target_frozen:
            self._freeze_target(ball_xy)

        # vel forced to 0 in kick phase
        cmd[0:3] = 0.0

        # kick direction in robot yaw-base frame
        to_target = self._target_pos_w - ball_xy
        dir_yaw_w = math.atan2(to_target[1], to_target[0])
        cmd[5] = _wrap_to_pi(dir_yaw_w - robot_yaw_w)
        cmd[6] = self.kick_speed
        return cmd