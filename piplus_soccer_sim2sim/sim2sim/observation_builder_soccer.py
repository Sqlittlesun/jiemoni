# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Observation builder for PiPlus *soccer* sim2sim transfer.

Unlike the parkour transfer there is **no depth camera**. The policy is a
plain MLP whose single flattened input is the history-stacked proprioception
plus the 7-dim soccer command.

Per control step, in the exact PolicyCfg term order (concatenate_terms=False
flattens each term with `flatten_history_dim=True`, history-major):

    base_ang_vel      (3)  * ang_vel_scale (0.25)
    projected_gravity (3)
    soccer_command    (7)
    joint_pos_rel     (num_joints)
    joint_vel         (num_joints) * joint_vel_scale (0.05)
    actions           (num_joints)

With num_history = 8 and num_joints = 22 the flattened observation is

    8 * (3 + 3 + 7 + 22 + 22 + 22) = 8 * 79 = 632.
"""

from __future__ import annotations

from collections import deque

import numpy as np


class SoccerObservationBuilder:
    """Build history-stacked proprio + command observation for ONNX inference."""

    def __init__(
        self,
        default_joint_pos_isaac: np.ndarray,
        num_history: int = 8,
        history_steps: int = 1,
        num_commands: int = 7,
        ang_vel_scale: float = 0.25,
        joint_vel_scale: float = 0.05,
        newest_first: bool = False,
    ):
        self.num_history = int(num_history)
        self.history_steps = max(int(history_steps), 1)
        self.num_commands = int(num_commands)
        # If True, history is flattened newest->oldest instead of oldest->newest.
        self.newest_first = bool(newest_first)

        self.default_joint_pos = np.asarray(default_joint_pos_isaac, dtype=np.float32).reshape(-1)
        self.num_joints = len(self.default_joint_pos)

        self.ang_vel_scale = float(ang_vel_scale)
        self.joint_vel_scale = float(joint_vel_scale)

        # proprio_dim = num_history * (3 + 3 + num_commands + 3 * num_joints)
        self.proprio_dim = self.num_history * (6 + self.num_commands + 3 * self.num_joints)

        self._init_buffers()
        self.step_count = 0
        self.last_action = np.zeros(self.num_joints, dtype=np.float32)

    # ------------------------------------------------------------------
    def _init_buffers(self):
        max_size = self.num_history * self.history_steps + 1

        self.base_ang_vel_buf = deque(maxlen=max_size)
        self.proj_gravity_buf = deque(maxlen=max_size)
        self.command_buf = deque(maxlen=max_size)
        self.joint_pos_buf = deque(maxlen=max_size)
        self.joint_vel_buf = deque(maxlen=max_size)
        self.action_buf = deque(maxlen=max_size)

        for _ in range(max_size):
            self.base_ang_vel_buf.append(np.zeros(3, dtype=np.float32))
            self.proj_gravity_buf.append(np.array([0.0, 0.0, -1.0], dtype=np.float32))
            self.command_buf.append(np.zeros(self.num_commands, dtype=np.float32))
            self.joint_pos_buf.append(np.zeros(self.num_joints, dtype=np.float32))
            self.joint_vel_buf.append(np.zeros(self.num_joints, dtype=np.float32))
            self.action_buf.append(np.zeros(self.num_joints, dtype=np.float32))

    def reset(self, command: np.ndarray | None = None):
        self._init_buffers()
        self.step_count = 0
        self.last_action = np.zeros(self.num_joints, dtype=np.float32)
        if command is not None:
            command = np.asarray(command, dtype=np.float32).reshape(self.num_commands)
            for idx in range(len(self.command_buf)):
                self.command_buf[idx] = command.copy()

    # ------------------------------------------------------------------
    def update(
        self,
        base_ang_vel: np.ndarray,
        base_quat: np.ndarray,
        joint_pos: np.ndarray,
        joint_vel: np.ndarray,
        action: np.ndarray,
        command: np.ndarray,
    ):
        """Push new data (already expressed in policy joint order)."""
        joint_pos = np.asarray(joint_pos, dtype=np.float32).reshape(-1)
        joint_vel = np.asarray(joint_vel, dtype=np.float32).reshape(-1)
        action = np.asarray(action, dtype=np.float32).reshape(-1)
        if len(joint_pos) != self.num_joints or len(joint_vel) != self.num_joints or len(action) != self.num_joints:
            raise ValueError(
                "Joint observation/action size mismatch: "
                f"expected {self.num_joints}, got pos={len(joint_pos)}, vel={len(joint_vel)}, action={len(action)}"
            )

        joint_pos_rel = joint_pos - self.default_joint_pos
        proj_grav = self._quat_to_projected_gravity(base_quat)

        self.base_ang_vel_buf.append(np.asarray(base_ang_vel, dtype=np.float32).reshape(3))
        self.proj_gravity_buf.append(proj_grav.astype(np.float32))
        self.command_buf.append(np.asarray(command, dtype=np.float32).reshape(self.num_commands))
        self.joint_pos_buf.append(joint_pos_rel.astype(np.float32))
        self.joint_vel_buf.append(joint_vel.astype(np.float32))
        self.action_buf.append(action.astype(np.float32))

        self.last_action = action.astype(np.float32)
        self.step_count += 1

    # ------------------------------------------------------------------
    def get_observation(self) -> dict[str, np.ndarray]:
        """Return {'proprio': (1, proprio_dim)} matching the ONNX actor input."""
        indices = []
        for hist_idx in range(self.num_history):
            buffer_idx = -(1 + hist_idx * self.history_steps)
            buffer_idx = max(buffer_idx, -len(self.base_ang_vel_buf))
            indices.append(buffer_idx)
        if not self.newest_first:
            indices = indices[::-1]  # default: oldest -> newest
        # else: keep newest -> oldest

        ang_vel = np.stack([self.base_ang_vel_buf[idx] for idx in indices])
        gravity = np.stack([self.proj_gravity_buf[idx] for idx in indices])
        command = np.stack([self.command_buf[idx] for idx in indices])
        joint_pos = np.stack([self.joint_pos_buf[idx] for idx in indices])
        joint_vel = np.stack([self.joint_vel_buf[idx] for idx in indices])
        actions = np.stack([self.action_buf[idx] for idx in indices])

        proprio = np.concatenate(
            [
                (ang_vel * self.ang_vel_scale).flatten(),
                gravity.flatten(),
                command.flatten(),
                joint_pos.flatten(),
                (joint_vel * self.joint_vel_scale).flatten(),
                actions.flatten(),
            ]
        ).astype(np.float32)

        return {"proprio": proprio[np.newaxis, :]}

    # ------------------------------------------------------------------
    @staticmethod
    def _quat_to_projected_gravity(quat: np.ndarray) -> np.ndarray:
        """Convert quaternion [w, x, y, z] to projected gravity in body frame."""
        w, x, y, z = np.asarray(quat, dtype=np.float32).reshape(4)
        rotation = np.array(
            [
                [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
                [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
                [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y],
            ],
            dtype=np.float32,
        )
        return rotation.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
