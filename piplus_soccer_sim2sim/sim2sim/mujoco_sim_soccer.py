# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""MuJoCo simulation wrapper for the PiPlus *soccer* sim2sim transfer.

Differences vs the parkour wrapper:
  * the scene contains a free-body **ball** in addition to the robot;
  * the IMU lives on ``base_link`` for the 22-DOF H0W robot,
    so angular velocity is read in that body's local frame and projected
    gravity uses that body's world orientation;
  * helpers expose the ball world pose and the robot root yaw so the command
    builder can compute ``ball_x_b / ball_y_b`` in the robot yaw-base frame.

Reuses the parkour ``actuator`` / ``joint_mapping`` modules unchanged (the
soccer action scale 0.25*effort/kp and PD gains are identical).
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

try:
    from .actuator import ActuatorProfile, get_actuator_profile
    from .joint_mapping import build_joint_map
except ImportError:
    from actuator import ActuatorProfile, get_actuator_profile
    from joint_mapping import build_joint_map


class SoccerMuJoCoSim:
    """MuJoCo simulation with programmatic PD control + a free-body ball."""

    def __init__(
        self,
        joint_names_isaac: tuple[str, ...] | list[str],
        default_joint_pos_isaac: np.ndarray,
        action_scale_isaac: np.ndarray,
        xml_path: str,
        robot_variant: str = "PiPlus_S_12L8A0G2H0W",
        control_dt: float = 0.02,
        sim_dt: float = 0.005,
        init_height: float = 0.40,
        imu_body_name: str = "base_link",
        ball_body_name: str = "ball",
        ball_radius: float = 0.11,
        imu_ang_vel_world: bool = True,
        solver_iterations: int = 10,
        solver_ls_iterations: int = 20,
        actuator_profile_isaac: ActuatorProfile | None = None,
    ):
        self.joint_names_isaac = tuple(str(name) for name in joint_names_isaac)
        self.default_joint_pos_isaac = np.asarray(default_joint_pos_isaac, dtype=np.float32).reshape(-1)
        self.action_scale_isaac = np.asarray(action_scale_isaac, dtype=np.float32).reshape(-1)
        self.num_joints = len(self.joint_names_isaac)
        if len(self.default_joint_pos_isaac) != self.num_joints:
            raise ValueError(
                f"default_joint_pos length mismatch: expected {self.num_joints}, got {len(self.default_joint_pos_isaac)}"
            )
        if len(self.action_scale_isaac) != self.num_joints:
            raise ValueError(
                f"action_scale length mismatch: expected {self.num_joints}, got {len(self.action_scale_isaac)}"
            )

        self.robot_variant = robot_variant
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)

        self.model.opt.timestep = sim_dt
        self.model.opt.iterations = solver_iterations
        self.model.opt.ls_iterations = solver_ls_iterations
        self.model.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
        self.control_dt = control_dt
        self.sim_dt = sim_dt
        self.control_decimation = int(round(control_dt / sim_dt))
        self.init_height = init_height
        self.ball_radius = float(ball_radius)
        self.imu_ang_vel_world = bool(imu_ang_vel_world)

        self._setup_joint_indices()
        self._setup_imu(imu_body_name)
        self._setup_ball(ball_body_name)

        self.actuator_profile_isaac = actuator_profile_isaac or get_actuator_profile(
            self.joint_names_isaac, robot_variant=robot_variant
        )
        self._cache_per_joint_arrays()
        self._override_joint_params()

        self.target_pos = self.default_joint_pos_mujoco.copy()
        self.fall_height_threshold = 0.2

        # reusable scratch buffer for mj_objectVelocity
        self._objvel = np.zeros(6, dtype=np.float64)

        print(
            f"Soccer MuJoCo sim ({robot_variant}): dt={sim_dt}, control_dt={control_dt}, "
            f"decimation={self.control_decimation}, imu={imu_body_name}, ball={ball_body_name}"
        )
        print(f"Joints: {self.num_joints}, model joints: {self.model_joint_names}")

    # ------------------------------------------------------------------
    def _setup_joint_indices(self):
        """Find qpos/qvel indices for actuated joints; skip ALL free joints."""
        joint_ids: list[int] = []
        model_joint_names: list[str] = []

        for joint_id in range(self.model.njnt):
            joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if not joint_name:
                continue
            if self.model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            joint_ids.append(joint_id)
            model_joint_names.append(joint_name)

        model_joint_set = set(model_joint_names)
        isaac_joint_set = set(self.joint_names_isaac)
        if model_joint_set != isaac_joint_set:
            missing_in_model = sorted(isaac_joint_set - model_joint_set)
            extra_in_model = sorted(model_joint_set - isaac_joint_set)
            raise ValueError(
                "Policy joint names do not match MuJoCo model joint names. "
                f"Missing in model: {missing_in_model}; extra in model: {extra_in_model}"
            )

        self.model_joint_names = tuple(model_joint_names)
        self.joint_map = build_joint_map(self.joint_names_isaac, self.model_joint_names)
        self.joint_ids = np.array(joint_ids, dtype=np.int32)
        self.joint_qpos_indices = np.array([self.model.jnt_qposadr[jid] for jid in self.joint_ids], dtype=np.int32)
        self.joint_qvel_indices = np.array([self.model.jnt_dofadr[jid] for jid in self.joint_ids], dtype=np.int32)

        # The robot root free joint is DOF 0 (qpos[0:7], qvel[0:6]).
        self.base_qpos_adr = 0
        self.base_qvel_adr = 0

    def _setup_imu(self, imu_body_name: str):
        self.imu_body_name = imu_body_name
        self.imu_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, imu_body_name)
        if self.imu_body_id < 0:
            raise ValueError(f"IMU body '{imu_body_name}' not found in MuJoCo model")

    def _setup_ball(self, ball_body_name: str):
        self.ball_body_name = ball_body_name
        self.ball_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, ball_body_name)
        if self.ball_body_id < 0:
            raise ValueError(f"Ball body '{ball_body_name}' not found in MuJoCo model")
        # free joint of the ball
        self.ball_joint_id = -1
        for jid in range(self.model.njnt):
            if self.model.jnt_bodyid[jid] == self.ball_body_id and self.model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_FREE:
                self.ball_joint_id = jid
                break
        if self.ball_joint_id < 0:
            raise ValueError(f"Ball body '{ball_body_name}' has no free joint")
        self.ball_qpos_adr = int(self.model.jnt_qposadr[self.ball_joint_id])
        self.ball_qvel_adr = int(self.model.jnt_dofadr[self.ball_joint_id])

    def _cache_per_joint_arrays(self):
        self.default_joint_pos_mujoco = self.joint_map.isaac_to_mujoco_order(self.default_joint_pos_isaac)
        self.action_scale_mujoco = self.joint_map.isaac_to_mujoco_order(self.action_scale_isaac)
        self.kp = self.joint_map.isaac_to_mujoco_order(self.actuator_profile_isaac.kp)
        self.kd = self.joint_map.isaac_to_mujoco_order(self.actuator_profile_isaac.kd)
        self.effort_limit = self.joint_map.isaac_to_mujoco_order(self.actuator_profile_isaac.effort)
        self.armature = self.joint_map.isaac_to_mujoco_order(self.actuator_profile_isaac.armature)

    def _override_joint_params(self):
        for idx, joint_id in enumerate(self.joint_ids):
            dof_adr = self.model.jnt_dofadr[joint_id]
            self.model.dof_armature[dof_adr] = self.armature[idx]
            self.model.dof_damping[dof_adr] = 0.0
            self.model.dof_frictionloss[dof_adr] = 0.0

    # ------------------------------------------------------------------
    def reset(self, ball_spawn_world: np.ndarray | None = None):
        """Reset robot to nominal pose, snap onto the floor, place the ball."""
        mujoco.mj_resetData(self.model, self.data)

        self.data.qpos[0:3] = 0.0
        self.data.qpos[2] = self.init_height
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qpos[self.joint_qpos_indices] = self.default_joint_pos_mujoco

        # ball initial placement
        if ball_spawn_world is not None:
            ball_spawn_world = np.asarray(ball_spawn_world, dtype=np.float64).reshape(3)
        else:
            ball_spawn_world = np.array([0.5, 0.0, self.ball_radius], dtype=np.float64)
        self.data.qpos[self.ball_qpos_adr:self.ball_qpos_adr + 3] = ball_spawn_world
        self.data.qpos[self.ball_qpos_adr + 3:self.ball_qpos_adr + 7] = [1.0, 0.0, 0.0, 0.0]

        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

        # Snap the robot base down until first contact with the floor.
        current_z = float(self.data.qpos[2])
        while self.data.ncon == 0 and current_z > 0.1:
            current_z -= 0.001
            self.data.qpos[2] = current_z
            mujoco.mj_forward(self.model, self.data)
        self.data.qpos[2] += 0.002
        mujoco.mj_forward(self.model, self.data)

        self.target_pos = self.default_joint_pos_mujoco.copy()
        self.standing_height = float(self.data.qpos[2])
        self.fall_height_threshold = max(0.15, 0.55 * self.standing_height)

    # ------------------------------------------------------------------
    def apply_action(self, action_isaac: np.ndarray):
        action_isaac = np.asarray(action_isaac, dtype=np.float32).reshape(-1)
        if len(action_isaac) != self.num_joints:
            raise ValueError(f"Expected action dim {self.num_joints}, got {len(action_isaac)}")
        action_mujoco = self.joint_map.isaac_to_mujoco_order(action_isaac)
        self.target_pos = self.default_joint_pos_mujoco + action_mujoco * self.action_scale_mujoco

    def _step_physics_once(self):
        pos = self.data.qpos[self.joint_qpos_indices]
        vel = self.data.qvel[self.joint_qvel_indices]

        torques = self.kp * (self.target_pos - pos) - self.kd * vel
        torques = np.clip(torques, -self.effort_limit, self.effort_limit)

        self.data.qfrc_applied[:] = 0.0
        self.data.qfrc_applied[self.joint_qvel_indices] = torques
        mujoco.mj_step(self.model, self.data)

    def step(self):
        for _ in range(self.control_decimation):
            self._step_physics_once()

    # ------------------------------------------------------------------
    # Base / root state
    # ------------------------------------------------------------------
    def get_base_position(self) -> np.ndarray:
        return self.data.qpos[0:3].copy()

    def get_base_quat(self) -> np.ndarray:
        return self.data.qpos[3:7].copy()

    def get_base_yaw(self) -> float:
        w, x, y, z = self.data.qpos[3:7]
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    # ------------------------------------------------------------------
    # IMU body readings
    # ------------------------------------------------------------------
    def get_imu_ang_vel(self) -> np.ndarray:
        """Angular velocity of the IMU body.

        Default: local (body) frame, matching Isaac ``imu_ang_vel`` (gyro).
        If ``imu_ang_vel_world`` is set, returns world-frame angular velocity
        via ``cvel`` (matches the parkour reference getter).
        """
        if self.imu_ang_vel_world:
            return self.data.cvel[self.imu_body_id, 0:3].copy()
        mujoco.mj_objectVelocity(
            self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self.imu_body_id, self._objvel, 1
        )
        return self._objvel[0:3].copy()

    def get_imu_quat(self) -> np.ndarray:
        """World orientation quaternion (w, x, y, z) of the IMU body."""
        return self.data.xquat[self.imu_body_id].copy()

    # ------------------------------------------------------------------
    # Ball
    # ------------------------------------------------------------------
    def get_ball_position(self) -> np.ndarray:
        return self.data.xpos[self.ball_body_id].copy()

    def get_ball_velocity(self) -> np.ndarray:
        return self.data.qvel[self.ball_qvel_adr:self.ball_qvel_adr + 3].copy()

    def set_ball_position(self, pos_world: np.ndarray):
        pos_world = np.asarray(pos_world, dtype=np.float64).reshape(3)
        self.data.qpos[self.ball_qpos_adr:self.ball_qpos_adr + 3] = pos_world
        self.data.qvel[self.ball_qvel_adr:self.ball_qvel_adr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    # ------------------------------------------------------------------
    # Joints (returned in policy / Isaac order)
    # ------------------------------------------------------------------
    def get_joint_pos(self) -> np.ndarray:
        joint_pos_mujoco = self.data.qpos[self.joint_qpos_indices].copy()
        return self.joint_map.mujoco_to_isaac_order(joint_pos_mujoco)

    def get_joint_vel(self) -> np.ndarray:
        joint_vel_mujoco = self.data.qvel[self.joint_qvel_indices].copy()
        return self.joint_map.mujoco_to_isaac_order(joint_vel_mujoco)

    def get_time(self) -> float:
        return self.data.time

    def is_fallen(self) -> bool:
        return float(self.data.qpos[2]) < self.fall_height_threshold
