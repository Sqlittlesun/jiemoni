# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Joint names and mapping utilities for PiPlus sim2sim transfer."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

# Isaac Lab joint order exported by the 22-DOF PiPlus soccer policies.
PI_ISAAC_JOINT_NAMES = (
    "head_yaw_joint",
    "l_hip_pitch_joint",
    "l_shoulder_pitch_joint",
    "r_hip_pitch_joint",
    "r_shoulder_pitch_joint",
    "head_pitch_joint",
    "l_hip_roll_joint",
    "l_shoulder_roll_joint",
    "r_hip_roll_joint",
    "r_shoulder_roll_joint",
    "l_thigh_joint",
    "l_upper_arm_joint",
    "r_thigh_joint",
    "r_upper_arm_joint",
    "l_calf_joint",
    "l_elbow_joint",
    "r_calf_joint",
    "r_elbow_joint",
    "l_ankle_pitch_joint",
    "r_ankle_pitch_joint",
    "l_ankle_roll_joint",
    "r_ankle_roll_joint",
)

# Fallback default pose from the articulated asset definition.
PI_DEFAULT_JOINT_POS_ISAAC = np.array(
    [
        0.0,  # head_yaw_joint
        -0.25,  # l_hip_pitch_joint
        0.0,  # l_shoulder_pitch_joint
        -0.25,  # r_hip_pitch_joint
        0.0,  # r_shoulder_pitch_joint
        0.0,  # head_pitch_joint
        0.0,  # l_hip_roll_joint
        0.0,  # l_shoulder_roll_joint
        0.0,  # r_hip_roll_joint
        0.0,  # r_shoulder_roll_joint
        0.0,  # l_thigh_joint
        0.0,  # l_upper_arm_joint
        0.0,  # r_thigh_joint
        0.0,  # r_upper_arm_joint
        0.65,  # l_calf_joint
        0.0,  # l_elbow_joint
        0.65,  # r_calf_joint
        0.0,  # r_elbow_joint
        -0.4,  # l_ankle_pitch_joint
        -0.4,  # r_ankle_pitch_joint
        0.0,  # l_ankle_roll_joint
        0.0,  # r_ankle_roll_joint
    ],
    dtype=np.float32,
)


def _as_name_tuple(names: Sequence[str]) -> tuple[str, ...]:
    return tuple(str(name) for name in names)


@dataclass(frozen=True)
class JointMap:
    """Bidirectional mapping between policy joint order and MuJoCo joint order."""

    isaac_joint_names: tuple[str, ...]
    mujoco_joint_names: tuple[str, ...]
    isaac_to_mujoco: np.ndarray
    mujoco_to_isaac: np.ndarray

    @property
    def num_joints(self) -> int:
        return len(self.isaac_joint_names)

    def isaac_to_mujoco_order(self, data: np.ndarray) -> np.ndarray:
        """Reorder trailing joint dimension from policy order to MuJoCo order."""
        data = np.asarray(data)
        if data.shape[-1] != self.num_joints:
            raise ValueError(f"Expected trailing dim={self.num_joints}, got {data.shape[-1]}")
        result = np.zeros_like(data)
        result[..., self.isaac_to_mujoco] = data
        return result

    def mujoco_to_isaac_order(self, data: np.ndarray) -> np.ndarray:
        """Reorder trailing joint dimension from MuJoCo order to policy order."""
        data = np.asarray(data)
        if data.shape[-1] != self.num_joints:
            raise ValueError(f"Expected trailing dim={self.num_joints}, got {data.shape[-1]}")
        result = np.zeros_like(data)
        result[..., self.mujoco_to_isaac] = data
        return result


def build_joint_map(isaac_joint_names: Sequence[str], mujoco_joint_names: Sequence[str]) -> JointMap:
    """Create a mapping between policy joint order and MuJoCo model joint order."""
    isaac_joint_names = _as_name_tuple(isaac_joint_names)
    mujoco_joint_names = _as_name_tuple(mujoco_joint_names)

    if len(isaac_joint_names) != len(mujoco_joint_names):
        raise ValueError(
            "Policy and MuJoCo joint counts differ: " f"{len(isaac_joint_names)} vs {len(mujoco_joint_names)}"
        )

    isaac_set = set(isaac_joint_names)
    mujoco_set = set(mujoco_joint_names)
    if isaac_set != mujoco_set:
        missing_in_mujoco = sorted(isaac_set - mujoco_set)
        unexpected_in_mujoco = sorted(mujoco_set - isaac_set)
        raise ValueError(
            "Joint name mismatch between policy metadata and MuJoCo model. "
            f"Missing in MuJoCo: {missing_in_mujoco}; extra in MuJoCo: {unexpected_in_mujoco}"
        )

    isaac_name_to_idx = {name: idx for idx, name in enumerate(isaac_joint_names)}
    mujoco_name_to_idx = {name: idx for idx, name in enumerate(mujoco_joint_names)}

    isaac_to_mujoco = np.array(
        [mujoco_name_to_idx[name] for name in isaac_joint_names],
        dtype=np.int32,
    )
    mujoco_to_isaac = np.array(
        [isaac_name_to_idx[name] for name in mujoco_joint_names],
        dtype=np.int32,
    )

    return JointMap(
        isaac_joint_names=isaac_joint_names,
        mujoco_joint_names=mujoco_joint_names,
        isaac_to_mujoco=isaac_to_mujoco,
        mujoco_to_isaac=mujoco_to_isaac,
    )
