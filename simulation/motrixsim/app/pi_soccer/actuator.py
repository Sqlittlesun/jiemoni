# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Actuator profile used by PiPlus soccer sim2sim transfer."""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

ROBOT_VARIANTS = ("PiPlus_S_12L8A0G2H0W", "piplus_h0w")
_ROBOT_VARIANT_ALIASES = {
    "PiPlus_S_12L8A0G2H0W": "PiPlus_S_12L8A0G2H0W",
    "piplus_h0w": "PiPlus_S_12L8A0G2H0W",
}


@dataclass(frozen=True)
class ActuatorProfile:
    kp: np.ndarray
    kd: np.ndarray
    effort: np.ndarray
    armature: np.ndarray
    action_scale: np.ndarray


NATURAL_FREQ = 10.0 * 2.0 * np.pi
DAMPING_RATIO = 2.0

ARMATURE_4438 = 0.008234
ARMATURE_5047 = 0.012910
ARMATURE_3536 = 0.001976

STIFFNESS_4438 = ARMATURE_4438 * NATURAL_FREQ**2
STIFFNESS_5047 = ARMATURE_5047 * NATURAL_FREQ**2
STIFFNESS_3536 = ARMATURE_3536 * NATURAL_FREQ**2

DAMPING_4438 = 2.0 * DAMPING_RATIO * ARMATURE_4438 * NATURAL_FREQ
DAMPING_5047 = 2.0 * DAMPING_RATIO * ARMATURE_5047 * NATURAL_FREQ
DAMPING_3536 = 2.0 * DAMPING_RATIO * ARMATURE_3536 * NATURAL_FREQ


PIPLUS_ACTUATOR_GROUPS = [
    (
        [
            ".*_hip_pitch_joint",
            ".*_hip_roll_joint",
            ".*_thigh_joint",
            ".*_calf_joint",
            ".*_ankle_pitch_joint",
            ".*_ankle_roll_joint",
        ],
        STIFFNESS_5047,
        DAMPING_5047,
        20.0,
        ARMATURE_5047,
    ),
    (
        ["head_yaw_joint", "head_pitch_joint"],
        STIFFNESS_3536,
        DAMPING_3536,
        3.0,
        ARMATURE_3536,
    ),
    (
        [
            ".*_shoulder_pitch_joint",
            ".*_shoulder_roll_joint",
            ".*_upper_arm_joint",
            ".*_elbow_joint",
        ],
        STIFFNESS_4438,
        DAMPING_4438,
        20.0,
        ARMATURE_4438,
    ),
]


def _canonicalize_robot_variant(robot_variant: str) -> str:
    if robot_variant not in _ROBOT_VARIANT_ALIASES:
        raise ValueError(f"Unknown robot_variant '{robot_variant}'. Available: {list(ROBOT_VARIANTS)}")
    return _ROBOT_VARIANT_ALIASES[robot_variant]


def _match_joint(joint_name: str, patterns: Sequence[str]) -> bool:
    return any(re.fullmatch(pattern, joint_name) for pattern in patterns)


def _build_profile(joint_names: Sequence[str]) -> ActuatorProfile:
    num_joints = len(joint_names)
    kp = np.zeros(num_joints, dtype=np.float32)
    kd = np.zeros(num_joints, dtype=np.float32)
    effort = np.zeros(num_joints, dtype=np.float32)
    armature = np.zeros(num_joints, dtype=np.float32)
    action_scale = np.zeros(num_joints, dtype=np.float32)

    for idx, joint_name in enumerate(joint_names):
        matched = False
        for patterns, group_kp, group_kd, group_effort, group_armature in PIPLUS_ACTUATOR_GROUPS:
            if _match_joint(joint_name, patterns):
                kp[idx] = group_kp
                kd[idx] = group_kd
                effort[idx] = group_effort
                armature[idx] = group_armature
                action_scale[idx] = 0.25 * group_effort / group_kp
                matched = True
                break
        if not matched:
            raise ValueError(f"Joint '{joint_name}' is not covered by any PiPlus actuator group")

    return ActuatorProfile(kp=kp, kd=kd, effort=effort, armature=armature, action_scale=action_scale)


def get_actuator_profile(
    joint_names: Sequence[str],
    robot_variant: str = "PiPlus_S_12L8A0G2H0W",
) -> ActuatorProfile:
    """Return the per-joint PD profile in the given joint order."""
    _canonicalize_robot_variant(robot_variant)
    return _build_profile(tuple(str(name) for name in joint_names))


def build_action_scale(joint_names: Sequence[str]) -> np.ndarray:
    """Convenience helper used by policy metadata fallback."""
    return get_actuator_profile(joint_names).action_scale.copy()
