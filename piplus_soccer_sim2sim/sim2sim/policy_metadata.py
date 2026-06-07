# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Policy metadata loader for PiPlus sim2sim transfer."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

try:
    from .actuator import build_action_scale
    from .joint_mapping import PI_DEFAULT_JOINT_POS_ISAAC, PI_ISAAC_JOINT_NAMES
except ImportError:
    from actuator import build_action_scale
    from joint_mapping import PI_DEFAULT_JOINT_POS_ISAAC, PI_ISAAC_JOINT_NAMES


DEFAULT_OBSERVATION_NAMES = (
    "base_ang_vel",
    "projected_gravity",
    "velocity_commands",
    "joint_pos",
    "joint_vel",
    "actions",
)


@dataclass(frozen=True)
class PolicyMetadata:
    """Metadata exported alongside the ONNX policy."""

    joint_names: tuple[str, ...]
    default_joint_pos: np.ndarray
    action_scale: np.ndarray
    observation_names: tuple[str, ...]
    source_path: str | None

    @property
    def num_joints(self) -> int:
        return len(self.joint_names)


def load_policy_metadata(model_dir: str) -> PolicyMetadata:
    """Load `policy_cfg.npz` if present, otherwise fall back to built-in Pi defaults."""
    policy_cfg_path = Path(model_dir) / "policy_cfg.npz"
    if not policy_cfg_path.exists():
        return PolicyMetadata(
            joint_names=PI_ISAAC_JOINT_NAMES,
            default_joint_pos=PI_DEFAULT_JOINT_POS_ISAAC.copy(),
            action_scale=build_action_scale(PI_ISAAC_JOINT_NAMES),
            observation_names=DEFAULT_OBSERVATION_NAMES,
            source_path=None,
        )

    with np.load(policy_cfg_path, allow_pickle=True) as data:
        joint_names = tuple(str(name) for name in data["joint_names"].tolist())
        default_joint_pos = np.asarray(data["default_joint_pos"], dtype=np.float32).reshape(-1)
        action_scale = np.asarray(data["action_scale"], dtype=np.float32).reshape(-1)
        if "observation_names" in data.files:
            observation_names = tuple(str(name) for name in data["observation_names"].tolist())
        else:
            observation_names = DEFAULT_OBSERVATION_NAMES

    if len(joint_names) != len(default_joint_pos) or len(joint_names) != len(action_scale):
        raise ValueError(
            "policy_cfg.npz is inconsistent: "
            f"joint_names={len(joint_names)}, default_joint_pos={len(default_joint_pos)}, "
            f"action_scale={len(action_scale)}"
        )

    return PolicyMetadata(
        joint_names=joint_names,
        default_joint_pos=default_joint_pos,
        action_scale=action_scale,
        observation_names=observation_names,
        source_path=str(policy_cfg_path),
    )
