# SPDX-License-Identifier: BSD-3-Clause
"""PiPlus soccer policy runtime (ONNX 22-DOF) ported into MOS-SIM-512.

Self-contained port of the standalone ``piplus_soccer_sim2sim`` runtime so the
soccer policy can be driven inside the multi-robot MuJoCo simulation. Nothing
here imports the original package; these modules are the shipped source of truth.
"""

from .joint_mapping import (
    PI_ISAAC_JOINT_NAMES,
    PI_DEFAULT_JOINT_POS_ISAAC,
    JointMap,
    build_joint_map,
)
from .actuator import ActuatorProfile, get_actuator_profile, build_action_scale
from .observation_builder_soccer import SoccerObservationBuilder
from .soccer_command_builder import SoccerCommandBuilder
from .onnx_policy_soccer import SoccerOnnxPolicy

__all__ = [
    "PI_ISAAC_JOINT_NAMES",
    "PI_DEFAULT_JOINT_POS_ISAAC",
    "JointMap",
    "build_joint_map",
    "ActuatorProfile",
    "get_actuator_profile",
    "build_action_scale",
    "SoccerObservationBuilder",
    "SoccerCommandBuilder",
    "SoccerOnnxPolicy",
]
