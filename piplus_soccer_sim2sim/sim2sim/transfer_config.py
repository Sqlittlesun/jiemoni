# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Load sim2sim runtime parameters from a training run's env.yaml."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

try:
    from .actuator import ActuatorProfile
except ImportError:
    from actuator import ActuatorProfile


@dataclass(frozen=True)
class ObservationConfig:
    imu_body_name: str = "base_link"
    ang_vel_scale: float = 0.25
    joint_vel_scale: float = 0.05
    proprio_history_steps: int = 1
    depth_history_steps: int = 5
    depth_delay_range: tuple[int, int] = (0, 1)


@dataclass(frozen=True)
class CameraConfig:
    body_name: str = "head_pitch_link"
    update_period: float | None = 0.02
    full_width: int = 64
    full_height: int = 36
    crop_top: int = 18
    crop_bottom: int = 0
    crop_left: int = 16
    crop_right: int = 16
    ray_max_distance: float = 1.0e6
    min_distance: float = 0.1
    depth_range: tuple[float, float] = (0.0, 1.5)
    output_range: tuple[float, float] = (0.0, 1.0)
    normalize: bool = True
    offset_pos: tuple[float, float, float] = (0.048925, 0.0053519, 0.058472)
    offset_quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    focal_length: float = 1.0
    horizontal_aperture: float | None = None
    vertical_aperture: float | None = None
    horizontal_aperture_deg: float = 89.51
    vertical_aperture_deg: float = 58.29
    blur_kernel_size: int = 3
    blur_sigma: float = 1.0


@dataclass(frozen=True)
class TransferConfig:
    source_path: str | None = None
    sim_dt: float | None = None
    control_decimation: int | None = None
    actuator_profile: ActuatorProfile | None = None
    action_scale: np.ndarray | None = None
    action_clip: tuple[float, float] | None = None
    cmd_limits: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.5, 0.6], dtype=np.float32))
    observation: ObservationConfig = field(default_factory=ObservationConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)

    @property
    def control_dt(self) -> float | None:
        if self.sim_dt is None or self.control_decimation is None:
            return None
        return float(self.sim_dt) * int(self.control_decimation)


def load_transfer_config(model_dir: str, joint_names: tuple[str, ...] | list[str]) -> TransferConfig:
    """Load transfer runtime parameters from the training run's env.yaml, if available."""
    env_yaml_path = resolve_env_yaml_path(model_dir)
    if env_yaml_path is None:
        return TransferConfig()

    with env_yaml_path.open("r", encoding="utf-8") as f:
        env_cfg = yaml.unsafe_load(f)

    joint_names = tuple(str(name) for name in joint_names)
    return TransferConfig(
        source_path=str(env_yaml_path),
        sim_dt=_get_float(env_cfg, ("sim", "dt")),
        control_decimation=_get_int(env_cfg, ("decimation",)),
        actuator_profile=_load_actuator_profile(env_cfg, joint_names),
        action_scale=_load_action_scale(env_cfg, joint_names),
        action_clip=_load_action_clip(env_cfg),
        cmd_limits=_load_cmd_limits(env_cfg),
        observation=_load_observation_config(env_cfg),
        camera=_load_camera_config(env_cfg),
    )


def resolve_env_yaml_path(model_dir: str) -> Path | None:
    """Find params/env.yaml for either an exported directory or a run directory."""
    model_path = Path(model_dir).expanduser().resolve()
    candidates = [
        model_path / "params" / "env.yaml",
        model_path.parent / "params" / "env.yaml",
        model_path.parent.parent / "params" / "env.yaml",
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return None


def _load_actuator_profile(env_cfg: dict[str, Any], joint_names: tuple[str, ...]) -> ActuatorProfile | None:
    actuators = _get(env_cfg, ("scene", "robot", "actuators"))
    if not isinstance(actuators, dict):
        return None

    num_joints = len(joint_names)
    kp = np.full(num_joints, np.nan, dtype=np.float32)
    kd = np.full(num_joints, np.nan, dtype=np.float32)
    effort = np.full(num_joints, np.nan, dtype=np.float32)
    armature = np.full(num_joints, np.nan, dtype=np.float32)

    for idx, joint_name in enumerate(joint_names):
        for actuator_cfg in actuators.values():
            patterns = actuator_cfg.get("joint_names_expr", [])
            if isinstance(patterns, str):
                patterns = [patterns]
            if not _matches_any(joint_name, patterns):
                continue

            kp[idx] = _resolve_pattern_value(actuator_cfg.get("stiffness"), joint_name, patterns)
            kd[idx] = _resolve_pattern_value(actuator_cfg.get("damping"), joint_name, patterns)
            effort[idx] = _resolve_pattern_value(actuator_cfg.get("effort_limit_sim"), joint_name, patterns)
            armature[idx] = _resolve_pattern_value(actuator_cfg.get("armature"), joint_name, patterns)
            break

    if np.isnan(kp).any() or np.isnan(kd).any() or np.isnan(effort).any() or np.isnan(armature).any():
        missing = [
            joint_names[idx]
            for idx in range(num_joints)
            if np.isnan(kp[idx]) or np.isnan(kd[idx]) or np.isnan(effort[idx]) or np.isnan(armature[idx])
        ]
        raise ValueError(f"env.yaml actuator params are incomplete for joints: {missing}")

    action_scale = _load_action_scale(env_cfg, joint_names)
    if action_scale is None:
        action_scale = 0.25 * effort / kp

    return ActuatorProfile(kp=kp, kd=kd, effort=effort, armature=armature, action_scale=action_scale)


def _load_action_scale(env_cfg: dict[str, Any], joint_names: tuple[str, ...]) -> np.ndarray | None:
    scale_cfg = _get(env_cfg, ("actions", "joint_pos", "scale"))
    if scale_cfg is None:
        return None

    action_scale = np.full(len(joint_names), np.nan, dtype=np.float32)
    for idx, joint_name in enumerate(joint_names):
        action_scale[idx] = _resolve_pattern_value(scale_cfg, joint_name, [])

    if np.isnan(action_scale).any():
        missing = [joint_names[idx] for idx, value in enumerate(action_scale) if np.isnan(value)]
        raise ValueError(f"env.yaml action scale is incomplete for joints: {missing}")
    return action_scale


def _load_action_clip(env_cfg: dict[str, Any]) -> tuple[float, float] | None:
    clip_cfg = _get(env_cfg, ("actions", "joint_pos", "clip"))
    if clip_cfg is None:
        return None
    if isinstance(clip_cfg, (tuple, list)) and len(clip_cfg) >= 2:
        return (float(clip_cfg[0]), float(clip_cfg[1]))
    if isinstance(clip_cfg, (int, float)):
        clip = abs(float(clip_cfg))
        return (-clip, clip)
    raise ValueError(f"Unsupported actions.joint_pos.clip in env.yaml: {clip_cfg!r}")


def _load_cmd_limits(env_cfg: dict[str, Any]) -> np.ndarray:
    cmd_cfg = _get(env_cfg, ("commands", "base_velocity"))
    if not isinstance(cmd_cfg, dict):
        return np.array([1.0, 0.5, 0.6], dtype=np.float32)

    ranges: list[dict[str, Any]] = []
    base_ranges = cmd_cfg.get("ranges")
    if isinstance(base_ranges, dict):
        ranges.append(base_ranges)
    velocity_ranges = cmd_cfg.get("velocity_ranges")
    if isinstance(velocity_ranges, dict):
        ranges.extend(value for value in velocity_ranges.values() if isinstance(value, dict))

    limits = np.zeros(3, dtype=np.float32)
    seen = np.zeros(3, dtype=bool)
    keys = ("lin_vel_x", "lin_vel_y", "ang_vel_z")
    for range_cfg in ranges:
        for idx, key in enumerate(keys):
            value = range_cfg.get(key)
            if isinstance(value, (tuple, list)) and len(value) >= 2:
                seen[idx] = True
                limits[idx] = max(limits[idx], abs(float(value[0])), abs(float(value[1])))

    fallback = np.array([1.0, 0.5, 0.6], dtype=np.float32)
    limits = np.where(seen, limits, fallback)
    return limits.astype(np.float32)


def _load_observation_config(env_cfg: dict[str, Any]) -> ObservationConfig:
    policy_obs = _get(env_cfg, ("observations", "policy"))
    base_ang_vel = policy_obs.get("base_ang_vel", {}) if isinstance(policy_obs, dict) else {}
    joint_vel = policy_obs.get("joint_vel", {}) if isinstance(policy_obs, dict) else {}
    depth_image = policy_obs.get("depth_image", {}) if isinstance(policy_obs, dict) else {}
    depth_params = depth_image.get("params", {}) if isinstance(depth_image, dict) else {}

    delayed_range = depth_params.get("delayed_frame_ranges", (0, 1))
    if not isinstance(delayed_range, (tuple, list)) or len(delayed_range) < 2:
        delayed_range = (0, 1)

    return ObservationConfig(
        imu_body_name=_load_imu_body_name(env_cfg),
        ang_vel_scale=float(base_ang_vel.get("scale", 0.25)),
        joint_vel_scale=float(joint_vel.get("scale", 0.05)),
        proprio_history_steps=1,
        depth_history_steps=int(depth_params.get("history_skip_frames", 5)),
        depth_delay_range=(int(delayed_range[0]), int(delayed_range[1])),
    )


def _load_imu_body_name(env_cfg: dict[str, Any]) -> str:
    imu_cfg = _get(env_cfg, ("scene", "imu_body"))
    if not isinstance(imu_cfg, dict):
        return "base_link"
    prim_path = str(imu_cfg.get("prim_path", "base_link"))
    return prim_path.rstrip("/").split("/")[-1] or "base_link"


def _load_camera_config(env_cfg: dict[str, Any]) -> CameraConfig:
    camera_cfg = _get(env_cfg, ("scene", "camera"))
    if not isinstance(camera_cfg, dict):
        return CameraConfig()

    pattern_cfg = camera_cfg.get("pattern_cfg", {}) or {}
    offset_cfg = camera_cfg.get("offset", {}) or {}
    noise_pipeline = camera_cfg.get("noise_pipeline", {}) or {}
    crop_cfg = (noise_pipeline.get("crop_and_resize", {}) or {}).get("crop_region", (18, 0, 16, 16))
    blur_cfg = noise_pipeline.get("gaussian_blur", {}) or {}
    norm_cfg = noise_pipeline.get("depth_normalization", {}) or {}

    if not isinstance(crop_cfg, (tuple, list)) or len(crop_cfg) != 4:
        crop_cfg = (18, 0, 16, 16)

    prim_path = str(camera_cfg.get("prim_path", "head_pitch_link"))
    body_name = prim_path.rstrip("/").split("/")[-1] or "head_pitch_link"
    depth_range = norm_cfg.get("depth_range", (0.0, 1.5))
    output_range = norm_cfg.get("output_range", (0.0, 1.0))

    return CameraConfig(
        body_name=body_name,
        update_period=_optional_float(camera_cfg.get("update_period")),
        full_width=int(pattern_cfg.get("width", 64)),
        full_height=int(pattern_cfg.get("height", 36)),
        crop_top=int(crop_cfg[0]),
        crop_bottom=int(crop_cfg[1]),
        crop_left=int(crop_cfg[2]),
        crop_right=int(crop_cfg[3]),
        ray_max_distance=float(camera_cfg.get("max_distance", 1.0e6)),
        min_distance=float(camera_cfg.get("min_distance", 0.1)),
        depth_range=(float(depth_range[0]), float(depth_range[1])),
        output_range=(float(output_range[0]), float(output_range[1])),
        normalize=bool(norm_cfg.get("normalize", True)),
        offset_pos=tuple(float(value) for value in offset_cfg.get("pos", (0.048925, 0.0053519, 0.058472))),
        offset_quat=tuple(float(value) for value in offset_cfg.get("rot", (1.0, 0.0, 0.0, 0.0))),
        focal_length=float(pattern_cfg.get("focal_length", 1.0)),
        horizontal_aperture=_optional_float(pattern_cfg.get("horizontal_aperture")),
        vertical_aperture=_optional_float(pattern_cfg.get("vertical_aperture")),
        horizontal_aperture_deg=_aperture_to_deg(float(pattern_cfg.get("horizontal_aperture", 1.9829684971963653))),
        vertical_aperture_deg=_aperture_to_deg(float(pattern_cfg.get("vertical_aperture", 1.1152440419261633))),
        blur_kernel_size=int(blur_cfg.get("kernel_size", 3)),
        blur_sigma=float(blur_cfg.get("sigma", 1.0)),
    )


def _get(cfg: dict[str, Any], path: tuple[str, ...]) -> Any:
    value: Any = cfg
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return None
        value = value[key]
    return value


def _get_float(cfg: dict[str, Any], path: tuple[str, ...]) -> float | None:
    value = _get(cfg, path)
    return None if value is None else float(value)


def _get_int(cfg: dict[str, Any], path: tuple[str, ...]) -> int | None:
    value = _get(cfg, path)
    return None if value is None else int(value)


def _optional_float(value: Any) -> float | None:
    return None if value is None else float(value)


def _matches_any(joint_name: str, patterns: list[str] | tuple[str, ...]) -> bool:
    return any(re.fullmatch(str(pattern), joint_name) for pattern in patterns)


def _resolve_pattern_value(value: Any, joint_name: str, default_patterns: list[str] | tuple[str, ...]) -> float:
    if isinstance(value, dict):
        for pattern, pattern_value in value.items():
            if re.fullmatch(str(pattern), joint_name):
                return float(pattern_value)
        return float("nan")
    if value is not None and (not default_patterns or _matches_any(joint_name, default_patterns)):
        return float(value)
    return float("nan")


def _aperture_to_deg(aperture: float) -> float:
    return math.degrees(2.0 * math.atan(aperture / 2.0))
