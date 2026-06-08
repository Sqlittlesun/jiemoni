#!/usr/bin/env python3
"""Headless acceptance test for Pi Plus kick policy integration."""
from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

MUJOCO_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(MUJOCO_DIR))

from app.runtime_config import (  # noqa: E402
    PI_PLUS_KICK_ACTION_CLIP,
    PI_PLUS_KICK_MAX_STEPS,
    PI_PLUS_KICK_NUM_OBS,
    PI_PLUS_KICK_SINGLE_OBS,
    parse_runtime_args,
    resolve_pi_plus_kick_policy_path,
)
from app.multi_robot_sim import MultiRobotMotrixSim  # noqa: E402


def _fail(msg: str) -> None:
    print(f"[FAIL] {msg}", file=sys.stderr)
    raise SystemExit(1)


def _run_kick_session(
    sim: MultiRobotMotrixSim,
    spec,
    *,
    counter: int,
    warmup_steps: int,
    foot: int,
    label: str,
) -> tuple[int, dict]:
    for _ in range(warmup_steps):
        counter = sim._step_control_cycle(counter)
    z0 = float(sim.data.dof_pos[0, spec.base_qpos_adr + 2])
    if z0 < 0.32:
        _fail(f"{label}: robot already fallen before kick (base_z={z0})")

    sim._start_pi_kick(0, foot=foot, death=0)
    ball_rel = sim._ball_pos_in_robot_frame(spec)
    if not (0.15 <= float(ball_rel[0]) <= 0.65):
        _fail(f"{label}: ball_rel.x out of range after kick start: {ball_rel}")
    if abs(float(ball_rel[1])) > 0.45:
        _fail(f"{label}: ball_rel.y too large after kick start: {ball_rel}")

    ball_start = sim._ball_world_position()
    if ball_start is None:
        _fail(f"{label}: ball position unavailable after kick start")

    max_act = 0.0
    max_obs = 0.0
    max_jpos_err = 0.0
    max_calf_span = 0.0
    min_base_z = z0
    name_to_i = {n: i for i, n in enumerate(sim.robot_cfg.pi_plus_kick_joint_names or ())}
    calf_i = name_to_i.get("r_calf_joint")
    calf_mj = int(spec.pi_kick_mujoco_idx[calf_i]) if calf_i is not None else -1
    steps = int(PI_PLUS_KICK_MAX_STEPS)
    t0 = time.perf_counter()
    for step in range(steps):
        counter = sim._step_control_cycle(counter)
        act = spec.pi_kick_last_act
        if act is not None:
            max_act = max(max_act, float(np.max(np.abs(act))))
            if PI_PLUS_KICK_ACTION_CLIP is not None and max_act > float(PI_PLUS_KICK_ACTION_CLIP[1]) + 1e-3:
                _fail(f"{label}: action exceeded clip at step {step + 1}: {max_act}")
        # Do not call _obs_pi_plus_kick here — it advances pi_kick_hist and desyncs policy inputs.
        flat_obs = sim._flatten_pi_kick_obs_term_major(spec.pi_kick_hist)
        max_obs = max(max_obs, float(np.max(np.abs(flat_obs))))
        if max_obs > 100.0:
            _fail(f"{label}: obs exploded at step {step + 1}: max={max_obs}")
        single = sim._build_pi_kick_single_obs(spec)
        max_jpos_err = max(max_jpos_err, float(np.max(np.abs(single[13:35]))))
        if (
            calf_mj >= 0
            and calf_i is not None
            and spec.pi_target_dof_pos is not None
            and spec.pi_kick_default_ctrl is not None
        ):
            default_calf = float(spec.pi_kick_default_ctrl[calf_i])
            max_calf_span = max(
                max_calf_span,
                abs(float(spec.pi_target_dof_pos[calf_mj]) - default_calf),
            )
        base_z = float(sim.data.dof_pos[0, spec.base_qpos_adr + 2])
        min_base_z = min(min_base_z, base_z)
        if base_z < 0.30:
            _fail(f"{label}: robot fell during kick at step {step + 1} (base_z={base_z})")

    elapsed = time.perf_counter() - t0
    if 0 in sim._pi_kick_active:
        _fail(f"{label}: kick session still active after {steps} steps (expected auto-finish)")

    ball_end = sim._ball_world_position()
    if ball_end is None:
        _fail(f"{label}: ball position unavailable after kick")
    ball_xy = float(np.linalg.norm(ball_end[:2] - ball_start[:2]))
    if max_calf_span < 0.8:
        _fail(f"{label}: kick leg motion too small (calf_span={max_calf_span:.3f} rad)")

    return counter, {
        "ball_rel": ball_rel,
        "elapsed": elapsed,
        "max_act": max_act,
        "max_obs": max_obs,
        "max_jpos_err": max_jpos_err,
        "min_base_z": min_base_z,
        "max_calf_span": max_calf_span,
        "ball_xy": ball_xy,
        "steps": steps,
    }


def main() -> int:
    policy = resolve_pi_plus_kick_policy_path(MUJOCO_DIR)
    if policy is None or not policy.is_file():
        _fail(f"kick ONNX missing under pikick/ or assets: {policy}")

    sys.argv = [
        "test_pi_plus_kick",
        "--robot-type",
        "pi_plus",
        "--team-size",
        "1",
        "--no-webview",
        "--zmq",
        "--policy-device",
        "cpu",
        "--port",
        "5599",
    ]
    args = parse_runtime_args(MUJOCO_DIR)
    sim = MultiRobotMotrixSim(args)
    spec = sim.robot_specs.get(0)
    if spec is None or spec.pi_kick_hist is None:
        _fail("robot 0 kick buffers not initialized")

    counter = 0
    counter, warm_stats = _run_kick_session(
        sim,
        spec,
        counter=counter,
        warmup_steps=400,
        foot=0,
        label="warmup+right",
    )

    single = sim._build_pi_kick_single_obs(spec)
    if int(single.shape[0]) != PI_PLUS_KICK_SINGLE_OBS:
        _fail(f"single obs dim {single.shape[0]} != {PI_PLUS_KICK_SINGLE_OBS}")
    if abs(float(single[5]) + 1.0) > 0.05:
        _fail(f"gravity z expected ~-1, got {single[5]}")
    obs0 = sim._obs_pi_plus_kick(spec)
    if int(obs0.shape[0]) != PI_PLUS_KICK_NUM_OBS:
        _fail(f"stacked obs dim {obs0.shape[0]} != {PI_PLUS_KICK_NUM_OBS}")

    # Cold-start kick (demo path: little or no walk warmup).
    sim.reset(preserve_ball=False)
    counter, cold_stats = _run_kick_session(
        sim,
        spec,
        counter=0,
        warmup_steps=0,
        foot=0,
        label="cold-start+right",
    )

    # Left-foot kick after reset
    sim.reset(preserve_ball=False)
    sim._start_pi_kick(0, foot=1, death=0)
    single_l = sim._build_pi_kick_single_obs(spec)
    if float(single_l[12]) != 1.0:
        _fail(f"left-foot sign expected +1, got {single_l[12]}")
    for _ in range(30):
        counter = sim._step_control_cycle(counter)

    print("[PASS] Pi Plus kick acceptance test")
    print(f"  policy: {policy}")
    print(f"  warmup+right ball_rel@start: {warm_stats['ball_rel'].tolist()}")
    print(
        f"  warmup+right: steps={warm_stats['steps']}, elapsed={warm_stats['elapsed']:.2f}s, "
        f"max|action|={warm_stats['max_act']:.3f}, min_base_z={warm_stats['min_base_z']:.3f}, "
        f"calf_span={warm_stats['max_calf_span']:.3f} rad, ball_xy={warm_stats['ball_xy']:.3f} m"
    )
    print(
        f"  cold-start+right: min_base_z={cold_stats['min_base_z']:.3f}, "
        f"calf_span={cold_stats['max_calf_span']:.3f} rad, ball_xy={cold_stats['ball_xy']:.3f} m"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
