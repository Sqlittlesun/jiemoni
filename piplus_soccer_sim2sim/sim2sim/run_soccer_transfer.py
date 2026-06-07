#!/usr/bin/env python3
# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Soccer sim2sim transfer: run a trained PiPlus soccer policy in MuJoCo.

The policy is a plain MLP (no vision). Observation per control step, in
PolicyCfg order:

    base_ang_vel(3)*0.25 | projected_gravity(3) | soccer_command(7)
    | joint_pos_rel(22) | joint_vel(22)*0.05 | actions(22)

stacked over 8 frames -> 632-dim actor input.

Usage:
    conda activate instinct
    # kick a ball that spawns in front of the robot, 1.5 m/s, straight ahead
    python run_soccer_transfer.py --model_dir <exported_dir> --mode kick \
        --kick_speed 1.5 --kick_dir_deg 0

    # walk around with keyboard velocity control (numpad)
    python run_soccer_transfer.py --model_dir <exported_dir> --mode walk \
        --keyboard_control

    # walk up to a far ball then kick it
    python run_soccer_transfer.py --model_dir <exported_dir> --mode approach_kick \
        --kick_speed 2.0
"""

import argparse
import importlib
import math
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

DEFAULT_MODEL_DIR = Path(__file__).resolve().parents[1] / "models" / "exported"

try:
    from .mujoco_sim_soccer import SoccerMuJoCoSim
    from .observation_builder_soccer import SoccerObservationBuilder
    from .onnx_policy_soccer import SoccerOnnxPolicy
    from .soccer_command_builder import SoccerCommandBuilder
    from .soccer_scene import compose_soccer_scene
    from .policy_metadata import load_policy_metadata
    from .transfer_config import load_transfer_config
    from .robot_model import resolve_robot_xml, ROBOT_VARIANTS
except ImportError:
    from mujoco_sim_soccer import SoccerMuJoCoSim
    from observation_builder_soccer import SoccerObservationBuilder
    from onnx_policy_soccer import SoccerOnnxPolicy
    from soccer_command_builder import SoccerCommandBuilder
    from soccer_scene import compose_soccer_scene
    from policy_metadata import load_policy_metadata
    from transfer_config import load_transfer_config
    from robot_model import resolve_robot_xml, ROBOT_VARIANTS


def _default_ball_spawn(mode: str, ball_radius: float) -> np.ndarray:
    """Sensible ball spawn (world frame; robot starts at origin facing +x)."""
    if mode == "walk":
        return np.array([4.0, 0.0, ball_radius], dtype=np.float64)
    if mode == "approach_kick":
        return np.array([3.5, 0.0, ball_radius], dtype=np.float64)
    # kick: right in front of the robot
    return np.array([0.45, 0.0, ball_radius], dtype=np.float64)


def main():
    parser = argparse.ArgumentParser(description="PiPlus soccer sim2sim transfer")
    parser.add_argument("--model_dir", type=str, default=str(DEFAULT_MODEL_DIR), help="dir with actor.onnx (+ optional params/env.yaml)")
    parser.add_argument("--xml_path", type=str, default=None, help="override composed scene XML")
    parser.add_argument("--robot_xml", type=str, default=None, help="path to robot-only MJCF (else auto-resolve)")
    parser.add_argument("--robot_variant", type=str, default="PiPlus_S_12L8A0G2H0W", choices=list(ROBOT_VARIANTS))

    parser.add_argument("--mode", type=str, default="kick", choices=["walk", "kick", "approach_kick"])
    parser.add_argument("--vel_x", type=float, default=0.0)
    parser.add_argument("--vel_y", type=float, default=0.0)
    parser.add_argument("--vel_yaw", type=float, default=0.0)
    parser.add_argument("--kick_speed", type=float, default=1.5, help="desired ball speed target (m/s)")
    parser.add_argument("--kick_dir_deg", type=float, default=0.0, help="kick heading in WORLD frame (deg, 0=+x)")

    parser.add_argument("--ball_x", type=float, default=None)
    parser.add_argument("--ball_y", type=float, default=None)
    parser.add_argument("--ball_radius", type=float, default=0.11)
    parser.add_argument("--ball_mass", type=float, default=0.45)
    parser.add_argument("--ball_restitution", type=float, default=0.6)

    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--init_height", type=float, default=0.40)
    parser.add_argument("--no_render", action="store_true")
    parser.add_argument("--keyboard_control", action="store_true", help="numpad velocity control (walk/approach modes)")
    # ---- diagnostics / sim2sim A-B toggles ----
    parser.add_argument("--history_newest_first", action="store_true",
                        help="flatten obs history newest->oldest (try if robot destabilizes after ~1s)")
    parser.add_argument("--imu_ang_vel_body", action="store_true",
                        help="use body-local IMU angular velocity instead of the default world-frame (cvel)")
    parser.add_argument("--dump_obs", type=int, default=0,
                        help="print the first N observation vectors (per-term min/max) for sanity checking")
    args = parser.parse_args()

    # ---- policy + metadata ------------------------------------------------
    policy = SoccerOnnxPolicy(args.model_dir)
    metadata = load_policy_metadata(args.model_dir)
    transfer_cfg = load_transfer_config(args.model_dir, metadata.joint_names)
    if metadata.num_joints != policy.action_dim:
        raise ValueError(
            f"metadata joint count ({metadata.num_joints}) != ONNX action dim ({policy.action_dim})"
        )

    action_scale_isaac = transfer_cfg.action_scale if transfer_cfg.action_scale is not None else metadata.action_scale

    # ---- scene (compose floor + ball + robot include) ---------------------
    if args.xml_path is not None:
        scene_xml = args.xml_path
    else:
        robot_xml = args.robot_xml or resolve_robot_xml(args.robot_variant)
        out_dir = Path(args.model_dir) / "_soccer_scene"
        ball_spawn = _default_ball_spawn(args.mode, args.ball_radius)
        if args.ball_x is not None:
            ball_spawn[0] = args.ball_x
        if args.ball_y is not None:
            ball_spawn[1] = args.ball_y
        scene_xml = compose_soccer_scene(
            robot_xml_path=robot_xml,
            out_path=str(out_dir / "soccer_scene.xml"),
            ball_spawn=tuple(ball_spawn),
            ball_radius=args.ball_radius,
            ball_mass=args.ball_mass,
            ball_restitution=args.ball_restitution,
        )
    print(f"Using scene: {scene_xml}")
    print(
        f"Policy: joints={metadata.num_joints}, proprio_dim={policy.proprio_dim}, "
        f"metadata={metadata.source_path or 'builtin defaults'}, env.yaml={transfer_cfg.source_path or 'none'}"
    )

    # IMU body: from env.yaml scene.imu_body if present, else base_link.
    imu_body_name = transfer_cfg.observation.imu_body_name

    sim = SoccerMuJoCoSim(
        joint_names_isaac=metadata.joint_names,
        default_joint_pos_isaac=metadata.default_joint_pos,
        action_scale_isaac=action_scale_isaac,
        xml_path=scene_xml,
        robot_variant=args.robot_variant,
        control_dt=transfer_cfg.control_dt or 0.02,
        sim_dt=transfer_cfg.sim_dt or 0.005,
        init_height=args.init_height,
        imu_body_name=imu_body_name,
        ball_radius=args.ball_radius,
        imu_ang_vel_world=not args.imu_ang_vel_body,
        actuator_profile_isaac=transfer_cfg.actuator_profile,
    )

    ball_spawn = _default_ball_spawn(args.mode, args.ball_radius)
    if args.ball_x is not None:
        ball_spawn[0] = args.ball_x
    if args.ball_y is not None:
        ball_spawn[1] = args.ball_y
    sim.reset(ball_spawn_world=ball_spawn)

    obs_builder = SoccerObservationBuilder(
        default_joint_pos_isaac=metadata.default_joint_pos,
        num_history=8,
        history_steps=1,
        num_commands=SoccerCommandBuilder.NUM_COMMANDS,
        ang_vel_scale=transfer_cfg.observation.ang_vel_scale,
        joint_vel_scale=transfer_cfg.observation.joint_vel_scale,
        newest_first=args.history_newest_first,
    )
    if obs_builder.proprio_dim != policy.proprio_dim:
        raise ValueError(
            f"Observation proprio dim ({obs_builder.proprio_dim}) != ONNX actor input ({policy.proprio_dim}). "
            "Check num_history / num_commands / num_joints."
        )

    cmd_builder = SoccerCommandBuilder(
        mode=args.mode,
        vel_cmd=(args.vel_x, args.vel_y, args.vel_yaw),
        kick_dir_yaw_w=math.radians(args.kick_dir_deg),
        kick_speed=args.kick_speed,
    )
    cmd_builder.reset()

    cmd_limits = transfer_cfg.cmd_limits
    action_clip = transfer_cfg.action_clip

    # seed the command buffer with the initial command
    initial_cmd = cmd_builder.compute(sim.get_base_position(), sim.get_base_yaw(), sim.get_ball_position())
    obs_builder.reset(command=initial_cmd)

    last_action = np.zeros(policy.action_dim, dtype=np.float32)
    step_count = 0
    max_steps = int(args.duration / sim.control_dt)

    # ---- optional keyboard velocity control (walk / approach modes) -------
    vel_cmd = np.array([args.vel_x, args.vel_y, args.vel_yaw], dtype=np.float32)
    vel_cmd[:] = np.clip(vel_cmd, -cmd_limits, cmd_limits)

    def adjust_vel(idx, inc):
        vel_cmd[idx] = float(np.clip(vel_cmd[idx] + inc, -cmd_limits[idx], cmd_limits[idx]))
        cmd_builder.set_velocity(vel_cmd)
        print(f"vel_cmd -> [{vel_cmd[0]:.2f}, {vel_cmd[1]:.2f}, {vel_cmd[2]:.2f}]")

    listener = None
    if args.keyboard_control:
        try:
            kb = importlib.import_module("pynput.keyboard")

            def on_press(key):
                try:
                    c = key.char
                except AttributeError:
                    c = None
                mapping = {"8": (0, 0.2), "2": (0, -0.2), "4": (1, 0.2), "6": (1, -0.2),
                           "7": (2, 0.3), "9": (2, -0.3)}
                if c in mapping:
                    adjust_vel(*mapping[c])
                elif c == "5":
                    vel_cmd[:] = 0.0
                    cmd_builder.set_velocity(vel_cmd)
                    print("vel_cmd -> [0.00, 0.00, 0.00]")

            listener = kb.Listener(on_press=on_press)
            listener.start()
            print("Keyboard: numpad 8/2 vx, 4/6 vy, 7/9 yaw, 5 stop")
        except ImportError:
            print("[WARN] pynput not installed, keyboard control disabled.")

    # ---- control loop -----------------------------------------------------
    def do_step():
        nonlocal last_action, step_count

        # 1) read state at control step t
        robot_pos = sim.get_base_position()
        robot_yaw = sim.get_base_yaw()
        ball_pos = sim.get_ball_position()

        # 2) live 7-dim soccer command
        command = cmd_builder.compute(robot_pos, robot_yaw, ball_pos)

        # 3) push obs (one entry per control step), actions term = last_action
        obs_builder.update(
            base_ang_vel=sim.get_imu_ang_vel(),
            base_quat=sim.get_imu_quat(),
            joint_pos=sim.get_joint_pos(),
            joint_vel=sim.get_joint_vel(),
            action=last_action,
            command=command,
        )

        # 4) policy inference
        obs = obs_builder.get_observation()
        if args.dump_obs and step_count < args.dump_obs:
            p = obs["proprio"][0]
            H = obs_builder.num_history
            nj = obs_builder.num_joints
            nc = obs_builder.num_commands
            segs = [("ang_vel", 3), ("gravity", 3), ("command", nc),
                    ("joint_pos", nj), ("joint_vel", nj), ("actions", nj)]
            off = 0
            parts = []
            for name, d in segs:
                blk = p[off:off + H * d]
                parts.append(f"{name}[{blk.min():+.2f},{blk.max():+.2f}]")
                off += H * d
            print(f"  [obs t={step_count}] dim={p.size} " + " ".join(parts))
        action = policy.infer(obs["proprio"])[0]
        if action_clip is not None:
            action = np.clip(action, action_clip[0], action_clip[1])

        # 5) apply and advance physics by one control step (decimation substeps)
        sim.apply_action(action)
        sim.step()

        last_action = action.copy()
        step_count += 1
        return command

    def do_reset():
        nonlocal last_action
        spawn = _default_ball_spawn(args.mode, args.ball_radius)
        if args.ball_x is not None:
            spawn[0] = args.ball_x
        if args.ball_y is not None:
            spawn[1] = args.ball_y
        sim.reset(ball_spawn_world=spawn)
        cmd_builder.reset()
        init_cmd = cmd_builder.compute(sim.get_base_position(), sim.get_base_yaw(), sim.get_ball_position())
        obs_builder.reset(command=init_cmd)
        last_action = np.zeros(policy.action_dim, dtype=np.float32)

    print(f"mode={args.mode}, kick_speed={args.kick_speed}, kick_dir={args.kick_dir_deg} deg")

    if args.no_render:
        print("Running headless...")
        while step_count < max_steps:
            if sim.is_fallen():
                print(f"  fallen at t={sim.get_time():.2f}s, resetting...")
                do_reset()
            cmd = do_step()
            if step_count % 50 == 0:
                pos = sim.get_base_position()
                bpos = sim.get_ball_position()
                bvel = np.linalg.norm(sim.get_ball_velocity())
                print(
                    f"  t={sim.get_time():.2f}s pos=[{pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}] "
                    f"ball=[{bpos[0]:.2f},{bpos[1]:.2f}] |v_ball|={bvel:.2f} "
                    f"cmd_ball_b=[{cmd[3]:.2f},{cmd[4]:.2f}] kick_dir_b={cmd[5]:.2f} kick_spd={cmd[6]:.2f}"
                )
    else:
        with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
            viewer.cam.distance = 4.0
            viewer.cam.elevation = -20.0
            viewer.cam.azimuth = 135.0
            viewer.cam.lookat[:] = [0.5, 0, 0.4]

            while viewer.is_running() and step_count < max_steps:
                if sim.is_fallen():
                    print(f"  fallen at t={sim.get_time():.2f}s, resetting...")
                    do_reset()
                    viewer.sync()
                    time.sleep(0.3)
                    continue

                step_start = time.time()
                cmd = do_step()

                if step_count % 50 == 0:
                    pos = sim.get_base_position()
                    bpos = sim.get_ball_position()
                    bvel = np.linalg.norm(sim.get_ball_velocity())
                    print(
                        f"  t={sim.get_time():.2f}s pos=[{pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}] "
                        f"ball=[{bpos[0]:.2f},{bpos[1]:.2f}] |v_ball|={bvel:.2f} "
                        f"action=[{last_action.min():.2f},{last_action.max():.2f}]"
                    )

                viewer.sync()
                sleep_time = sim.control_dt - (time.time() - step_start)
                if sleep_time > 0:
                    time.sleep(sleep_time)

    if listener is not None:
        listener.stop()
    print(f"\nDone. steps={step_count}, sim_time={sim.get_time():.2f}s")


if __name__ == "__main__":
    main()
