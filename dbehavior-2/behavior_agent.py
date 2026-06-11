# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Single-robot decision agent: chains dbehavior + dplanner together.

Usage::

    agent = BehaviorAgent(robot_id=1, config_dir="config", ...)
    vel, planner_info, joy = agent.tick(vi, mi, gc, team_infos)
    # vel is [vx, vy, wz] in m/s for sim.set_command()
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Optional

from dbehavior._ros_compat import install_rospy_shim
install_rospy_shim()

from dbehavior.params import Parameter, load_config
from dbehavior.core.dblackboard import DBlackboard
from dbehavior.behavior_runner import BehaviorRunner
from dbehavior.dplanner import MotionHubCommunicator, MotionCommConfig, load_dplanner_config
from dbehavior.messages import (
    VisionInfo, MotionInfo, GCInfo, TeamInfo, PlannerInfo, BodyCommand,
)

_log = logging.getLogger("dbehavior.BehaviorAgent")


class BehaviorAgent:
    """Single robot: perception → behavior tree → dplanner → velocity."""

    def __init__(self,
                 robot_id: int = 1,
                 config_dir: str | Path = "config",
                 dplanner_config_path: Optional[str | Path] = None,
                 role: Optional[str] = None,
                 attack_right: bool = True,
                 team_number: int = 12,
                 ):
        self.robot_id = int(robot_id)

        # Load dbehavior config
        config_dir = Path(config_dir)
        cfg = load_config(str(config_dir))
        param = Parameter(cfg, robot_id=robot_id,
                          role=role, attack_right=attack_right,
                          team_number=team_number, simulation=True)

        # Create blackboard + behavior runner
        self.bb = DBlackboard(param=param)
        self.runner = BehaviorRunner(self.bb)

        # Create dplanner
        if dplanner_config_path is not None:
            dplanner_cfg = load_dplanner_config(dplanner_config_path)
        else:
            dplanner_cfg = MotionCommConfig()
        self.planner = MotionHubCommunicator(dplanner_cfg)

        _log.info("BehaviorAgent robot_id=%d role=%s ready",
                   robot_id, self.bb.current_role_name)

    def tick(self,
             vision_info: VisionInfo,
             motion_info: MotionInfo,
             gc_info: GCInfo,
             team_infos: Optional[list[TeamInfo]] = None,
             ) -> tuple[list[float], PlannerInfo, float]:
        """One decision frame.

        Returns:
            vel_cmd:     [vx, vy, wz] in m/s
            planner_info: PlannerInfo for downstream (striker lock etc.)
            joy_x:       float, 1.0 = trigger kick
        """
        # 1. Inject perception
        self.bb.inject_vision_info(vision_info)
        self.bb.inject_motion_info(motion_info)
        self.bb.inject_gc_info(gc_info)
        if team_infos:
            self.bb.inject_team_info(team_infos)

        # 2. Run behavior tree
        self.runner.step()

        # 3. Read body command (cm, degrees)
        body = self.runner.get_body_command()

        # 4. Feed to dplanner (dplanner converts cm→m internally)
        rp = vision_info.robot_pos
        bg = vision_info.ball_global
        bf = vision_info.ball_field
        obs = [(o.x, o.y, o.z) for o in vision_info.obstacles_field]

        vel, planner_info, joy = self.planner.step(
            action_global_cm=(body.x, body.y, body.t),
            gait_type=body.gait_type,
            robot_global_cm=(rp.x, rp.y, rp.z),
            ball_global_cm=(bg.x, bg.y, bg.z),
            ball_field_cm=(bf.x, bf.y, bf.z),
            obstacles_cm=obs,
        )

        return vel, planner_info, joy

    @property
    def current_role_name(self) -> str:
        return self.bb.current_role_name

    @property
    def behavior_info(self):
        return self.runner.get_behavior_info()


# ── Standalone entry point (ZMQ client, like decider's SimAgent) ──────

def run_behavior_agent(ip: str = "127.0.0.1", port: int = 5555,
                       robot_id: int = 0, team_color: str = "red",
                       config_dir: str = "config",
                       dplanner_config: str = "config_dplanner/motion_comm_params.yaml",
                       sim_hz: float = 50.0):
    """Main loop: connect to sim via ZMQ, run behavior+dplanner each tick.

    This mirrors decider/decider.py SimAgent.run().
    """
    import sys, os, time, logging
    from pathlib import Path

    # Setup logging
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        handlers=[logging.StreamHandler()],
    )
    _log = logging.getLogger("dbehavior.agent")

    # Resolve paths relative to this file
    _here = Path(__file__).resolve().parent
    config_dir = str(_here / config_dir)
    dplanner_config = str(_here / dplanner_config)

    # Import ZMQ client (reuse decider's)
    _decider_path = str(_here.parent / "decider")
    if _decider_path not in sys.path:
        sys.path.insert(0, _decider_path)
    from interfaces.sim_client import SimClient

    # Import bridge
    from dbehavior.bridge import SimDataBridge

    # Create agent
    agent = BehaviorAgent(
        robot_id=robot_id,
        config_dir=config_dir,
        dplanner_config_path=dplanner_config,
    )
    bridge = SimDataBridge()

    client = SimClient(ip=ip, port=str(port))

    # Map team-local robot_id to simulation global ID.
    # Sim uses: red 0..6, blue 7..13 (MAX_ROBOTS_PER_TEAM=7).
    SIM_MAX_ROBOTS_PER_TEAM = 7
    sim_robot_id = robot_id
    if team_color == "blue":
        sim_robot_id = robot_id + SIM_MAX_ROBOTS_PER_TEAM

    _log.info("Connected to sim at %s:%s, robot_id=%d team=%s sim_global_id=%d",
              ip, port, robot_id, team_color, sim_robot_id)

    last_state: dict = {}
    tick_period = 1.0 / max(sim_hz, 1.0) if sim_hz > 0 else None

    # Startup phase: if sim has a referee (use_referee=true), the game starts
    # in STATE_INITIAL and needs a GC command to advance to READY → SET → PLAYING.
    # Send a kick-off command on the first frame to auto-start.
    from dbehavior.messages import GCInfo
    _gc_startup_sent = False

    # Fallback: if no referee running, simulate a referee sequence so the
    # behavior tree runs the full initial-entry flow:
    #   INITIAL (1s) → EntryScanField
    #   READY   (wait until robot reaches init_pos)
    #   → PLAYING (real sim state)
    STARTUP_INITIAL_DURATION = 1.0
    STARTUP_READY_MAX_DURATION = 15.0
    startup_start = time.perf_counter()
    _startup_phase = "initial"  # initial → ready → done

    while True:
        try:
            loop_start = time.perf_counter()

            # 1. Send GC kick-off command on first frame (for use_referee sim)
            if not _gc_startup_sent and last_state:
                gc_state = last_state.get("gamecontroller", {}).get("state", "")
                if gc_state == "STATE_INITIAL":
                    _log.info("Referee in INITIAL — sending kick-off command")
                    client.communicate(cmd=[0.0, 0.0, 0.0], robot_id=sim_robot_id,
                                       gc_cmd=[1, 0, 0, 0, 0])
                _gc_startup_sent = True

            # 2. Decision
            if last_state:
                vi, mi, gc, ti = bridge.extract_all(
                    last_state, robot_id, team_color)
                # Fallback: no referee → simulate GC states so the behavior
                # tree runs the full initial-entry sequence (WalkOntoField →
                # GoTowardInitPos → GoToInitPos) before playing.
                elapsed_since_startup = time.perf_counter() - startup_start
                if _startup_phase == "initial":
                    if elapsed_since_startup < STARTUP_INITIAL_DURATION:
                        gc.state = GCInfo.STATE_INITIAL
                    else:
                        _startup_phase = "ready"
                        _log.info("Startup phase: INITIAL done → READY (walk to init_pos)")
                if _startup_phase == "ready":
                    gc.state = GCInfo.STATE_READY
                    # Once the robot reaches init_pos (GoToInitPos sets
                    # startup_init_reached), transition to PLAYING.
                    if agent.bb.startup_init_reached:
                        _startup_phase = "done"
                        _log.info("Startup phase: robot reached init_pos → PLAYING")
                    elif elapsed_since_startup > STARTUP_INITIAL_DURATION + STARTUP_READY_MAX_DURATION:
                        _startup_phase = "done"
                        _log.warning("Startup phase: timeout %ds reached, forcing PLAYING",
                                     STARTUP_READY_MAX_DURATION)
                vel, planner_info, joy = agent.tick(vi, mi, gc, ti)
                cmd = [float(vel[0]), float(vel[1]), float(vel[2])]
            else:
                cmd = [0.0, 0.0, 0.0]

            # 3. Send command (use sim global ID), receive new state
            resp = client.communicate(cmd, robot_id=sim_robot_id)
            if resp and "state" in resp:
                last_state = resp["state"]

            if tick_period is not None:
                elapsed = time.perf_counter() - loop_start
                if elapsed < tick_period:
                    time.sleep(tick_period - elapsed)

        except KeyboardInterrupt:
            _log.info("Shutting down")
            break
        except Exception as e:
            _log.error("Error in loop: %s", e)
            import traceback
            traceback.print_exc()
            time.sleep(1.0)


if __name__ == "__main__":
    import sys, os
    # Ensure project root is on sys.path for `from dbehavior.xxx` imports
    _proj_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    if _proj_root not in sys.path:
        sys.path.insert(0, _proj_root)

    import argparse
    ap = argparse.ArgumentParser(description="MOS dbehavior + dplanner agent")
    ap.add_argument("--ip", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--id", type=int, default=0, help="Robot ID")
    ap.add_argument("--color", default="red", choices=["red", "blue"])
    ap.add_argument("--config-dir", default="config")
    ap.add_argument("--dplanner-config", default="config_dplanner/motion_comm_params.yaml")
    ap.add_argument("--sim-hz", type=float, default=50.0)
    args = ap.parse_args()
    run_behavior_agent(
        ip=args.ip, port=args.port, robot_id=args.id,
        team_color=args.color, config_dir=args.config_dir,
        dplanner_config=args.dplanner_config, sim_hz=args.sim_hz,
    )
