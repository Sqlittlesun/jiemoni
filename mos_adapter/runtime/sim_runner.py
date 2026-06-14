from __future__ import annotations

import argparse
import contextlib
import io
import logging
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

from mos_adapter.compat.messages import GCInfo, HeadCommand, PlannerInfo
from mos_adapter.planner.motion_hub import MotionHubPlanner, PlannerOutput
from mos_adapter.planner.motion_hub_legacy import MotionHubPlanner as LegacyMotionHubPlanner
from mos_adapter.runtime.dbehavior_runtime import DBehaviorRuntime
from mos_adapter.sim.command_response import CommandResponseConfig, CommandResponseModel
from mos_adapter.sim.motion_feedback import SimMotionFeedback
from mos_adapter.sim.perception_model import PerceptionConfig, PerceptionModel
from mos_adapter.sim.state_adapter import AdapterConfig, StateAdapter


@contextlib.contextmanager
def _maybe_suppress_mos_logs(enabled: bool):
    if not enabled:
        yield
        return
    ros_logger = logging.getLogger("ros_shim")
    previous_level = ros_logger.level
    ros_logger.setLevel(logging.CRITICAL + 1)
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            yield
    finally:
        ros_logger.setLevel(previous_level)


def resolve_robot_id(player_id: int, robot_id: Optional[int]) -> int:
    if robot_id is not None:
        return int(robot_id)
    return int(player_id) + 1


def resolve_sim_robot_id(color: str, player_id: int, team_stride: int = 7) -> int:
    if str(color).lower() == "blue":
        return int(team_stride) + int(player_id)
    return int(player_id)


@dataclass
class RunnerConfig:
    project_root: Path
    color: str = "red"
    player_id: int = 0
    robot_id: Optional[int] = None
    team_number: int = 12
    attack_right: Optional[bool] = None
    role_param: str = "striker"
    behavior_class: str = "GCDynamic"
    motion_hub: str = "sim"
    mirror_blue: bool = False
    red_count: int = 7
    sim_team_stride: int = 7
    ip: str = "127.0.0.1"
    port: int = 5555
    rate_hz: float = 50.0
    steps: Optional[int] = None
    timeout_ms: int = 1000
    debug_actions: bool = False
    debug_coordinates: bool = False
    diag_interval_sec: float = 0.0
    quiet_mos_logs: bool = False
    ball_visible: str = "always"
    ball_dropout_prob: float = 0.0
    ball_fov_deg: float = 120.0
    ball_max_distance_m: float = 10.0
    robot_pose_noise_std_cm: float = 0.0
    robot_yaw_noise_std_deg: float = 0.0
    ball_global_noise_std_cm: float = 0.0
    ball_field_noise_std_cm: float = 0.0
    obstacle_from_robots: bool = True
    perception_seed: Optional[int] = None
    gc_connected: Optional[bool] = None
    gc_state: Optional[int] = None
    gc_secondary_state: Optional[int] = None
    sim_yaw_deadband: float = 0.0
    sim_yaw_gain: float = 1.0
    sim_yaw_max: Optional[float] = None

    @property
    def mos_attack_right(self) -> bool:
        if self.attack_right is not None:
            return bool(self.attack_right)
        return True


@dataclass
class RunnerStats:
    steps: int = 0
    nonzero_cmd_steps: int = 0
    first_nonzero_cmd_step: Optional[int] = None
    kick_steps: int = 0
    gait_counts: dict[int, int] = None
    last_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        if self.gait_counts is None:
            self.gait_counts = {}

    def observe(self, planner_output: PlannerOutput, epsilon: float = 1e-5) -> None:
        self.steps += 1
        gait = int(planner_output.gait_type)
        self.gait_counts[gait] = self.gait_counts.get(gait, 0) + 1
        self.last_cmd_vel = tuple(float(v) for v in planner_output.cmd_vel)
        if any(abs(v) > epsilon for v in planner_output.cmd_vel):
            self.nonzero_cmd_steps += 1
            if self.first_nonzero_cmd_step is None:
                self.first_nonzero_cmd_step = self.steps
        if planner_output.kick:
            self.kick_steps += 1


@dataclass
class RunnerStepResult:
    planner_output: PlannerOutput
    payload: dict[str, Any]


class SimZmqClient:
    def __init__(self, ip: str, port: int, timeout_ms: int = 1000) -> None:
        import zmq

        self._zmq = zmq
        self.address = f"tcp://{ip}:{int(port)}"
        self.timeout_ms = int(timeout_ms)
        self.context = zmq.Context()
        self.socket = self._connect_socket()

    def _connect_socket(self):
        socket = self.context.socket(self._zmq.REQ)
        socket.setsockopt(self._zmq.RCVTIMEO, self.timeout_ms)
        socket.setsockopt(self._zmq.LINGER, 0)
        socket.connect(self.address)
        return socket

    def _reconnect_socket(self) -> None:
        self.socket.close()
        self.socket = self._connect_socket()

    def request(self, payload: dict[str, Any]) -> Optional[dict[str, Any]]:
        try:
            self.socket.send_json(payload)
            return self.socket.recv_json()
        except self._zmq.error.Again:
            # REQ sockets cannot send a new request after a timed-out recv.
            self._reconnect_socket()
            return None

    def close(self) -> None:
        self.socket.close()
        self.context.term()


class MosSimRunner:
    def __init__(
        self,
        config: RunnerConfig,
        runtime: Optional[DBehaviorRuntime] = None,
        planner: Optional[MotionHubPlanner] = None,
        state_adapter: Optional[StateAdapter] = None,
        motion_feedback: Optional[SimMotionFeedback] = None,
    ) -> None:
        self.config = config
        self.mos_robot_id = resolve_robot_id(config.player_id, config.robot_id)
        self.sim_robot_id = resolve_sim_robot_id(config.color, config.player_id, config.sim_team_stride)
        self.planner_info = PlannerInfo()
        self.stats = RunnerStats()
        self._last_diag_log_time: Optional[float] = None
        self.motion_feedback = motion_feedback or SimMotionFeedback()
        adapter_config = AdapterConfig(
            color=config.color,
            player_id=config.player_id,
            robot_id=self.mos_robot_id,
            team_number=config.team_number,
            attack_right=config.mos_attack_right,
            red_count=config.red_count,
            sim_team_stride=config.sim_team_stride,
            mirror_blue=config.mirror_blue,
            gc_connected_override=config.gc_connected,
            gc_state_override=config.gc_state,
            gc_secondary_state_override=config.gc_secondary_state,
        )
        perception_config = PerceptionConfig(
            ball_visible=config.ball_visible,
            ball_fov_deg=config.ball_fov_deg,
            ball_max_distance_m=config.ball_max_distance_m,
            ball_dropout_prob=config.ball_dropout_prob,
            robot_pose_noise_std_cm=config.robot_pose_noise_std_cm,
            robot_yaw_noise_std_deg=config.robot_yaw_noise_std_deg,
            ball_global_noise_std_cm=config.ball_global_noise_std_cm,
            ball_field_noise_std_cm=config.ball_field_noise_std_cm,
            obstacle_from_robots=config.obstacle_from_robots,
            seed=config.perception_seed,
        )
        self.state_adapter = state_adapter or StateAdapter(adapter_config, PerceptionModel(perception_config))
        if runtime is None:
            with _maybe_suppress_mos_logs(config.quiet_mos_logs):
                self.runtime = DBehaviorRuntime(
                    config.project_root,
                    robot_id=self.mos_robot_id,
                    behavior_class=config.behavior_class,
                    role_param=config.role_param,
                    attack_right=config.mos_attack_right,
                    team_number=config.team_number,
                )
        else:
            self.runtime = runtime
        self.planner = planner or self._build_planner(config.motion_hub)
        self.command_response = CommandResponseModel(
            CommandResponseConfig(
                yaw_deadband=config.sim_yaw_deadband,
                yaw_gain=config.sim_yaw_gain,
                yaw_max=config.sim_yaw_max,
            )
        )

    @staticmethod
    def _build_planner(mode: str):
        if str(mode).lower() == "legacy":
            return LegacyMotionHubPlanner()
        return MotionHubPlanner()

    def step_state(self, sim_state: dict[str, Any]) -> RunnerStepResult:
        frame = self.state_adapter.build_frame(sim_state, planner=self.planner_info)
        frame.motion = self.motion_feedback.apply(frame.motion)
        action = self._runtime_step(frame)
        planner_output = self.planner.step(frame.vision, action)
        self.motion_feedback.observe_head_command(planner_output.head_cmd)
        self.motion_feedback.observe_cmd_vel(planner_output.cmd_vel)
        self.planner_info = planner_output.planner_info
        self.stats.observe(planner_output)
        if self.config.debug_coordinates:
            self._log_coordinates(sim_state, frame, action, planner_output)
        self._maybe_log_diagnostics(sim_state, frame, action, planner_output)
        if self.config.debug_actions:
            self._log_step(frame, planner_output)
        return RunnerStepResult(
            planner_output=planner_output,
            payload=self._payload_from_output(planner_output),
        )

    def _runtime_step(self, frame) -> Any:
        with _maybe_suppress_mos_logs(self.config.quiet_mos_logs):
            return self.runtime.step(frame)

    def _log_step(self, frame, planner_output: PlannerOutput) -> None:
        head = planner_output.head_cmd
        cur = frame.motion.curPlat
        sent_cmd = self.command_response.apply(planner_output.cmd_vel)
        logging.getLogger(__name__).info(
            "step gait=%s phase=%s cmd=(%.3f,%.3f,%.3f) sent=(%.3f,%.3f,%.3f) kick=%s head=(%.1f,%.1f) curPlat=(%.1f,%.1f)",
            planner_output.gait_type,
            planner_output.dribble_phase,
            planner_output.cmd_vel[0],
            planner_output.cmd_vel[1],
            planner_output.cmd_vel[2],
            sent_cmd[0],
            sent_cmd[1],
            sent_cmd[2],
            int(planner_output.kick),
            float(getattr(head, "pitch", 0.0)) if head is not None else 0.0,
            float(getattr(head, "yaw", 0.0)) if head is not None else 0.0,
            cur.pitch,
            cur.yaw,
        )

    def _log_coordinates(self, sim_state: dict[str, Any], frame, action, planner_output: PlannerOutput) -> None:
        robot = self.state_adapter._find_self_robot(sim_state)
        ball = sim_state.get("ball", {}) if isinstance(sim_state, dict) else {}
        body = action.bodyCmd
        sent_cmd = self.command_response.apply(planner_output.cmd_vel)
        logging.getLogger(__name__).info(
            "coord color=%s player=%s robot=%s attack_right=%s mirror_blue=%s | "
            "sim robot=(%.3f,%.3f,%.1fdeg) ball=(%.3f,%.3f) | "
            "mos robot=(%.1f,%.1f,%.1fdeg) ball_global=(%.1f,%.1f) ball_field=(%.1f,%.1f) | "
            "body=(gait=%s x=%.1f y=%.1f t=%.1f power=%.2f) phase=%s cmd=(%.3f,%.3f,%.3f) sent=(%.3f,%.3f,%.3f)",
            self.config.color,
            self.config.player_id,
            self.mos_robot_id,
            self.config.mos_attack_right,
            self.config.mirror_blue,
            float(robot.get("x", 0.0)),
            float(robot.get("y", 0.0)),
            float(robot.get("theta", 0.0)) * 180.0 / 3.141592653589793,
            float(ball.get("x", 0.0)),
            float(ball.get("y", 0.0)),
            frame.vision.robot_pos.x,
            frame.vision.robot_pos.y,
            frame.vision.robot_pos.z,
            frame.vision.ball_global.x,
            frame.vision.ball_global.y,
            frame.vision.ball_field.x,
            frame.vision.ball_field.y,
            int(getattr(body, "gait_type", 0)),
            float(getattr(body, "x", 0.0)),
            float(getattr(body, "y", 0.0)),
            float(getattr(body, "t", 0.0)),
            float(getattr(body, "power", 0.0)),
            int(planner_output.dribble_phase),
            planner_output.cmd_vel[0],
            planner_output.cmd_vel[1],
            planner_output.cmd_vel[2],
            sent_cmd[0],
            sent_cmd[1],
            sent_cmd[2],
        )

    def _maybe_log_diagnostics(self, sim_state: dict[str, Any], frame, action, planner_output: PlannerOutput) -> None:
        interval = float(self.config.diag_interval_sec or 0.0)
        if interval <= 0.0:
            return
        now = time.monotonic()
        if self._last_diag_log_time is not None and now - self._last_diag_log_time < interval:
            return
        self._last_diag_log_time = now
        self._log_diagnostics(sim_state, frame, action, planner_output)

    def _log_diagnostics(self, sim_state: dict[str, Any], frame, action, planner_output: PlannerOutput) -> None:
        robot = self.state_adapter._find_self_robot(sim_state)
        ball = sim_state.get("ball", {}) if isinstance(sim_state, dict) else {}
        raw_gc = sim_state.get("gamecontroller", {}) if isinstance(sim_state, dict) else {}
        body = action.bodyCmd
        gc = frame.gc
        sent_cmd = self.command_response.apply(planner_output.cmd_vel)
        logging.getLogger(__name__).info(
            "diag color=%s player=%s robot=%s attack_right=%s mirror_blue=%s | "
            "sim robot=(%.3f,%.3f,%.1fdeg) ball=(%.3f,%.3f) | "
            "mos robot=(%.1f,%.1f,%.1fdeg) ball_global=(%.1f,%.1f) ball_field=(%.1f,%.1f) | "
            "body=(gait=%s x=%.1f y=%.1f t=%.1f power=%.2f) phase=%s cmd=(%.3f,%.3f,%.3f) sent=(%.3f,%.3f,%.3f) kick=%s | "
            "gc=(connected=%s state=%s secondary=%s kickoff=%s penalised=%s score=%s:%s secs=%s secondary_time=%s raw=%s)",
            self.config.color,
            self.config.player_id,
            self.mos_robot_id,
            self.config.mos_attack_right,
            self.config.mirror_blue,
            float(robot.get("x", 0.0)),
            float(robot.get("y", 0.0)),
            float(robot.get("theta", 0.0)) * 180.0 / 3.141592653589793,
            float(ball.get("x", 0.0)),
            float(ball.get("y", 0.0)),
            frame.vision.robot_pos.x,
            frame.vision.robot_pos.y,
            frame.vision.robot_pos.z,
            frame.vision.ball_global.x,
            frame.vision.ball_global.y,
            frame.vision.ball_field.x,
            frame.vision.ball_field.y,
            int(getattr(body, "gait_type", 0)),
            float(getattr(body, "x", 0.0)),
            float(getattr(body, "y", 0.0)),
            float(getattr(body, "t", 0.0)),
            float(getattr(body, "power", 0.0)),
            int(planner_output.dribble_phase),
            planner_output.cmd_vel[0],
            planner_output.cmd_vel[1],
            planner_output.cmd_vel[2],
            sent_cmd[0],
            sent_cmd[1],
            sent_cmd[2],
            int(planner_output.kick),
            bool(gc.connected),
            int(gc.state),
            int(gc.secondaryState),
            bool(gc.kickoff),
            bool(gc.penalised),
            int(gc.ourScore),
            int(gc.enemyScore),
            int(gc.secsRemaining),
            int(gc.secondaryTime),
            _compact_raw_gc(raw_gc),
        )

    def _payload_from_output(self, planner_output: PlannerOutput) -> dict[str, Any]:
        shaped_cmd = self.command_response.apply(planner_output.cmd_vel)
        payload = {
            "cmd": [float(v) for v in shaped_cmd],
            "id": int(self.sim_robot_id),
            "kick": 1 if planner_output.kick else 0,
            "timestamp": time.time(),
            "source": "mos_adapter",
            "sim_robot_id": int(self.sim_robot_id),
            "mos_robot_id": int(self.mos_robot_id),
            "gait_type": int(planner_output.gait_type),
            "dribble_phase": int(planner_output.dribble_phase),
        }
        if tuple(shaped_cmd) != tuple(planner_output.cmd_vel):
            payload["raw_cmd"] = [float(v) for v in planner_output.cmd_vel]
        head_cmd = planner_output.head_cmd
        if head_cmd is not None:
            payload["head_cmd"] = _head_command_dict(head_cmd)
        return payload

    def run(self, client: Optional[SimZmqClient] = None) -> None:
        owns_client = client is None
        if client is None:
            client = SimZmqClient(self.config.ip, self.config.port, self.config.timeout_ms)
        period = 1.0 / self.config.rate_hz if self.config.rate_hz > 0 else None
        payload = self._idle_payload()
        steps_done = 0
        try:
            while self.config.steps is None or steps_done < self.config.steps:
                loop_start = time.perf_counter()
                response = client.request(payload)
                if response is None:
                    logging.getLogger(__name__).warning("Timed out waiting for simulator response")
                    continue
                sim_state = response.get("state", {})
                result = self.step_state(sim_state)
                payload = result.payload
                steps_done += 1
                if period is not None:
                    sleep_time = period - (time.perf_counter() - loop_start)
                    if sleep_time > 0:
                        time.sleep(sleep_time)
        finally:
            if owns_client:
                client.close()
            logging.getLogger(__name__).info(
                "MOS adapter summary: steps=%s nonzero_cmd_steps=%s first_nonzero_cmd_step=%s kick_steps=%s gait_counts=%s last_cmd=(%.3f,%.3f,%.3f)",
                self.stats.steps,
                self.stats.nonzero_cmd_steps,
                self.stats.first_nonzero_cmd_step,
                self.stats.kick_steps,
                dict(sorted(self.stats.gait_counts.items())),
                self.stats.last_cmd_vel[0],
                self.stats.last_cmd_vel[1],
                self.stats.last_cmd_vel[2],
            )

    def _idle_payload(self) -> dict[str, Any]:
        return {
            "cmd": [0.0, 0.0, 0.0],
            "id": int(self.sim_robot_id),
            "kick": 0,
            "timestamp": time.time(),
            "source": "mos_adapter",
            "sim_robot_id": int(self.sim_robot_id),
            "mos_robot_id": int(self.mos_robot_id),
        }


def _head_command_dict(head_cmd: HeadCommand) -> dict[str, float]:
    return {
        "pitch": float(getattr(head_cmd, "pitch", 0.0)),
        "yaw": float(getattr(head_cmd, "yaw", 0.0)),
        "pitchSpeed": float(getattr(head_cmd, "pitchSpeed", 0.0)),
        "yawSpeed": float(getattr(head_cmd, "yawSpeed", 0.0)),
    }


def _compact_raw_gc(raw_gc: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(raw_gc, dict):
        return {}
    keys = (
        "state",
        "state_name",
        "secondary_state",
        "secondary_state_name",
        "set_play",
        "set_play_name",
        "kicking_team",
        "kicking_side",
        "secs_remaining",
        "secondary_time",
    )
    return {key: raw_gc[key] for key in keys if key in raw_gc}


def _parse_gc_state(value: str | None) -> Optional[int]:
    if value is None or value == "sim":
        return None
    mapping = {
        "initial": GCInfo.STATE_INITIAL,
        "ready": GCInfo.STATE_READY,
        "set": GCInfo.STATE_SET,
        "playing": GCInfo.STATE_PLAYING,
        "finished": GCInfo.STATE_FINISHED,
    }
    lower = value.lower()
    if lower in mapping:
        return mapping[lower]
    return int(value)


def _parse_gc_secondary_state(value: str | None) -> Optional[int]:
    if value is None or value == "sim":
        return None
    mapping = {
        "normal": GCInfo.STATE2_NORMAL,
        "penaltyshoot": GCInfo.STATE2_PENALTYSHOOT,
        "overtime": GCInfo.STATE2_OVERTIME,
        "timeout": GCInfo.STATE2_TIMEOUT,
        "direct_freekick": GCInfo.STATE2_DIRECT_FREEKICK,
        "indirect_freekick": GCInfo.STATE2_INDIRECT_FREEKICK,
        "penaltykick": GCInfo.STATE2_PENALTYKICK,
        "corner_kick": GCInfo.STATE2_CORNER_KICK,
        "goal_kick": GCInfo.STATE2_GOAL_KICK,
        "throw_in": GCInfo.STATE2_THROW_IN,
    }
    lower = value.lower().replace("-", "_")
    if lower in mapping:
        return mapping[lower]
    return int(value)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run MOS dbehavior against MOS-SIM-PRACTICE without ROS.")
    parser.add_argument("--ip", default="127.0.0.1", help="Simulator ZMQ host")
    parser.add_argument("--port", type=int, default=5555, help="Simulator ZMQ port")
    parser.add_argument("--color", choices=["red", "blue"], default="red", help="Team color")
    parser.add_argument("--player-id", type=int, default=0, help="0-based simulator player id within the team")
    parser.add_argument("--robot-id", type=int, default=None, help="1-based MOS robot id for ZJUDANCER_ROBOTID; defaults to player-id + 1")
    parser.add_argument("--team-number", type=int, default=12, help="MOS team number")
    attack_group = parser.add_mutually_exclusive_group()
    attack_group.add_argument("--attack-right", action="store_true", help="Force MOS attack_right true; this is the default")
    attack_group.add_argument("--attack-left", action="store_true", help="Force MOS attack_right false")
    parser.add_argument("--role-param", default="striker", help="MOS ~role parameter")
    parser.add_argument("--behavior-class", default="GCDynamic", help="MOS behavior class name")
    parser.add_argument("--motion-hub", choices=["sim", "legacy"], default="sim", help="Motion planner implementation; sim is default, legacy keeps the original MOS dplanner port")
    parser.add_argument("--mirror-blue", action="store_true", help="Legacy mode: mirror blue simulator coordinates by 180 degrees before passing them to MOS")
    parser.add_argument("--red-count", type=int, default=7, help="Number of red robots for parsing blue ids")
    parser.add_argument("--sim-team-stride", type=int, default=7, help="Simulator fixed robot-id stride between red and blue teams; MotrixSim default is 7")
    parser.add_argument("--rate-hz", type=float, default=50.0, help="Client loop rate; <=0 means lockstep max speed")
    parser.add_argument("--steps", type=int, default=None, help="Run a finite number of ZMQ steps")
    parser.add_argument("--timeout-ms", type=int, default=1000, help="ZMQ receive timeout")
    parser.add_argument("--debug-actions", action="store_true", help="Log gait, cmd_vel, kick, head command, and simulated curPlat every step")
    parser.add_argument("--debug-coordinates", action="store_true", help="Log sim-to-MOS coordinate mapping, MOS action target, planner phase, and cmd_vel every step")
    parser.add_argument("--diag-interval-sec", type=float, default=0.0, help="Periodically log this robot's sim/MOS coordinates, behavior output, planner output, and referee signal; <=0 disables")
    parser.add_argument("--quiet-mos-logs", action="store_true", help="Suppress noisy MOS dbehavior stdout/stderr and ros_shim logs; runner summary is still printed")
    parser.add_argument("--ball-visible", choices=["always", "never", "fov"], default="always", help="Perception ball visibility mode")
    parser.add_argument("--ball-dropout-prob", type=float, default=0.0, help="Per-frame ball dropout probability")
    parser.add_argument("--ball-fov-deg", type=float, default=120.0, help="Ball FOV width when --ball-visible=fov")
    parser.add_argument("--ball-max-distance-m", type=float, default=10.0, help="Ball max visible distance when --ball-visible=fov")
    parser.add_argument("--robot-pose-noise-std-cm", type=float, default=0.0, help="Gaussian pose x/y noise in cm")
    parser.add_argument("--robot-yaw-noise-std-deg", type=float, default=0.0, help="Gaussian robot yaw noise in deg")
    parser.add_argument("--ball-global-noise-std-cm", type=float, default=0.0, help="Gaussian global ball noise in cm")
    parser.add_argument("--ball-field-noise-std-cm", type=float, default=0.0, help="Gaussian relative ball noise in cm")
    parser.add_argument("--no-obstacles", action="store_true", help="Disable obstacle generation from other robots")
    parser.add_argument("--perception-seed", type=int, default=None, help="Random seed for perception noise/dropout")
    parser.add_argument("--gc-connected", choices=["sim", "true", "false"], default="sim", help="Override MOS GC connected flag; default follows simulator")
    parser.add_argument("--gc-state", default="sim", help="Override MOS GC state: sim, initial, ready, set, playing, finished, or an integer")
    parser.add_argument("--gc-secondary-state", default="sim", help="Override MOS GC secondary state: sim, normal, penaltyshoot, timeout, direct_freekick, indirect_freekick, penaltykick, corner_kick, goal_kick, throw_in, or an integer")
    parser.add_argument("--sim-yaw-deadband", type=float, default=0.0, help="Sim-only yaw command deadband; |wz| below this is sent to the simulator as 0")
    parser.add_argument("--sim-yaw-gain", type=float, default=1.0, help="Sim-only yaw command multiplier after deadband")
    parser.add_argument("--sim-yaw-max", type=float, default=None, help="Sim-only absolute yaw command clamp after gain; unset disables clamp")
    return parser


def config_from_args(args: argparse.Namespace, project_root: Path) -> RunnerConfig:
    attack_right = None
    if args.attack_right:
        attack_right = True
    elif args.attack_left:
        attack_right = False
    return RunnerConfig(
        project_root=project_root,
        color=args.color,
        player_id=args.player_id,
        robot_id=args.robot_id,
        team_number=args.team_number,
        attack_right=attack_right,
        role_param=args.role_param,
        behavior_class=args.behavior_class,
        motion_hub=args.motion_hub,
        mirror_blue=args.mirror_blue,
        red_count=args.red_count,
        sim_team_stride=args.sim_team_stride,
        ip=args.ip,
        port=args.port,
        rate_hz=args.rate_hz,
        steps=args.steps,
        timeout_ms=args.timeout_ms,
        debug_actions=args.debug_actions,
        debug_coordinates=args.debug_coordinates,
        diag_interval_sec=args.diag_interval_sec,
        quiet_mos_logs=args.quiet_mos_logs,
        ball_visible=args.ball_visible,
        ball_dropout_prob=args.ball_dropout_prob,
        ball_fov_deg=args.ball_fov_deg,
        ball_max_distance_m=args.ball_max_distance_m,
        robot_pose_noise_std_cm=args.robot_pose_noise_std_cm,
        robot_yaw_noise_std_deg=args.robot_yaw_noise_std_deg,
        ball_global_noise_std_cm=args.ball_global_noise_std_cm,
        ball_field_noise_std_cm=args.ball_field_noise_std_cm,
        obstacle_from_robots=not args.no_obstacles,
        perception_seed=args.perception_seed,
        gc_connected=None if args.gc_connected == "sim" else args.gc_connected == "true",
        gc_state=_parse_gc_state(args.gc_state),
        gc_secondary_state=_parse_gc_secondary_state(args.gc_secondary_state),
        sim_yaw_deadband=args.sim_yaw_deadband,
        sim_yaw_gain=args.sim_yaw_gain,
        sim_yaw_max=args.sim_yaw_max,
    )


def main(argv: Optional[list[str]] = None) -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    project_root = Path(__file__).resolve().parents[2]
    config = config_from_args(args, project_root)
    logging.getLogger(__name__).info(
        "Starting MOS adapter: color=%s player_id=%s sim_robot_id=%s mos_robot_id=%s attack_right=%s zmq=%s:%s",
        config.color,
        config.player_id,
        resolve_sim_robot_id(config.color, config.player_id, config.sim_team_stride),
        resolve_robot_id(config.player_id, config.robot_id),
        config.mos_attack_right,
        config.ip,
        config.port,
    )
    MosSimRunner(config).run()


if __name__ == "__main__":
    main()
