from __future__ import annotations

import contextlib
import io
import logging
from pathlib import Path
import sys
import types

from mos_adapter.compat.messages import ActionCommand, BodyCommand, HeadCommand, PlannerInfo
from mos_adapter.planner.motion_hub import PlannerOutput
from mos_adapter.runtime import sim_runner as sim_runner_module
from mos_adapter.runtime.sim_runner import (
    MosSimRunner,
    RunnerConfig,
    SimZmqClient,
    build_arg_parser,
    config_from_args,
    resolve_robot_id,
    resolve_sim_robot_id,
)
from mos_adapter.sim.state_adapter import AdapterConfig, StateAdapter
from mos_adapter.tests.checkpoint_0_2 import fake_state


class FakeRuntime:
    def __init__(self) -> None:
        self.seen_planner_info = []
        self.seen_cur_plat = []

    def step(self, frame):
        self.seen_planner_info.append(frame.planner)
        self.seen_cur_plat.append(frame.motion.curPlat)
        return ActionCommand(
            bodyCmd=BodyCommand(x=100.0, y=0.0, t=0.0, gait_type=BodyCommand.WALK_POS),
            headCmd=HeadCommand(pitch=10.0, yaw=20.0, pitchSpeed=0.7, yawSpeed=0.8),
        )


class FakePlanner:
    def __init__(self) -> None:
        self.seen_action = None

    def step(self, vision, action):
        self.seen_action = action
        return PlannerOutput(
            cmd_vel=(0.1, -0.2, 0.3),
            joy=None,
            planner_info=PlannerInfo(striker_role_locked=True, dribble_phase=4),
            kick=True,
            head_cmd=action.headCmd,
            gait_type=action.bodyCmd.gait_type,
            dribble_phase=4,
        )


class NoisyRuntime(FakeRuntime):
    def step(self, frame):
        print("runtime-noise")
        return super().step(frame)


class NoisyInitRuntime(FakeRuntime):
    def __init__(self, *_args, **_kwargs) -> None:
        print("runtime-init-noise")
        super().__init__()


class FakeClient:
    def __init__(self) -> None:
        self.requests = []
        self.closed = False

    def request(self, payload):
        self.requests.append(payload)
        return {"state": fake_state()}

    def close(self) -> None:
        self.closed = True


class FakeAgain(Exception):
    pass


class FakeZmqSocket:
    RCVTIMEO = 1
    LINGER = 2

    def __init__(self, response):
        self.response = response
        self.closed = False
        self.sent = []
        self.connected = None

    def setsockopt(self, _option, _value):
        return None

    def connect(self, address):
        self.connected = address

    def send_json(self, payload):
        self.sent.append(payload)

    def recv_json(self):
        if self.response == "timeout":
            raise FakeAgain()
        return self.response

    def close(self):
        self.closed = True


class FakeZmqContext:
    def __init__(self):
        self.sockets = []
        self.responses = ["timeout", {"state": fake_state()}]
        self.terminated = False

    def socket(self, _socket_type):
        socket = FakeZmqSocket(self.responses.pop(0))
        self.sockets.append(socket)
        return socket

    def term(self):
        self.terminated = True


class FakeZmqModule(types.SimpleNamespace):
    REQ = 1
    RCVTIMEO = FakeZmqSocket.RCVTIMEO
    LINGER = FakeZmqSocket.LINGER
    error = types.SimpleNamespace(Again=FakeAgain)

    def __init__(self):
        self.context = FakeZmqContext()
        super().__init__(
            REQ=self.REQ,
            RCVTIMEO=self.RCVTIMEO,
            LINGER=self.LINGER,
            error=self.error,
            Context=lambda: self.context,
        )


def run() -> None:
    old_zmq = sys.modules.get("zmq")
    fake_zmq = FakeZmqModule()
    sys.modules["zmq"] = fake_zmq
    try:
        zmq_client = SimZmqClient("127.0.0.1", 5555, timeout_ms=10)
        first_socket = zmq_client.socket
        assert zmq_client.request({"cmd": [0.0, 0.0, 0.0]}) is None
        assert first_socket.closed is True
        assert zmq_client.socket is not first_socket
        assert zmq_client.request({"cmd": [0.0, 0.0, 0.0]})["state"]["ball"]["x"] == 0.5
        assert len(fake_zmq.context.sockets) == 2
        zmq_client.close()
        assert fake_zmq.context.terminated is True
    finally:
        if old_zmq is None:
            sys.modules.pop("zmq", None)
        else:
            sys.modules["zmq"] = old_zmq

    parser = build_arg_parser()
    args = parser.parse_args(["--player-id", "2"])
    assert args.player_id == 2
    assert args.robot_id is None
    quiet_args = parser.parse_args(["--quiet-mos-logs"])
    assert quiet_args.quiet_mos_logs is True
    assert resolve_robot_id(player_id=2, robot_id=None) == 3
    assert resolve_robot_id(player_id=2, robot_id=6) == 6
    assert resolve_sim_robot_id(color="red", player_id=0, team_stride=7) == 0
    assert resolve_sim_robot_id(color="blue", player_id=0, team_stride=7) == 7
    assert resolve_sim_robot_id(color="blue", player_id=2, team_stride=7) == 9
    assert resolve_sim_robot_id(color="blue", player_id=0, team_stride=14) == 14
    project_root = Path(__file__).resolve().parents[2]
    assert config_from_args(parser.parse_args(["--color", "red"]), project_root).mos_attack_right is True
    assert config_from_args(parser.parse_args(["--color", "blue"]), project_root).mos_attack_right is True
    assert config_from_args(parser.parse_args(["--color", "blue", "--attack-right"]), project_root).mos_attack_right is True
    assert config_from_args(parser.parse_args(["--color", "red", "--attack-left"]), project_root).mos_attack_right is False
    assert config_from_args(parser.parse_args(["--color", "blue", "--attack-left"]), project_root).mos_attack_right is False
    assert config_from_args(parser.parse_args(["--color", "blue", "--mirror-blue"]), project_root).mirror_blue is True
    assert config_from_args(parser.parse_args(["--diag-interval-sec", "0.5"]), project_root).diag_interval_sec == 0.5
    assert config_from_args(parser.parse_args(["--red-count", "3"]), project_root).sim_team_stride == 7
    assert config_from_args(parser.parse_args(["--sim-team-stride", "14"]), project_root).sim_team_stride == 14

    runtime = FakeRuntime()
    planner = FakePlanner()
    runner = MosSimRunner(
        RunnerConfig(
            project_root=Path(__file__).resolve().parents[2],
            color="red",
            player_id=2,
            robot_id=None,
            team_number=12,
        ),
        runtime=runtime,
        planner=planner,
        state_adapter=StateAdapter(AdapterConfig(color="red", player_id=2, team_number=12)),
    )

    result = runner.step_state(fake_state())
    assert runner.mos_robot_id == 3
    assert runner.stats.steps == 1
    assert runner.stats.gait_counts[BodyCommand.WALK_POS] == 1
    assert runner.stats.first_nonzero_cmd_step == 1
    assert runtime.seen_planner_info[0].dribble_phase == 0
    assert planner.seen_action.headCmd.yaw == 20.0
    assert result.payload["id"] == 2
    assert result.payload["sim_robot_id"] == 2
    assert result.payload["cmd"] == [0.1, -0.2, 0.3]
    assert result.payload["kick"] == 1
    assert result.payload["head_cmd"]["pitch"] == 10.0
    assert result.payload["head_cmd"]["yaw"] == 20.0
    assert runner.planner_info.dribble_phase == 4

    second = runner.step_state(fake_state())
    assert runner.stats.steps == 2
    assert runner.stats.nonzero_cmd_steps == 2
    assert runtime.seen_cur_plat[0].pitch == 0.0
    assert runtime.seen_cur_plat[0].yaw == 0.0
    assert runtime.seen_cur_plat[1].pitch == 10.0
    assert runtime.seen_cur_plat[1].yaw == 20.0
    assert second.payload["cmd"] == [0.1, -0.2, 0.3]

    diag_stream = io.StringIO()
    diag_handler = logging.StreamHandler(diag_stream)
    diag_logger = logging.getLogger(sim_runner_module.__name__)
    old_level = diag_logger.level
    diag_logger.addHandler(diag_handler)
    diag_logger.setLevel(logging.INFO)
    try:
        diag_runner = MosSimRunner(
            RunnerConfig(
                project_root=Path(__file__).resolve().parents[2],
                color="red",
                player_id=0,
                robot_id=1,
                team_number=12,
                diag_interval_sec=999.0,
            ),
            runtime=FakeRuntime(),
            planner=FakePlanner(),
            state_adapter=StateAdapter(AdapterConfig(color="red", player_id=0, team_number=12)),
        )
        diag_runner.step_state(fake_state())
        diag_runner.step_state(fake_state())
    finally:
        diag_logger.setLevel(old_level)
        diag_logger.removeHandler(diag_handler)
    diag_output = diag_stream.getvalue()
    assert diag_output.count("diag color=red player=0 robot=1") == 1
    assert "gc=(connected=True state=3 secondary=0 kickoff=True" in diag_output
    assert "mos robot=(-100.0,0.0,0.0deg)" in diag_output
    assert "ball_field=(150.0,-20.0)" in diag_output

    quiet_runner = MosSimRunner(
        RunnerConfig(
            project_root=Path(__file__).resolve().parents[2],
            color="red",
            player_id=0,
            robot_id=1,
            team_number=12,
            quiet_mos_logs=True,
        ),
        runtime=NoisyRuntime(),
        planner=FakePlanner(),
        state_adapter=StateAdapter(AdapterConfig(color="red", player_id=0, team_number=12)),
    )
    stdout = io.StringIO()
    with contextlib.redirect_stdout(stdout):
        quiet_runner.step_state(fake_state())
    assert "runtime-noise" not in stdout.getvalue()

    original_runtime_cls = sim_runner_module.DBehaviorRuntime
    sim_runner_module.DBehaviorRuntime = NoisyInitRuntime
    try:
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            init_quiet_runner = MosSimRunner(
                RunnerConfig(
                    project_root=Path(__file__).resolve().parents[2],
                    color="red",
                    player_id=0,
                    robot_id=1,
                    team_number=12,
                    quiet_mos_logs=True,
                ),
                planner=FakePlanner(),
                state_adapter=StateAdapter(AdapterConfig(color="red", player_id=0, team_number=12)),
            )
        assert isinstance(init_quiet_runner.runtime, NoisyInitRuntime)
        assert "runtime-init-noise" not in stdout.getvalue()
    finally:
        sim_runner_module.DBehaviorRuntime = original_runtime_cls

    loop_client = FakeClient()
    loop_runner = MosSimRunner(
        RunnerConfig(
            project_root=Path(__file__).resolve().parents[2],
            color="red",
            player_id=1,
            robot_id=5,
            team_number=12,
            steps=2,
            rate_hz=0.0,
        ),
        runtime=FakeRuntime(),
        planner=FakePlanner(),
        state_adapter=StateAdapter(AdapterConfig(color="red", player_id=1, team_number=12)),
    )
    loop_runner.run(client=loop_client)
    assert len(loop_client.requests) == 2
    assert loop_client.requests[0]["cmd"] == [0.0, 0.0, 0.0]
    assert loop_client.requests[0]["id"] == 1
    assert loop_client.requests[0]["sim_robot_id"] == 1
    assert loop_client.requests[0]["mos_robot_id"] == 5
    assert loop_client.requests[1]["cmd"] == [0.1, -0.2, 0.3]
    assert loop_client.requests[1]["kick"] == 1
    assert loop_client.closed is False

    blue_loop_client = FakeClient()
    blue_loop_runner = MosSimRunner(
        RunnerConfig(
            project_root=Path(__file__).resolve().parents[2],
            color="blue",
            player_id=0,
            robot_id=1,
            team_number=32,
            steps=1,
            rate_hz=0.0,
        ),
        runtime=FakeRuntime(),
        planner=FakePlanner(),
        state_adapter=StateAdapter(AdapterConfig(color="blue", player_id=0, robot_id=1, team_number=32)),
    )
    blue_loop_runner.run(client=blue_loop_client)
    assert blue_loop_client.requests[0]["id"] == 7
    assert blue_loop_client.requests[0]["sim_robot_id"] == 7
    assert blue_loop_client.requests[0]["mos_robot_id"] == 1


if __name__ == "__main__":
    run()
    print("checkpoint_sim_runner passed")
