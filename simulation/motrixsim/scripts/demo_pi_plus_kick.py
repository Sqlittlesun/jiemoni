#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Simple Pi Plus kick demo (pikick.onnx over ZMQ).

Terminal 1 — start simulation (must be pi_plus + kickball policy present):
  cd simulation/motrixsim
  python -m app.runner --robot-type pi_plus --team-size 1 --port 5555

Terminal 2 — run this client:
  cd simulation/motrixsim
  python scripts/demo_pi_plus_kick.py --robot-id 0 --foot 1

foot: 0 = right kick, 1 = left kick (same as decider action.do_kick).
robot-id 0 is robot_rp0 (first red player) when team-size is 1.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

try:
    import zmq
except ImportError as e:
    print("Install pyzmq: pip install pyzmq", file=sys.stderr)
    raise SystemExit(1) from e

MUJOCO_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = MUJOCO_DIR.parent.parent
sys.path.insert(0, str(MUJOCO_DIR))

from app.runtime_config import PI_PLUS_KICK_MAX_STEPS  # noqa: E402
KICK_ONNX_CANDIDATES = [
    *sorted(REPO_ROOT.glob("pikick/*/exported/actor.onnx"), reverse=True),
    MUJOCO_DIR / "assets" / "policies" / "kickball" / "pikick.onnx",
]
KICK_ONNX = next((p for p in KICK_ONNX_CANDIDATES if p.is_file()), KICK_ONNX_CANDIDATES[-1])
# One ZMQ request == one policy step (control_decimation physics substeps). Clip is 240 steps @ 50 Hz.
DEFAULT_KICK_TICKS = int(PI_PLUS_KICK_MAX_STEPS) + 40


def send_step(
    sock: zmq.Socket,
    *,
    robot_id: int,
    cmd_vel: tuple[float, float, float],
    kick: dict | None,
) -> dict | None:
    req: dict = {
        "cmd": list(cmd_vel),
        "id": int(robot_id),
        "timestamp": time.time(),
        "source": "demo_pi_plus_kick",
    }
    if kick is not None:
        req["kick"] = kick
    sock.send_json(req)
    resp = sock.recv_json()
    if not resp or "state" not in resp:
        return None
    return resp


def main() -> int:
    parser = argparse.ArgumentParser(description="Pi Plus kick ZMQ demo client")
    parser.add_argument("--ip", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--robot-id", type=int, default=0, help="ZMQ robot id (0 = robot_rp0)")
    parser.add_argument("--foot", type=int, choices=[0, 1], default=0, help="0=right, 1=left")
    parser.add_argument("--warmup-ticks", type=int, default=80, help="Stand still before kick")
    parser.add_argument(
        "--kick-ticks",
        type=int,
        default=DEFAULT_KICK_TICKS,
        help="ZMQ policy steps after kick trigger (default: kick clip length + margin)",
    )
    parser.add_argument("--cooldown-ticks", type=int, default=40, help="Stand still after kick")
    parser.add_argument("--double-kick", action="store_true", help="Kick right then left with cooldown")
    parser.add_argument(
        "--rate-hz",
        type=float,
        default=50.0,
        help="Pace ZMQ requests to match sim control rate (50 Hz = one policy step per 20 ms)",
    )
    args = parser.parse_args()

    if not KICK_ONNX.is_file():
        print(f"[demo] Missing kick policy: {KICK_ONNX}", file=sys.stderr)
        print("Ensure actor.onnx is under repo pikick/*/exported/ or assets/policies/kickball/", file=sys.stderr)
        return 1

    addr = f"tcp://{args.ip}:{args.port}"
    ctx = zmq.Context()
    sock = ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.RCVTIMEO, 10_000)
    sock.setsockopt(zmq.SNDTIMEO, 10_000)
    try:
        sock.connect(addr)
    except zmq.ZMQError as e:
        print(f"[demo] Cannot connect to {addr}: {e}", file=sys.stderr)
        print("Start sim first: python -m app.runner --robot-type pi_plus --team-size 1", file=sys.stderr)
        return 1

    rid = int(args.robot_id)
    stand = (0.0, 0.0, 0.0)
    tick_period = (1.0 / float(args.rate_hz)) if float(args.rate_hz) > 0 else None
    print(f"[demo] Connected {addr}, robot_id={rid}, kick policy OK: {KICK_ONNX.name}")
    if tick_period is not None:
        print(f"[demo] ZMQ pacing: {args.rate_hz:.1f} Hz ({tick_period * 1000:.1f} ms/tick)")

    def pace_tick(tick_start: float) -> None:
        if tick_period is None:
            return
        elapsed = time.perf_counter() - tick_start
        sleep_s = tick_period - elapsed
        if sleep_s > 0:
            time.sleep(sleep_s)

    def warmup(label: str, n: int) -> bool:
        print(f"[demo] {label}: {n} ticks (stand)")
        for i in range(n):
            t0 = time.perf_counter()
            resp = send_step(sock, robot_id=rid, cmd_vel=stand, kick=None)
            if resp is None:
                print(f"[demo] No response at warmup tick {i}", file=sys.stderr)
                return False
            pace_tick(t0)
        return True

    def run_kick(foot: int, n_after: int) -> bool:
        foot_name = "left" if foot == 1 else "right"
        print(f"[demo] Trigger {foot_name} kick (foot={foot})")
        t0 = time.perf_counter()
        resp = send_step(sock, robot_id=rid, cmd_vel=stand, kick={"foot": foot, "death": 0})
        if resp is None:
            print("[demo] Kick trigger failed (no state in response)", file=sys.stderr)
            return False
        pace_tick(t0)
        print(f"[demo] Playing kick ~{n_after} ticks …")
        for i in range(n_after):
            t0 = time.perf_counter()
            resp = send_step(sock, robot_id=rid, cmd_vel=stand, kick=None)
            if resp is None:
                print(f"[demo] Lost sim at kick tick {i}", file=sys.stderr)
                return False
            pace_tick(t0)
        return True

    if not warmup("Warmup", args.warmup_ticks):
        sock.close()
        ctx.term()
        return 1

    if not run_kick(args.foot, args.kick_ticks):
        sock.close()
        ctx.term()
        return 1

    if args.double_kick:
        if not warmup("Cooldown", args.cooldown_ticks):
            sock.close()
            ctx.term()
            return 1
        other = 0 if args.foot == 1 else 1
        if not run_kick(other, args.kick_ticks):
            sock.close()
            ctx.term()
            return 1

    if not warmup("Finish", args.cooldown_ticks):
        sock.close()
        ctx.term()
        return 1

    print("[demo] Done. Check WebView / sim log for 'Pi Plus kick started'.")
    sock.close()
    ctx.term()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
