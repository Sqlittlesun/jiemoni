#!/usr/bin/env python3
import argparse
import os
import signal
import sys
from collections import deque

# Avoid importing dbehavior.util package __init__ (it pulls in dmsgs deps).
UTIL_DIR = os.path.join(os.path.dirname(__file__), "dbehavior", "util")
if UTIL_DIR not in sys.path:
    sys.path.insert(0, UTIL_DIR)

from debug_ipc import DebugBusReceiver
from debug_tui import DebugTUI


def main():
    parser = argparse.ArgumentParser(description="Standalone TUI viewer for dbehavior debug IPC")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=16661)
    parser.add_argument("--refresh-hz", type=int, default=8)
    parser.add_argument("--max-events", type=int, default=300)
    parser.add_argument("--route-rows", type=int, default=10)
    parser.add_argument("--event-rows", type=int, default=8)
    parser.add_argument("--no-alt-screen", action="store_true")
    args = parser.parse_args()

    tui = DebugTUI(
        max_events=args.max_events,
        refresh_hz=args.refresh_hz,
        redirect_stdio=False,
        alt_screen=not args.no_alt_screen,
        route_rows=args.route_rows,
        event_rows=args.event_rows,
    )
    if not tui.start():
        print("Failed to start TUI viewer (requires TTY + rich).")
        return 1

    receiver = DebugBusReceiver(host=args.host, port=args.port, timeout=0.15)
    running = True
    last_snapshot = {}
    queue = deque(maxlen=1000)

    def _stop(_sig, _frm):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while running:
            msg = receiver.recv()
            if msg is not None:
                queue.append(msg)

            while queue:
                item = queue.popleft()
                t = item.get("type")
                if t == "snapshot":
                    data = item.get("data", {})
                    last_snapshot.update(data)
                elif t == "route":
                    tui.record_route(item.get("route", ""))
                elif t == "routes":
                    tui.record_routes(item.get("routes", []))
                elif t == "event":
                    ts = item.get("ts", "")
                    lvl = item.get("level", "INFO")
                    text = item.get("message", "")
                    tui.push_event(lvl, "{} {}".format(ts, text))
                elif t == "observe":
                    tui.observe(
                        key=item.get("key", ""),
                        value=item.get("value", ""),
                        group=item.get("group", "custom"),
                    )
                elif t == "observe_many":
                    tui.observe_many(
                        items=item.get("items", {}),
                        group=item.get("group", "custom"),
                    )
                elif t == "text":
                    ts = item.get("ts", "")
                    ch = item.get("channel", "text")
                    line = item.get("line", "")
                    tui.push_event(ch, "{} {}".format(ts, line))

            if last_snapshot:
                tui.set_snapshot(**last_snapshot)
            tui.refresh()
    finally:
        receiver.close()
        tui.stop()

    return 0


if __name__ == "__main__":
    sys.exit(main())
