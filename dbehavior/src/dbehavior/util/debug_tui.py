import builtins
import io
import os
import sys
import time
import re
from collections import deque
from datetime import datetime

try:
    from rich.console import Console
    from rich.live import Live
    from rich.panel import Panel
    from rich.table import Table
except Exception:  # pragma: no cover - optional dependency at runtime
    Console = None
    Live = None
    Panel = None
    Table = None


class _TuiStream(io.TextIOBase):
    """A write-only stream that forwards text lines into DebugTUI."""

    def __init__(self, tui, channel):
        self._tui = tui
        self._channel = channel

    def writable(self):
        return True

    def write(self, s):
        if not s:
            return 0
        self._tui.push_text(s, channel=self._channel)
        return len(s)

    def flush(self):
        return


class DebugTUI:
    """
    Render behavior debug info in-place with Rich Live.

    Designed to be optional and low-intrusive:
    - when enabled, intercepts builtins.print into an in-memory event stream
    - optionally redirects sys.stdout/sys.stderr into the same stream
    - caller drives per-frame refresh through set_snapshot()/refresh()
    """

    def __init__(
        self,
        max_events=200,
        refresh_hz=10,
        redirect_stdio=False,
        alt_screen=True,
        route_rows=8,
        event_rows=20,
    ):
        self.enabled = False
        self.max_events = max(10, int(max_events))
        self.refresh_hz = max(1, int(refresh_hz))
        self.redirect_stdio = bool(redirect_stdio)
        self.alt_screen = bool(alt_screen)
        self.route_rows = max(3, int(route_rows))
        self.event_rows = max(5, int(event_rows))

        self._events = deque(maxlen=self.max_events)
        self._stream_buffers = {"stdout": "", "stderr": "", "print": "", "text": ""}
        self._snapshot = {
            "frame": 0,
            "robot_id": "",
            "role": "",
            "route": "",
            "parallel_routes": "",
            "state": "",
            "lower_board_lost": "",
            "kicker_id": "",
            "kicking": "",
            "ball_seen": "",
            "team_ball_seen": "",
            "see_obstacle": "",
            "obstacles": "",
            "ball": "",
            "robot": "",
            "target": "",
            "dest": "",
            "final_dest": "",
            "body_mode": "",
            "body_cmd": "",
            "allocation": {},
            "striker_locked": False,
            "online_teammates": "",
            "striker_order": "",
            "x_coord_order": "",
            # GC / Referee box raw state (from gamecontroller.cpp)
            "gc_state": "",
            "gc_stopped": "",
            "gc_secondaryState": "",
            "gc_kickoff": "",
            "gc_connected": "",
            # GC processed flags (computed in tick())
            "gc_state2Freeze": "",
            "gc_state2Ready": "",
            "gc_secondaryTime": "",
            "gc_penalised": "",
            # Which GCPlay guard matches (computed in main.py)
            "gc_guard": "",
            # Observation bar: particle filter stats
            "pf_num": 0,
            "pf_avg_w": 0.0,
            "pf_max_w": 0.0,
            "pf_eff_n": 0,
            # Observation bar: vision quality flags (use 0.0 for numeric defaults)
            "loc_ok": "",
            "ball_quality": 0.0,
            "field_quality": 0.0,
            "field_consistency": 0.0,
            "see_circle": "",
            "num_goalposts": 0,
            "num_lcorners": 0,
            "num_tintxns": 0,
            "num_xintxns": 0,
            "num_penalty": 0,
            # Landmark positions (formatted strings, blank=not detected)
            "goalpost_poses": "",
            "goal_center": "",
            "circle_pos": "",
            "penalty_poses": "",
        }
        self._recent_routes = deque(maxlen=400)  # [(ts, route), ...]
        self._last_route_signature = tuple()
        self._observe = {}  # group -> {key: (value, ts)}

        self._console = None
        self._live = None
        self._orig_print = None
        self._orig_stdout = None
        self._orig_stderr = None
        self._stdout_stream = None
        self._stderr_stream = None
        self._last_refresh_ts = 0.0

    @staticmethod
    def _now():
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    @staticmethod
    def _strip_ansi(s):
        return re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", s)

    def _clip(self, text, max_len):
        if text is None:
            return ""
        s = self._strip_ansi(str(text)).replace("\r", " ")
        if len(s) <= max_len:
            return s
        if max_len <= 1:
            return s[:max_len]
        return s[: max_len - 1] + "…"

    @staticmethod
    def _fmt_float(val, prec=2):
        """Safely format a value as float with *prec* decimal places.
        Returns ``"-"`` if the value cannot be converted."""
        try:
            return "{:.{}f}".format(float(val), prec)
        except (ValueError, TypeError):
            return "-"

    def is_available(self):
        return Console is not None and Live is not None and Table is not None

    def start(self):
        if self.enabled:
            return True
        if not self.is_available():
            return False
        if not sys.stdout.isatty():
            # Remote shell without TTY cannot do stable in-place refresh.
            return False

        self._console = Console()
        self._live = Live(
            self._render(),
            console=self._console,
            refresh_per_second=self.refresh_hz,
            auto_refresh=False,
            transient=False,
            screen=self.alt_screen,
        )
        self._live.start()
        self._install_print_hook()
        if self.redirect_stdio:
            self._install_stdio_redirect()
        self.enabled = True
        self.push_event("INFO", "DebugTUI enabled (Rich Live)")
        self.refresh(force=True)
        return True

    def stop(self):
        if not self.enabled:
            return
        self.push_event("INFO", "DebugTUI stopping")
        self.refresh(force=True)
        self._restore_print_hook()
        self._restore_stdio()
        if self._live is not None:
            self._live.stop()
        self.enabled = False

    def _install_print_hook(self):
        if self._orig_print is not None:
            return
        self._orig_print = builtins.print

        def _print_proxy(*args, **kwargs):
            sep = kwargs.get("sep", " ")
            end = kwargs.get("end", "\n")
            file = kwargs.get("file")
            flush = kwargs.get("flush", False)

            text = sep.join(str(a) for a in args) + end
            if file is None or file in (sys.stdout, sys.stderr):
                self.push_text(text, channel="print")
            else:
                # preserve expected behavior for explicit files
                self._orig_print(*args, **kwargs)
                return
            if flush:
                self.refresh(force=True)

        builtins.print = _print_proxy

    def _restore_print_hook(self):
        if self._orig_print is not None:
            builtins.print = self._orig_print
            self._orig_print = None

    def _install_stdio_redirect(self):
        if self._orig_stdout is not None:
            return
        self._orig_stdout = sys.stdout
        self._orig_stderr = sys.stderr
        self._stdout_stream = _TuiStream(self, channel="stdout")
        self._stderr_stream = _TuiStream(self, channel="stderr")
        sys.stdout = self._stdout_stream
        sys.stderr = self._stderr_stream

    def _restore_stdio(self):
        if self._orig_stdout is not None:
            sys.stdout = self._orig_stdout
            self._orig_stdout = None
        if self._orig_stderr is not None:
            sys.stderr = self._orig_stderr
            self._orig_stderr = None
        self._stdout_stream = None
        self._stderr_stream = None

    def push_event(self, level, message):
        line = "{} [{}] {}".format(self._now(), level, self._clip(message, 220))
        self._events.append(line)

    def push_text(self, text, channel="text"):
        if not text:
            return
        if channel not in self._stream_buffers:
            self._stream_buffers[channel] = ""
        buf = self._stream_buffers[channel] + text
        parts = buf.split("\n")
        self._stream_buffers[channel] = parts[-1]
        for raw in parts[:-1]:
            line = raw.rstrip("\r")
            if not line.strip():
                continue
            clipped = self._clip(line, 220)
            self._events.append("{} [{}] {}".format(self._now(), channel, clipped))

    def record_route(self, route):
        route = route or ""
        self._snapshot["route"] = route

    def _append_route_batch(self, routes):
        # keep order, remove duplicates
        filtered = [str(r) for r in routes if r]
        filtered = list(dict.fromkeys(filtered))
        self._snapshot["parallel_routes"] = " | ".join(filtered[:4])
        signature = tuple(filtered)
        if signature == self._last_route_signature:
            return
        self._last_route_signature = signature
        ts = self._now()
        for r in filtered:
            self._recent_routes.append((ts, r))

    def record_routes(self, routes):
        if not isinstance(routes, (list, tuple)):
            return
        self._append_route_batch(routes)

    def observe(self, key, value, group="custom"):
        group = str(group)
        key = str(key)
        ts = self._now()
        if group not in self._observe:
            self._observe[group] = {}
        self._observe[group][key] = (str(value), ts)

    def observe_many(self, items, group="custom"):
        if not isinstance(items, dict):
            return
        for k, v in items.items():
            self.observe(k, v, group=group)

    def set_snapshot(self, **kwargs):
        for key, value in kwargs.items():
            if key in self._snapshot:
                self._snapshot[key] = value

    def _build_obs_bar(self):
        """Build the observation bar: metrics (top) + landmark summary (bottom)."""
        # ── Top: lightweight metrics ─────────────────────────────
        stat_tbl = Table(expand=True, show_lines=False)
        stat_tbl.add_column("Metric", style="cyan", no_wrap=True, width=12)
        stat_tbl.add_column("Value", style="white", no_wrap=True, width=10)

        s = self._snapshot
        stat_tbl.add_row("Particles", str(s.get("pf_num", "-")))
        stat_tbl.add_row("AvgWeight", self._fmt_float(s.get("pf_avg_w", 0)))
        stat_tbl.add_row("MaxWeight", self._fmt_float(s.get("pf_max_w", 0)))
        stat_tbl.add_row("loc_ok", str(s.get("loc_ok", "-")))
        stat_tbl.add_row("field_qual", self._fmt_float(s.get("field_quality", 0)))
        stat_tbl.add_row("ball_qual", self._fmt_float(s.get("ball_quality", 0)))

        # ── Bottom: landmark summary (counts + positions) ────────
        lm_tbl = Table(expand=True, show_lines=False)
        lm_tbl.add_column("Feature", style="cyan", no_wrap=True, width=10)
        lm_tbl.add_column("Detail (cm)", style="white", no_wrap=True, width=26)

        # corner types: counts only
        lm_tbl.add_row("L-Corner", str(s.get("num_lcorners", 0)))
        lm_tbl.add_row("T-Intxn", str(s.get("num_tintxns", 0)))
        lm_tbl.add_row("X-Intxn", str(s.get("num_xintxns", 0)))
        # GoalPost / Penalty: robot-relative coordinates
        gps = s.get("goalpost_poses", "")
        lm_tbl.add_row("GoalPost", "rel: " + gps if gps else "−")
        # Goal / Circle: global absolute coordinates
        gc = s.get("goal_center", "")
        lm_tbl.add_row("Goal", "abs: " + gc if gc else "−")
        pp = s.get("penalty_poses", "")
        lm_tbl.add_row("Penalty", "rel: " + pp if pp else "−")
        cp = s.get("circle_pos", "")
        lm_tbl.add_row("Circle", "abs: " + cp if cp else "−")

        inner = Table.grid(expand=True)
        inner.add_row(stat_tbl)
        inner.add_row(lm_tbl)
        return Panel(inner, title="ObsBar", border_style="blue")

    def _render(self):
        width = self._console.width if self._console is not None else 120
        value_w = max(32, width - 20)
        route_w = max(24, width - 14)
        evt_w = max(30, width - 10)

        main = Table(title="dbehavior Debug TUI", expand=True, show_lines=False)
        # main.add_column("Field", style="cyan", no_wrap=True, overflow="ellipsis")
        # main.add_column("Value", style="white", no_wrap=True, overflow="ellipsis")
        main.add_row("Frame", str(self._snapshot["frame"]))
        main.add_row("RobotId", str(self._snapshot["robot_id"]))
        main.add_row("DynamicRole", self._clip(self._snapshot["role"], value_w))

        # ── GC / Referee box ──────────────────────────────────────
        # Raw GC state (from referee box UDP packet → gamecontroller.cpp → WSH mapped)
        gc_raw = ("state={}  stopped={}  secondaryState={}  "
                  "kickoff={}  connected={}").format(
            self._snapshot.get("gc_state", "?"),
            self._snapshot.get("gc_stopped", "?"),
            self._snapshot.get("gc_secondaryState", "?"),
            self._snapshot.get("gc_kickoff", "?"),
            self._snapshot.get("gc_connected", "?"),
        )
        # Computed flags (gamecontroller.cpp tick())
        gc_calc = ("state2Freeze={}  state2Ready={}  "
                   "secondaryTime={}  penalised={}").format(
            self._snapshot.get("gc_state2Freeze", "?"),
            self._snapshot.get("gc_state2Ready", "?"),
            self._snapshot.get("gc_secondaryTime", "?"),
            self._snapshot.get("gc_penalised", "?"),
        )
        # Which GCPlay guard matches (computed in main.py)
        gc_guard = self._snapshot.get("gc_guard", "")
        main.add_row("GC-Raw", gc_raw)
        main.add_row("GC-Calc", gc_calc)
        if gc_guard:
            main.add_row("GC-Guard", gc_guard)
        # ───────────────────────────────────────────────────────────
        # main.add_row("TeamState", str(self._snapshot["state"]))
        # main.add_row("LowerBoardLost", str(self._snapshot["lower_board_lost"]))
        # main.add_row("KickerId", str(self._snapshot["kicker_id"]))
        # main.add_row("Kicking", str(self._snapshot["kicking"]))
        main.add_row("BallSeen", str(self._snapshot["ball_seen"]))
        main.add_row("TeamBallSeen", str(self._snapshot["team_ball_seen"]))
        main.add_row("ObstacleSeen", str(self._snapshot["see_obstacle"]))
        main.add_row("Obstacles", self._clip(self._snapshot["obstacles"], value_w))
        main.add_row("BallGlobal", self._clip(self._snapshot["ball"], value_w))
        main.add_row("RobotPose", self._clip(self._snapshot["robot"], value_w))
        main.add_row("AttackTarget", self._clip(self._snapshot["target"], value_w))
        main.add_row("Dest", self._clip(self._snapshot["dest"], value_w))
        main.add_row("FinalDest", self._clip(self._snapshot["final_dest"], value_w))
        main.add_row("BodyMode", self._clip(self._snapshot["body_mode"], value_w))
        main.add_row("BodyCmd", self._clip(self._snapshot["body_cmd"], value_w))

        main.add_row("Online", self._clip(self._snapshot.get("online_teammates", ""), value_w))
        main.add_row("StrikerPri", self._clip(self._snapshot.get("striker_order", ""), value_w))
        main.add_row("XCoordOrd", self._clip(self._snapshot.get("x_coord_order", ""), value_w))

        # 全队角色分配（来自 allocator 的 last_allocation）
        alloc = self._snapshot.get("allocation", {})
        if alloc:
            name_map = {1: "Str", 2: "Def", 3: "Shd", 4: "Gol", 5: "Oth"}
            locked = self._snapshot.get("striker_locked", False)
            parts = []
            for rid in sorted(alloc.keys()):
                rname = name_map.get(alloc[rid], "?")
                lock_mark = " L" if (locked and alloc[rid] == 1) else ""
                parts.append("R{}:{}{}".format(rid, rname, lock_mark))
            main.add_row("Allocation", " ".join(parts))

        route_tbl = Table(title="Recent Route Changes", expand=True, show_lines=False)
        route_tbl.add_column("Time", style="green", no_wrap=True, overflow="ellipsis", width=12)
        route_tbl.add_column("Route", style="magenta", no_wrap=True, overflow="ellipsis")
        recent_routes = list(self._recent_routes)[-self.route_rows :]
        pad = self.route_rows - len(recent_routes)
        for _ in range(pad):
            route_tbl.add_row("-", "-")
        last_ts = None
        for ts, rr in reversed(recent_routes):
            tcell = ts if ts != last_ts else ""
            route_tbl.add_row(tcell, self._clip(rr, route_w))
            last_ts = ts

        obs_tbl = Table(title="Custom Observe", expand=True, show_lines=False)
        obs_tbl.add_column("Group", style="cyan", no_wrap=True, overflow="ellipsis", width=12)
        obs_tbl.add_column("Key", style="white", no_wrap=True, overflow="ellipsis", width=18)
        obs_tbl.add_column("Value", style="yellow", no_wrap=True, overflow="ellipsis")
        rows_added = 0
        for group, kv in self._observe.items():
            for k, (v, _ts) in kv.items():
                obs_tbl.add_row(self._clip(group, 12), self._clip(k, 18), self._clip(v, 48))
                rows_added += 1
                if rows_added >= 8:
                    break
            if rows_added >= 8:
                break
        if rows_added == 0:
            obs_tbl.add_row("-", "-", "-")

        evt = Table(title="Recent Events", expand=True, show_lines=False)
        evt.add_column("Line", style="yellow", no_wrap=True, overflow="ellipsis")
        recent = list(self._events)[-self.event_rows :]
        pad = self.event_rows - len(recent)
        for _ in range(pad):
            evt.add_row("-")
        for line in recent:
            evt.add_row(self._clip(line, evt_w))

        top = Table.grid(expand=True)
        top.add_column(ratio=3)
        top.add_column(ratio=2)
        top.add_row(main, self._build_obs_bar())

        root = Table.grid(expand=True)
        root.add_row(top)
        root.add_row(route_tbl)
        root.add_row(obs_tbl)
        root.add_row(evt)
        return root

    def refresh(self, force=False):
        if not self.enabled or self._live is None:
            return
        now = time.time()
        if not force and (now - self._last_refresh_ts) < (1.0 / float(self.refresh_hz)):
            return
        self._last_refresh_ts = now
        self._live.update(self._render(), refresh=True)


_GLOBAL_TUI = None


def get_global_tui():
    return _GLOBAL_TUI


def set_global_tui(tui):
    global _GLOBAL_TUI
    _GLOBAL_TUI = tui


def setup_from_env():
    """
    Enable TUI by environment variables:
      DBEHAVIOR_TUI=1
      DBEHAVIOR_TUI_REDIRECT_STDIO=0/1
      DBEHAVIOR_TUI_MAX_EVENTS=200
      DBEHAVIOR_TUI_REFRESH_HZ=10
    """
    global _GLOBAL_TUI
    enable = os.environ.get("DBEHAVIOR_TUI", "0").lower() in ("1", "true", "yes", "on")
    if not enable:
        return None

    max_events = int(os.environ.get("DBEHAVIOR_TUI_MAX_EVENTS", "200"))
    refresh_hz = int(os.environ.get("DBEHAVIOR_TUI_REFRESH_HZ", "10"))
    redirect_stdio = os.environ.get("DBEHAVIOR_TUI_REDIRECT_STDIO", "0").lower() in (
        "1",
        "true",
        "yes",
        "on",
    )
    tui = DebugTUI(
        max_events=max_events, refresh_hz=refresh_hz, redirect_stdio=redirect_stdio
    )
    if not tui.start():
        return None
    _GLOBAL_TUI = tui
    return tui
