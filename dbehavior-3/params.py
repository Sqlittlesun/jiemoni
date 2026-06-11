# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
YAML-based configuration loader that replaces rospy.get_param.

Loads the four dbehavior YAML files (constant, debug, move, role) and exposes
the same attribute-based interface as the original ``Parameter`` class.

Usage::

    from dbehavior.params import load_config

    cfg = load_config(config_dir="/path/to/config")
    params = Parameter(cfg, robot_id=1)
    print(params.attack_right, params.walk_speed, params.role)
"""

from __future__ import annotations

from numbers import Number
from pathlib import Path
from typing import Any, Optional

import yaml


# ──────────────────────────────────────────────────────────────
# VecPos — lightweight clone of dbehavior.util.VecPos to avoid
# circular import during config loading.
# ──────────────────────────────────────────────────────────────

class VecPos:
    """2D/3D position with mirror helpers."""
    __slots__ = ("x", "y", "z")

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    @classmethod
    def from_list(cls, lst) -> VecPos:
        if len(lst) == 2:
            return cls(lst[0], lst[1], 0.0)
        return cls(lst[0], lst[1], lst[2])

    @classmethod
    def from_vector3(cls, vec) -> VecPos:
        """Construct from a 3-tuple or object with .x .y .z."""
        if isinstance(vec, (tuple, list)):
            return cls(float(vec[0]), float(vec[1]), float(vec[2]) if len(vec) >= 3 else 0.0)
        return cls(float(getattr(vec, "x", 0)), float(getattr(vec, "y", 0)),
                   float(getattr(vec, "z", 0)))

    def copy(self) -> VecPos:
        return VecPos(self.x, self.y, self.z)

    def mirror(self) -> VecPos:
        """Mirror X (for switching attack direction)."""
        return VecPos(-self.x, self.y, self.z)

    def mirror_by_y_axis(self) -> VecPos:
        """Mirror Y (legacy)."""
        return VecPos(self.x, -self.y, self.z)

    def to_vector3(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)

    def __repr__(self):
        return f"VecPos({self.x:.2f}, {self.y:.2f}, {self.z:.2f})"

    def __add__(self, other):
        if isinstance(other, VecPos):
            return VecPos(self.x + other.x, self.y + other.y, self.z + other.z)
        return NotImplemented

    def __sub__(self, other):
        if isinstance(other, VecPos):
            return VecPos(self.x - other.x, self.y - other.y, self.z - other.z)
        return NotImplemented

    def __mul__(self, scalar):
        return VecPos(self.x * scalar, self.y * scalar, self.z * scalar)

    __rmul__ = __mul__

    def __truediv__(self, scalar):
        return VecPos(self.x / scalar, self.y / scalar, self.z / scalar)


# ──────────────────────────────────────────────────────────────
# Config loader
# ──────────────────────────────────────────────────────────────

def _deep_merge(base: dict, override: dict) -> dict:
    for k, v in override.items():
        if isinstance(v, dict) and k in base and isinstance(base[k], dict):
            base[k] = _deep_merge(base[k], v)
        else:
            base[k] = v
    return base


def load_config(config_dir: str | Path) -> dict:
    """Load and merge the four dbehavior YAML files.

    Returns a flat-ish dict with dotted keys, e.g. ``cfg["dbehavior.robot.num_player"]``.
    We also store nested subtrees so path-based lookups work.
    """
    config_dir = Path(config_dir)
    merged: dict = {}

    for name in ("constant.yml", "debug.yml", "move.yml", "role.yml"):
        path = config_dir / name
        if not path.exists():
            print(f"[params] WARNING: config file not found: {path}")
            continue
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        merged = _deep_merge(merged, data)

    return merged


# ──────────────────────────────────────────────────────────────
# Parameter — rospy.get_param replacement
# ──────────────────────────────────────────────────────────────

class Parameter:
    """All parameters from YAML config (replaces ROS param server)."""

    ROLE_NAME_ENUM_MAP: dict[str, int] = {
        "striker": 1,          # BehaviorInfo.ROLE_STRIKER
        "shadow_striker": 3,   # BehaviorInfo.ROLE_SHADOW_STRIKER
        "defender": 2,         # BehaviorInfo.ROLE_DEFENDER
        "goalkeeper": 4,       # BehaviorInfo.ROLE_GOALIE
        "others": 5,           # BehaviorInfo.ROLE_OTHER
    }

    def __init__(self, config: Optional[dict] = None, robot_id: int = 1,
                 role: Optional[str] = None, attack_right: Optional[bool] = None,
                 team_number: Optional[int] = None, simulation: bool = True,
                 use_dribble: Optional[bool] = None):
        if config is None:
            config = {}  # minimal empty config for module-level Parameter() calls
        self._cfg = config
        self._robot_id = int(robot_id)
        # These override any YAML values (mimicking ROS env vars / launch params)
        self._override_role = role
        self._override_attack_right = attack_right
        self._override_team_number = team_number
        self._override_simulation = simulation
        self._override_use_dribble = use_dribble
        self.update()

    # ── helpers ────────────────────────────────────────────

    def _p(self, path: str, default: Any = None) -> Any:
        """Get a value from the merged config by dotted path, e.g.
        ``_p("dbehavior.robot.num_player")``."""
        keys = path.split(".")
        node: Any = self._cfg
        for k in keys:
            if isinstance(node, dict):
                node = node.get(k)
            else:
                return default
        return node if node is not None else default

    def _get_param(self, name: str, path: str) -> None:
        """Set ``self.<name>`` from config path, with noisy fallback."""
        val = self._p(path)
        if val is not None:
            setattr(self, name, val)
        else:
            # Silently skip null/missing params — overrides or defaults handle them.
            pass

    def _get_vecpos(self, path: str) -> Optional[VecPos]:
        val = self._p(path)
        if val is None:
            return None
        if isinstance(val, (list, tuple)) and len(val) in (2, 3):
            return VecPos.from_list(val)
        print(f"[params] WARNING: cannot convert {path}={val!r} to VecPos")
        return None

    @staticmethod
    def coerce_number(value: Any, default: float = 0.0) -> float:
        if isinstance(value, Number):
            return float(value)
        if isinstance(value, str):
            text = value.strip()
            try:
                return float(text)
            except ValueError:
                try:
                    return float(eval(text, {"__builtins__": {}}, {}))
                except Exception:
                    return float(default)
        return float(default)

    @staticmethod
    def normalize_role_name(role_name: str) -> str:
        role = str(role_name).lower()
        role = role.replace("gc", "").replace("fake", "").replace("test", "")
        if role in ("striker", "defender", "shadow_striker", "goalkeeper"):
            return role
        return "others"

    @staticmethod
    def role_enum_to_name(role_enum: int) -> str:
        mapping = {1: "striker", 2: "defender", 3: "shadow_striker",
                   4: "goalkeeper", 5: "others"}
        return mapping.get(role_enum, "others")

    @staticmethod
    def role_name_to_enum(role_name: str) -> int:
        return Parameter.ROLE_NAME_ENUM_MAP.get(
            role_name.strip().lower(), 5)  # ROLE_OTHER

    @staticmethod
    def default_reset_mode_for_role(role_name: str) -> str:
        if role_name in ("shadow_striker", "defender"):
            return "touch_line"
        return "point"

    # ── Public API (mirrors original Parameter interface) ────

    def get_role_param(self, role_name: str, key: str, default: Any = None) -> Any:
        return self._get_role_param(role_name, key, default)

    def get_role_vecpos(self, role_name: str, key: str,
                        default: Optional[VecPos] = None) -> VecPos:
        return self._get_role_vecpos(role_name, key, default)

    def get_startup_vecpos(self, robot_id: int, key: str,
                           fallback_role: Optional[str] = None) -> VecPos:
        return self._get_startup_vecpos(robot_id, key, fallback_role)

    def get_startup_param(self, robot_id: int, key: str, default: Any = None) -> Any:
        return self._get_startup_param(robot_id, key, default)

    def get_vecpos(self, name: str, path: str) -> None:
        vec = self._get_vecpos(path)
        if vec is not None:
            setattr(self, name, vec)

    def get_vecpos_value(self, path: str) -> Optional[VecPos]:
        return self._get_vecpos(path)

    def get_param(self, name: str, path: str, bak_path: Optional[str] = None) -> None:
        self._get_param(name, path)

    # ── main update (mirrors original Parameter.update) ──────

    def update(self) -> None:
        rid = self._robot_id

        # global parameters
        self._get_param("robot_id", f"global.robot_id")
        if not hasattr(self, "robot_id") or self.robot_id is None:
            self.robot_id = rid
        self._get_param("attack_right", "global.attack_right")
        if self._override_attack_right is not None:
            self.attack_right = self._override_attack_right
        self._get_param("use_dribble", "global.use_dribble")
        if self._override_use_dribble is not None:
            self.use_dribble = self._override_use_dribble
        self._get_param("simulation", "global.simulation")
        self.simulation = self._override_simulation
        self._get_param("team_number", "global.team_number")
        if self._override_team_number is not None:
            self.team_number = self._override_team_number

        # role
        self._get_param("role", "global.role")
        if self._override_role is not None:
            self.role = self._override_role
        if not hasattr(self, "role") or self.role is None:
            self.role = "GCStriker"
        self.static_role = self.role
        self.pos_role = self.normalize_role_name(self.role)

        # debug
        self._get_param("print_routes", "dbehavior.debug.print_routes")
        self._get_param("print_status", "dbehavior.debug.print_status")
        self._get_param("debug_tui", "dbehavior.debug.tui")
        self._get_param("debug_tui_refresh_hz", "dbehavior.debug.tui_refresh_hz")
        self._get_param("debug_tui_max_events", "dbehavior.debug.tui_max_events")
        self._get_param("debug_tui_redirect_stdio", "dbehavior.debug.tui_redirect_stdio")
        self._get_param("debug_tui_alt_screen", "dbehavior.debug.tui_alt_screen")
        self._get_param("debug_tui_route_rows", "dbehavior.debug.tui_route_rows")
        self._get_param("debug_tui_event_rows", "dbehavior.debug.tui_event_rows")
        self._get_param("debug_tui_mode", "dbehavior.debug.tui_mode")
        self._get_param("debug_tui_ipc_host", "dbehavior.debug.tui_ipc_host")
        self._get_param("debug_tui_ipc_port", "dbehavior.debug.tui_ipc_port")

        # defaults for debug params when not in config
        for attr, default in (
            ("print_routes", False), ("print_status", False), ("debug_tui", False),
            ("debug_tui_refresh_hz", 10), ("debug_tui_max_events", 500),
            ("debug_tui_redirect_stdio", False), ("debug_tui_alt_screen", True),
            ("debug_tui_route_rows", 8), ("debug_tui_event_rows", 20),
            ("debug_tui_mode", "local"), ("debug_tui_ipc_host", "127.0.0.1"),
            ("debug_tui_ipc_port", 9090),
        ):
            if not hasattr(self, attr) or getattr(self, attr) is None:
                setattr(self, attr, default)

        # motion — in simulation, skip LowerBoardReconnected delay
        if self.simulation:
            setattr(self, "motion_init_time", 0.0)
        else:
            setattr(self, "motion_init_time", 3.0)

        # robot
        self._get_param("num_player", "dbehavior.robot.num_player")
        self._get_param("max_pitch", "dbehavior.robot.max_pitch")
        self._get_param("min_pitch", "dbehavior.robot.min_pitch")
        self._get_param("max_yaw", "dbehavior.robot.max_yaw")
        self._get_param("walk_speed", "dbehavior.robot.walk_speed")
        self._get_param("turn_speed", "dbehavior.robot.turn_speed")
        if not hasattr(self, "num_player") or self.num_player is None:
            self.num_player = 6
        self.walk_speed = self.coerce_number(getattr(self, "walk_speed", 1.0), 1.0)
        self.turn_speed = self.coerce_number(getattr(self, "turn_speed", 1.0), 1.0)

        # dynamic role params (read from YAML before _DEFAULTS fallback)
        self._get_param("dynamic_role_striker_strategy",
                        "dbehavior.dynamic_role.striker_strategy")
        self._get_param("dynamic_role_ball_close_dist",
                        "dbehavior.dynamic_role.ball_close_dist")
        self._get_param("dynamic_role_face_ball_tolerance",
                        "dbehavior.dynamic_role.face_ball_tolerance")
        self._get_param("dynamic_role_face_goal_tolerance",
                        "dbehavior.dynamic_role.face_goal_tolerance")
        self._get_param("dynamic_role_fixed_id_map",
                        "dbehavior.dynamic_role.fixed_id_map")

        # ── apply defaults for ALL params that might be missing ──
        _DEFAULTS = {
            # robot
            "num_player": 6, "max_pitch": 70, "min_pitch": -15,
            "max_yaw": 75, "min_yaw": -75,
            # geometry (cm)
            "field_length": 900, "field_width": 600,
            "goal_depth": 60, "goal_width": 260, "goal_height": 180,
            "goal_area_length": 20, "goal_area_width": 300,
            "penalty_mark_distance": 150, "center_circle_diameter": 150,
            "border_strip_width": 70, "line_width": 5,
            # landmark
            "landmark_search_types": ["goal", "circle"],
            "landmark_search_pitch": 10, "landmark_wait_duration": 1.0,
            "landmark_stare_duration": 5.0,
            # team
            "teaminfo_outdated": 0.5, "ball_share_enabled": True,
            "pace": False,
            # role init
            "use_role_init_pos": False, "use_goal_relocalize": True,
            # dynamic role
            "dynamic_role_striker_strategy": "fixed-id",
            "dynamic_role_ball_close_dist": 60,
            "dynamic_role_face_ball_tolerance": 20,
            "dynamic_role_face_goal_tolerance": 10,
            "dynamic_role_fixed_id_map": {"1": "striker", "2": "shadow_striker",
                                          "3": "defender", "4": "goalkeeper"},
            # move
            "walk_dest_region": 20, "walk_dest_re_angle": 15,
            "face_ball_thresh": 20, "gaze_ball_thresh": 1,
            "nearby_switching_distance": 30, "faraway_switching_distance": 40,
        }
        for attr, default in _DEFAULTS.items():
            if not hasattr(self, attr) or getattr(self, attr) is None:
                setattr(self, attr, default)

        self.whole_width = self.field_length + self.border_strip_width * 2
        self.whole_height = self.field_width + self.border_strip_width * 2

        # role-based vecpos lookups
        self.start_pos = self._get_startup_vecpos(rid, "start_pos")
        self.startup_init_pos = self._get_startup_vecpos(rid, "init_pos")
        self.startup_reset_mode = self._get_startup_param(
            rid, "reset_mode", self.default_reset_mode_for_role(self.pos_role))

        # legacy role-based fields
        self.init_pos = self._get_role_vecpos(self.pos_role, "init_pos")
        self.patrol_pos_a = self._get_role_vecpos(self.pos_role, "patrol_pos_a")
        self.patrol_pos_b = self._get_role_vecpos(self.pos_role, "patrol_pos_b")
        self.team_radius = self._get_role_param(self.pos_role, "team_radius")

        if self.pos_role in ("striker", "shadow_striker"):
            self.kickoff_pos = self._get_role_vecpos(self.pos_role, "kickoff_pos")
        elif self.pos_role == "defender":
            self.defend_radius = self._get_role_param(self.pos_role, "defend_radius")

    # ── role / startup helpers ─────────────────────────────

    def _get_startup_vecpos(self, robot_id: int, key: str,
                            fallback_role: Optional[str] = None) -> VecPos:
        path = f"dbehavior.startup.robot_{robot_id}.{key}"
        vec = self._get_vecpos(path)
        if vec is not None:
            return vec
        if fallback_role is None:
            fallback_role = self.pos_role
        print(f"[params] WARNING: {key} not found at {path}, fallback to role {fallback_role!r}")
        fb = self._get_role_vecpos(fallback_role, key)
        return fb if fb is not None else VecPos()

    def _get_startup_param(self, robot_id: int, key: str, default: Any = None) -> Any:
        path = f"dbehavior.startup.robot_{robot_id}.{key}"
        val = self._p(path)
        if val is not None:
            return val
        print(f"[params] WARNING: {key} not found at {path}, using default {default!r}")
        return default

    def _get_role_param(self, role_name: str, key: str,
                        default: Any = None) -> Any:
        role_name = self.normalize_role_name(role_name)
        val = self._p(f"dbehavior.role.{role_name}.{key}")
        if val is not None:
            return val
        return default

    def _get_role_vecpos(self, role_name: str, key: str,
                         default: Optional[VecPos] = None) -> VecPos:
        role_name = self.normalize_role_name(role_name)
        vec = self._get_vecpos(f"dbehavior.role.{role_name}.{key}")
        if vec is not None:
            return vec
        if default is not None:
            return default.copy() if hasattr(default, "copy") else default
        return VecPos()
