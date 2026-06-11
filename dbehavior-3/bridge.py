# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Data injection bridge: ZMQ sim state dict → MOS message types.

Converts the simulation state (meters, radians) into dbehavior/dplanner
consumable messages (centimeters, degrees).

Reference: ``decider/interfaces/vision.py`` ``update_from_sim_state``.
"""

from __future__ import annotations

import math
import time
from typing import Optional

from dbehavior.messages import (
    Vector3, VisionInfo, MotionInfo, GCInfo, TeamInfo, BehaviorInfo,
    HeadCommand, FieldFeature,
)

# ──────────────────────────────────────────────────────────────
# Robot naming conventions (matching multi_robot_sim.py)
# ──────────────────────────────────────────────────────────────

MAX_ROBOTS_PER_TEAM = 10  # safe upper bound; sim uses 0-9 red, 10-19 blue


def _robot_name(team_color: str, robot_id: int) -> str:
    prefix = "rp" if team_color == "red" else "bp"
    return f"robot_{prefix}{robot_id}"


# ──────────────────────────────────────────────────────────────
# Bridge class
# ──────────────────────────────────────────────────────────────

class SimDataBridge:
    """Extracts MOS-format perception data from a ZMQ sim state dict.

    Coordinates are scaled from the **simulation** field size to the
    **dbehavior** field size (900×600 cm by default, per constant.yml).
    This ensures role positions (init_pos, patrol_pos, etc.) stored in
    dbehavior configs are interpreted in the same reference frame as the
    robot/ball positions coming from the sim.
    """

    # Default dbehavior field size (matches dbehavior/config/constant.yml)
    DBEHAVIOR_FIELD_LENGTH_CM = 900.0
    DBEHAVIOR_FIELD_WIDTH_CM = 600.0

    def __init__(self,
                 field_length_m: float = 14.0,
                 field_width_m: float = 9.0,
                 dbehavior_field_length_cm: float = 900.0,
                 dbehavior_field_width_cm: float = 600.0,
                 ):
        self._field_length_m = float(field_length_m)
        self._field_width_m = float(field_width_m)
        # Scale factors: sim m → sim cm → dbehavior cm
        #   dbehavior_cm = sim_m * 100 * (db_field / sim_field_cm)
        self._scale_x = float(dbehavior_field_length_cm) / (float(field_length_m) * 100.0)
        self._scale_y = float(dbehavior_field_width_cm) / (float(field_width_m) * 100.0)
        self._scale_xy = (self._scale_x + self._scale_y) / 2.0  # for distances

    # ── VisionInfo ──────────────────────────────────────────

    def extract_vision_info(self,
                            state: dict,
                            robot_id: int,
                            team_color: str = "red",
                            ) -> VisionInfo:
        """Build VisionInfo from sim state for a specific robot.

        All position outputs are in **cm**.  Yaw is in **degrees**.
        """
        robots = state.get("robots", [])
        ball = state.get("ball", {})

        # Find own robot
        own_name = _robot_name(team_color, robot_id)
        own_data = None
        for r in robots:
            if r.get("name") == own_name:
                own_data = r
                break
        # Fallback: filter by team color, use index
        if own_data is None:
            team_robots = [r for r in robots if r.get("team") == team_color]
            if robot_id < len(team_robots):
                own_data = team_robots[robot_id]
        if own_data is None and robots:
            own_data = robots[0]

        if own_data is None:
            return VisionInfo()

        # Robot pose: m → cm, rad → deg
        rx_m = float(own_data.get("x", 0.0))
        ry_m = float(own_data.get("y", 0.0))
        rtheta_rad = float(own_data.get("theta", 0.0))

        # Blue team mirroring (same logic as decider vision.py:218-223)
        if team_color == "blue":
            rx_m = -rx_m
            ry_m = -ry_m
            rtheta_rad = rtheta_rad + math.pi

        # Convert sim m → dbehavior cm (with field-size scaling)
        rx_cm = rx_m * 100.0 * self._scale_x
        ry_cm = ry_m * 100.0 * self._scale_y
        ryaw_deg = math.degrees(rtheta_rad) % 360.0
        if ryaw_deg > 180.0:
            ryaw_deg -= 360.0

        # Ball: sim m → dbehavior cm (with field-size scaling)
        bx_cm = float(ball.get("x", 0.0)) * 100.0 * self._scale_x
        by_cm = float(ball.get("y", 0.0)) * 100.0 * self._scale_y
        bz_cm = float(ball.get("z", 0.075)) * 100.0

        if team_color == "blue":
            bx_cm = -bx_cm
            by_cm = -by_cm

        # Ball in robot-local frame (X-forward, Y-left)
        dx_global = bx_cm - rx_cm
        dy_global = by_cm - ry_cm
        yaw_rad = rtheta_rad
        cos_yaw = math.cos(yaw_rad)
        sin_yaw = math.sin(yaw_rad)
        bf_x = dx_global * cos_yaw + dy_global * sin_yaw     # forward
        bf_y = -dx_global * sin_yaw + dy_global * cos_yaw    # left

        # Obstacles: other robots in robot-local frame (cm)
        obstacles_field: list[Vector3] = []
        for other in robots:
            if other is own_data:
                continue
            ox_m = float(other.get("x", 0.0))
            oy_m = float(other.get("y", 0.0))
            if team_color == "blue":
                ox_m = -ox_m
                oy_m = -oy_m
            ox_cm = ox_m * 100.0 * self._scale_x
            oy_cm = oy_m * 100.0 * self._scale_y
            ddx = ox_cm - rx_cm
            ddy = oy_cm - ry_cm
            ol_x = ddx * cos_yaw + ddy * sin_yaw
            ol_y = -ddx * sin_yaw + ddy * cos_yaw
            obstacles_field.append(Vector3(ol_x, ol_y, 30.0))

        # Goal visibility: compute from field geometry
        half_len = self._field_length_m * 50.0  # cm
        half_wid = self._field_width_m * 50.0
        see_goal = abs(rx_cm - (-half_len)) < 100.0 or abs(rx_cm - half_len) < 100.0
        see_circle = math.hypot(rx_cm, ry_cm) < 80.0  # near center

        # Landmark features (simulated)
        features: list[FieldFeature] = []
        # Goal posts at both ends
        for gx in (-half_len, half_len):
            for gy in (-130.0, 130.0):  # half goal width ≈ 130cm
                fx = gx - rx_cm
                fy = gy - ry_cm
                fl_x = fx * cos_yaw + fy * sin_yaw
                fl_y = -fx * sin_yaw + fy * cos_yaw
                features.append(FieldFeature(feature=FieldFeature.GOAL_POST,
                                             x=fl_x, y=fl_y))

        # Circle center
        circle_fx = 0.0 - rx_cm
        circle_fy = 0.0 - ry_cm
        cf_x = circle_fx * cos_yaw + circle_fy * sin_yaw
        cf_y = -circle_fx * sin_yaw + circle_fy * cos_yaw

        return VisionInfo(
            see_field=True,
            see_line=False,
            see_circle=see_circle,
            see_goal=see_goal,
            see_ball=True,       # sim has perfect ball detection
            see_obstacle=len(obstacles_field) > 0,
            loc_ok=True,
            correct_yaw=True,
            ball_quality=1.0,
            field_quality=1.0,
            field_consistency=1.0,
            robot_pos=Vector3(rx_cm, ry_cm, ryaw_deg),
            ball_field=Vector3(bf_x, bf_y, bz_cm),
            ball_global=Vector3(bx_cm, by_cm, bz_cm),
            ball_velocity=Vector3(0.0, 0.0, 0.0),
            circle_field=Vector3(cf_x, cf_y, 0.0),
            circle_global=Vector3(0.0, 0.0, 0.0),
            goal_field=Vector3(0.0, 0.0, 0.0),
            goal_global=Vector3(0.0, 0.0, 0.0),
            obstacles_field=obstacles_field,
            obstacles_global=[],
            features_field=features,
        )

    # ── MotionInfo ──────────────────────────────────────────

    def extract_motion_info(self, state: dict, robot_id: int) -> MotionInfo:
        """MotionInfo stub — sim robots are always stable and connected."""
        return MotionInfo(
            stable=True,
            lower_board_connected=True,
            status=MotionInfo.STANDBY,
        )

    # ── GCInfo ──────────────────────────────────────────────

    # Rate-limit for debug logging
    _gc_log_last_at: float = 0.0

    @staticmethod
    def _resolve_state(raw_state) -> int:
        """Resolve GC state from either int or string form.

        The sim referee sends ``state`` as an **int** (0-4).
        Legacy test fixtures sometimes use the string form.
        """
        if isinstance(raw_state, int):
            _INT_TO_STATE = {
                0: GCInfo.STATE_INITIAL,
                1: GCInfo.STATE_READY,
                2: GCInfo.STATE_SET,
                3: GCInfo.STATE_PLAYING,
                4: GCInfo.STATE_FINISHED,
            }
            return _INT_TO_STATE.get(raw_state, GCInfo.STATE_PLAYING)

        _STR_TO_STATE = {
            "STATE_INITIAL": GCInfo.STATE_INITIAL,
            "STATE_READY": GCInfo.STATE_READY,
            "STATE_SET": GCInfo.STATE_SET,
            "STATE_PLAYING": GCInfo.STATE_PLAYING,
            "STATE_FINISHED": GCInfo.STATE_FINISHED,
        }
        return _STR_TO_STATE.get(str(raw_state), GCInfo.STATE_PLAYING)

    @staticmethod
    def _resolve_secondary_state(set_play_name: str) -> int:
        _MAP = {
            "SET_PLAY_NONE": GCInfo.STATE2_NORMAL,
            "SET_PLAY_PENALTY_KICK": GCInfo.STATE2_PENALTYKICK,
            "SET_PLAY_CORNER_KICK": GCInfo.STATE2_CORNER_KICK,
            "SET_PLAY_GOAL_KICK": GCInfo.STATE2_GOAL_KICK,
            "SET_PLAY_THROW_IN": GCInfo.STATE2_THROW_IN,
            "SET_PLAY_DIRECT_FREEKICK": GCInfo.STATE2_DIRECT_FREEKICK,
            "SET_PLAY_INDIRECT_FREEKICK": GCInfo.STATE2_INDIRECT_FREEKICK,
        }
        return _MAP.get(str(set_play_name), GCInfo.STATE2_NORMAL)

    _GC_STATE_NAME = {
        GCInfo.STATE_INITIAL: "INITIAL",
        GCInfo.STATE_READY: "READY",
        GCInfo.STATE_SET: "SET",
        GCInfo.STATE_PLAYING: "PLAYING",
        GCInfo.STATE_FINISHED: "FINISHED",
    }

    def extract_gc_info(self,
                        state: dict,
                        robot_id: int,
                        team_color: str = "red",
                        ) -> GCInfo:
        """Map sim referee game_state_dict → GCInfo.

        The sim referee (soccer_referee.py) sends::

            {
              "state": <int>,           # 0=INITIAL .. 4=FINISHED
              "state_name": "...",
              "set_play": <int>,
              "set_play_name": "...",
              "kicking_team": <int>,
              "secondary_time": <int>,
              "teams": [
                {"team_number": 12, "score": 0, "field_player_colour": 1,
                 "players": [{"penalty": 0, "secs_till_unpenalized": 0}, ...]},
                {"team_number": 32, "score": 0, "field_player_colour": 0,
                 "players": [...]},
              ],
            }

        The old code only accepted string-form ``state`` and tried to read
        ``penalty`` / ``kickoff`` / ``our_score`` from the top-level dict
        where they don't exist — all of those were silently returning
        defaults (0 / False / 0:0).
        """
        gc = state.get("gamecontroller", {}) or {}
        if not gc:
            # No referee running → assume PLAYING
            return GCInfo(
                connected=True,
                state=GCInfo.STATE_PLAYING,
            )

        # ── Primary state ──────────────────────────────────
        # Accept both int (sim) and str (legacy tests).
        gc_state = self._resolve_state(gc.get("state", gc.get("state_name", "STATE_PLAYING")))

        # ── Secondary state ─────────────────────────────────
        set_play_name = str(gc.get("set_play_name", "SET_PLAY_NONE"))
        secondary_state = self._resolve_secondary_state(set_play_name)

        # ── Teams: find "our" team by jersey colour ─────────
        teams = gc.get("teams", [])
        if not isinstance(teams, list):
            teams = []
        want_colour = 1 if team_color == "red" else 0  # TEAM_RED=1, TEAM_BLUE=0
        our_team_data: dict | None = None
        enemy_team_data: dict | None = None
        for t in teams:
            if not isinstance(t, dict):
                continue
            if int(t.get("field_player_colour", -999)) == want_colour:
                our_team_data = t
            else:
                enemy_team_data = t
        # Fallback by order
        if our_team_data is None and len(teams) >= 1:
            our_team_data = teams[0]
            enemy_team_data = teams[1] if len(teams) >= 2 else None

        # ── Penalty (per-player, indexed by robot_id) ───────
        penalised = False
        if isinstance(our_team_data, dict):
            players = our_team_data.get("players", [])
            if isinstance(players, list) and robot_id < len(players):
                p = players[robot_id]
                if isinstance(p, dict):
                    penalised = int(p.get("penalty", 0)) != 0

        # ── Scores ──────────────────────────────────────────
        our_score = 0
        enemy_score = 0
        if isinstance(our_team_data, dict):
            our_score = int(our_team_data.get("score", 0))
        if isinstance(enemy_team_data, dict):
            enemy_score = int(enemy_team_data.get("score", 0))

        # ── Kickoff derivation ──────────────────────────────
        our_team_number = -1
        if isinstance(our_team_data, dict):
            our_team_number = int(our_team_data.get("team_number", -1))
        kickoff = (
            set_play_name == "SET_PLAY_KICK_OFF"
            and int(gc.get("kicking_team", -999)) == our_team_number
        )

        # ── secondary_time ──────────────────────────────────
        secondary_time = int(gc.get("secondary_time", 0))

        # ── Set-play ownership booleans ─────────────────────
        kicking_team = int(gc.get("kicking_team", -1))
        is_our_kick = (kicking_team == our_team_number and
                       our_team_number != -1 and
                       set_play_name != "SET_PLAY_NONE" and
                       set_play_name != "SET_PLAY_KICK_OFF")
        is_enemy_kick = (kicking_team != our_team_number and
                         kicking_team != -1 and
                         set_play_name != "SET_PLAY_NONE" and
                         set_play_name != "SET_PLAY_KICK_OFF")

        _SP_TO_OUR = {
            "SET_PLAY_GOAL_KICK": "ourGoalKick",
            "SET_PLAY_CORNER_KICK": "ourCornerKick",
            "SET_PLAY_THROW_IN": "ourThrowIn",
            "SET_PLAY_DIRECT_FREEKICK": "ourDirectFreeKick",
            "SET_PLAY_INDIRECT_FREEKICK": "ourIndirectFreeKick",
            "SET_PLAY_PENALTY_KICK": "ourPenaltyKick",
        }
        _SP_TO_ENEMY = {k: v.replace("our", "enemy") for k, v in _SP_TO_OUR.items()}

        our_kw = {v: False for v in _SP_TO_OUR.values()}
        enemy_kw = {v: False for v in _SP_TO_ENEMY.values()}
        if is_our_kick and set_play_name in _SP_TO_OUR:
            our_kw[_SP_TO_OUR[set_play_name]] = True
        if is_enemy_kick and set_play_name in _SP_TO_ENEMY:
            enemy_kw[_SP_TO_ENEMY[set_play_name]] = True

        result = GCInfo(
            connected=True,
            state=gc_state,
            secondaryState=secondary_state,
            secondaryTime=secondary_time,
            kickoff=kickoff,
            penalised=penalised,
            ourScore=our_score,
            enemyScore=enemy_score,
            **our_kw,
            **enemy_kw,
        )

        # ── Debug logging (periodic, ~every 2 s) ────────────
        now = time.time()
        if now - self._gc_log_last_at >= 5.0:
            self._gc_log_last_at = now
            state_name = self._GC_STATE_NAME.get(gc_state, f"?{gc_state}")
            sec_name = "NORMAL" if secondary_state == GCInfo.STATE2_NORMAL else set_play_name
            _log = __import__("logging").getLogger("dbehavior.bridge")
            _log.info(
                "[GC bridge] raw_state=%s(%s) raw_set_play=%s teams=%d → "
                "state=%s(%d) sec=%s(%d) penal=%s kickoff=%s score=%d:%d secTime=%d",
                type(gc.get("state")).__name__,
                gc.get("state"),
                set_play_name,
                len(teams),
                state_name, gc_state,
                sec_name, secondary_state,
                penalised, kickoff,
                our_score, enemy_score,
                secondary_time,
            )

        return result

    # ── TeamInfo ────────────────────────────────────────────

    def extract_team_info(self,
                          state: dict,
                          own_id: int,
                          team_color: str = "red",
                          ) -> list[TeamInfo]:
        """Build TeamInfo for all OTHER active robots in the sim.

        Each TeamInfo uses MOS-format coordinates (cm, deg).
        Player numbers are assigned sequentially within the team (1-indexed).
        """
        robots = state.get("robots", [])
        ball = state.get("ball", {})
        bx_cm = float(ball.get("x", 0.0)) * 100.0 * self._scale_x
        by_cm = float(ball.get("y", 0.0)) * 100.0 * self._scale_y
        if team_color == "blue":
            bx_cm = -bx_cm
            by_cm = -by_cm

        team_infos: list[TeamInfo] = []
        own_name = _robot_name(team_color, own_id)

        # Assign player numbers sequentially within same-team robots
        same_team = [r for r in robots if r.get("team") == team_color]
        team_index = 0

        for r in robots:
            name = r.get("name", "")
            if name == own_name:
                team_index += 1
                continue

            # Only include teammates (same team color)
            if r.get("team") != team_color:
                continue

            team_index += 1
            player_number = team_index  # 1-indexed

            # Clamp to valid range (dbehavior expects 1..6)
            if player_number < 1 or player_number > 6:
                continue

            rx_m = float(r.get("x", 0.0))
            ry_m = float(r.get("y", 0.0))
            rtheta_rad = float(r.get("theta", 0.0))
            if team_color == "blue":
                rx_m = -rx_m
                ry_m = -ry_m
                rtheta_rad += math.pi

            rx_cm = rx_m * 100.0 * self._scale_x
            ry_cm = ry_m * 100.0 * self._scale_y
            ryaw_deg = math.degrees(rtheta_rad) % 360.0
            if ryaw_deg > 180.0:
                ryaw_deg -= 360.0

            # Ball in this teammate's local frame
            dx = bx_cm - rx_cm
            dy = by_cm - ry_cm
            cy = math.cos(rtheta_rad)
            sy = math.sin(rtheta_rad)
            bf_x = dx * cy + dy * sy
            bf_y = -dx * sy + dy * cy

            ti = TeamInfo(
                recv_timestamp=time.time(),
                player_number=player_number,
                team_number=0,
                role=BehaviorInfo.ROLE_OTHER,     # will be updated by dbehavior
                attack_right=True,
                robot_pos=Vector3(rx_cm, ry_cm, ryaw_deg),
                ball_field=Vector3(bf_x, bf_y, 0.0),
                ball_global=Vector3(bx_cm, by_cm, 0.0),
                see_ball=True,
                state=TeamInfo.PLAYING,
            )
            team_infos.append(ti)

        return team_infos

    # ── Convenience: extract all at once ────────────────────

    def extract_all(self,
                    state: dict,
                    robot_id: int,
                    team_color: str = "red",
                    ) -> tuple[VisionInfo, MotionInfo, GCInfo, list[TeamInfo]]:
        """One call to get all perception data for a robot."""
        vi = self.extract_vision_info(state, robot_id, team_color)
        mi = self.extract_motion_info(state, robot_id)
        gc = self.extract_gc_info(state, robot_id, team_color)
        ti = self.extract_team_info(state, robot_id, team_color)
        return vi, mi, gc, ti
