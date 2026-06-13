#!/usr/bin/env python3
"""
Test harness for StrikerActionAdvisor.

Reads test cases from a YAML file, runs each through the advisor,
reports pass/fail, and optionally generates matplotlib visualisations.

Usage::

    python test_advisor.py                          # run all tests
    python test_advisor.py --cases test_cases.yaml  # custom cases file
    python test_advisor.py --visualize              # also save PNG plots
    python test_advisor.py --output-dir out/        # custom output dir
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import yaml

# Allow running from the project root without installing
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from kick_strategy import KickStrategyInput, KickStrategyOutput, PlayerInfo, Vec2
from striker_action_advisor import StrikerActionAdvisor


# ====================================================================
# Data structures
# ====================================================================

@dataclass
class TestCase:
    name: str
    inp: KickStrategyInput
    expected: Dict[str, Any]


# ====================================================================
# YAML loading
# ====================================================================

def _vec2(lst: List[float]) -> Vec2:
    return Vec2(float(lst[0]), float(lst[1]))


def _player(d: Dict[str, Any]) -> PlayerInfo:
    return PlayerInfo(
        pos=_vec2(d["pos"]),
        sigma=float(d.get("sigma", 0.0)),
        id=int(d.get("id", -1)),
    )


def load_test_cases(path: str) -> List[TestCase]:
    """Load test cases from a YAML file."""
    with open(path, "r") as fh:
        raw = yaml.safe_load(fh)

    cases: List[TestCase] = []
    default_goal = (Vec2(450, 65), Vec2(450, -65))
    default_own_goal = (Vec2(-450, 65), Vec2(-450, -65))

    for entry in raw["test_cases"]:
        w = entry["world"]
        exp = entry.get("expected", {})

        # goal posts
        if "goal_posts" in w:
            gp_raw = w["goal_posts"]
            goal_posts = (_vec2(gp_raw["left_post"]), _vec2(gp_raw["right_post"]))
        else:
            goal_posts = default_goal

        if "own_goal_posts" in w:
            ogp_raw = w["own_goal_posts"]
            own_goal_posts = (_vec2(ogp_raw["left_post"]), _vec2(ogp_raw["right_post"]))
        else:
            own_goal_posts = default_own_goal

        inp = KickStrategyInput(
            robot_heading=float(w.get("robot_heading", 0.0)),
            ball_pos=_vec2(w["ball_pos"]),
            robot_pos=_vec2(w.get("robot_pos", w["ball_pos"])),
            opponents=[_player(p) for p in w.get("opponents", [])],
            teammates=[_player(p) for p in w.get("teammates", [])],
            goal_posts=goal_posts,
            own_goal_posts=own_goal_posts,
            attack_right=bool(w.get("attack_right", True)),
            mode=str(w.get("mode", "NORMAL")),
        )
        cases.append(TestCase(name=entry["name"], inp=inp, expected=exp))

    return cases


# ====================================================================
# Test runner
# ====================================================================

@dataclass
class TestResult:
    case: TestCase
    output: KickStrategyOutput
    passed: bool
    detail: str = ""


def run_tests(cases: List[TestCase], advisor: StrikerActionAdvisor) -> List[TestResult]:
    """Run all test cases and return results."""
    results: List[TestResult] = []
    for case in cases:
        out = advisor.evaluate(case.inp)
        passed = True
        detail = ""

        exp_action = case.expected.get("action")
        if exp_action is not None and out.action_type != exp_action:
            passed = False
            detail = f"expected action={exp_action}, got {out.action_type}"

        results.append(TestResult(case=case, output=out,
                                   passed=passed, detail=detail))
    return results


def print_results(results: List[TestResult]) -> int:
    """Print test results.  Return number of failures."""
    n_ok = 0
    n_fail = 0
    for r in results:
        status = "OK" if r.passed else "FAIL"
        tag = f"[{status}]"
        line = f"{tag:7s} {r.case.name:40s} → {r.output.action_type:15s}"
        if r.detail:
            line += f"  ({r.detail})"
        print(line)
        if r.passed:
            n_ok += 1
        else:
            n_fail += 1

    print(f"\n{n_ok} passed, {n_fail} failed, {len(results)} total")
    return n_fail


# ====================================================================
# Visualisation
# ====================================================================

def visualise(
    case: TestCase,
    output: KickStrategyOutput,
    advisor: StrikerActionAdvisor,
    save_path: str,
) -> None:
    """Generate a 2-panel figure: (left) field heatmap, (right) polar score plot."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("  [skip viz] matplotlib not available")
        return

    inp = case.inp
    B = inp.ball_pos
    cfg = advisor.cfg

    fig = plt.figure(figsize=(16, 7))
    ax_field = fig.add_subplot(1, 2, 1)
    ax_polar = fig.add_subplot(1, 2, 2, projection="polar")
    fig.suptitle(f"Action: {output.action_type}  |  Power: {output.power}  |  "
                 f"[{output.angle_start:.0f}°, {output.angle_end:.0f}°]",
                 fontsize=13, fontweight="bold")

    # ---- left: field heatmap ----
    xs = np.linspace(cfg.field_x_min, cfg.field_x_max, 120)
    ys = np.linspace(cfg.field_y_min, cfg.field_y_max, 80)
    X, Y = np.meshgrid(xs, ys)
    Z = np.zeros_like(X)
    for iy in range(len(ys)):
        for ix in range(len(xs)):
            Z[iy, ix] = advisor._compute_U(Vec2(X[iy, ix], Y[iy, ix]), inp)

    # Use percentile-based range so opponent peaks don't wash out field structure.
    # Extreme values (top/bottom 2 %) are clipped to keep the colour scale informative.
    vlo = np.percentile(Z, 2)
    vhi = np.percentile(Z, 98)
    vmax = max(abs(vlo), abs(vhi), 1.0)
    im = ax_field.pcolormesh(X, Y, Z, cmap="RdYlBu_r", vmin=-vmax, vmax=vmax,
                              shading="auto", alpha=0.85)
    plt.colorbar(im, ax=ax_field, label="U(p)")

    # field boundary
    ax_field.set_xlim(cfg.field_x_min - 20, cfg.field_x_max + 20)
    ax_field.set_ylim(cfg.field_y_min - 20, cfg.field_y_max + 20)
    ax_field.set_aspect("equal")
    ax_field.axhline(cfg.field_y_min, color="gray", lw=1)
    ax_field.axhline(cfg.field_y_max, color="gray", lw=1)
    ax_field.axvline(cfg.field_x_min, color="gray", lw=1)
    ax_field.axvline(cfg.field_x_max, color="gray", lw=1)

    # goals
    gl, gr = inp.goal_posts
    ol, o_r = inp.own_goal_posts
    ax_field.plot([gl.x, gr.x], [gl.y, gr.y], "k-", lw=6, label="opp goal")
    ax_field.plot([ol.x, o_r.x], [ol.y, o_r.y], "gray", lw=6, label="own goal")

    # ball & robot
    ax_field.scatter(B.x, B.y, c="white", s=120, edgecolors="black",
                     linewidths=2, zorder=5, label="ball")
    ax_field.scatter(inp.robot_pos.x, inp.robot_pos.y, c="cyan", s=80,
                     edgecolors="black", linewidths=1, zorder=5, marker="s",
                     label="robot")

    # opponents (red)
    for opp in inp.opponents:
        ax_field.scatter(opp.pos.x, opp.pos.y, c="red", s=100, edgecolors="darkred",
                         linewidths=1, zorder=4, marker="X")
        circle = plt.Circle((opp.pos.x, opp.pos.y), opp.sigma,
                            color="red", alpha=0.12, zorder=2)
        ax_field.add_patch(circle)

    # teammates (green)
    for team in inp.teammates:
        ax_field.scatter(team.pos.x, team.pos.y, c="lime", s=100,
                         edgecolors="darkgreen", linewidths=1, zorder=4)

    # recommended direction arrow — colour / width / length encode power
    power_colors = {"SOFT": "#2ecc71", "MEDIUM": "#f39c12", "HARD": "#e74c3c"}
    power_widths = {"SOFT": 2.5, "MEDIUM": 4.0, "HARD": 6.0}
    power_lengths = {"SOFT": 80, "MEDIUM": 120, "HARD": 160}
    pc = power_colors.get(output.power, "#f39c12")
    pw = power_widths.get(output.power, 4.0)
    pl = power_lengths.get(output.power, 120)

    mid = (output.angle_start + output.angle_end) / 2.0
    # handle wraparound
    if output.angle_end < output.angle_start:
        mid += 180.0
    dx = pl * math.cos(math.radians(mid))
    dy = pl * math.sin(math.radians(mid))
    ax_field.arrow(B.x, B.y, dx, dy, head_width=18, head_length=22,
                   fc=pc, ec=pc, linewidth=pw, zorder=6,
                   label=f"{output.action_type} [{output.angle_start:.0f}°, {output.angle_end:.0f}°]  power={output.power}")

    ax_field.legend(loc="upper left", fontsize=7)
    ax_field.set_xlabel("x (cm)")
    ax_field.set_ylabel("y (cm)")

    # ---- right: polar score plot ----
    thetas_deg = np.linspace(-180, 180, 361)
    scores = []
    for th in thetas_deg:
        s = advisor._score_direction(
            float(th), inp, cfg.sample_distances, cfg.weight_mode,
        )
        scores.append(s)
    scores = np.array(scores)
    # cap inf for plotting
    finite_mask = np.isfinite(scores)
    if not finite_mask.any():
        max_s = 100.0
    else:
        max_s = np.max(scores[finite_mask])
    scores_plot = np.where(np.isfinite(scores), scores, max_s * 1.5)

    ax_polar.plot(np.radians(thetas_deg), scores_plot, "b-", lw=1.2, alpha=0.8)

    # highlight the selected angle interval
    a0 = output.angle_start
    a1 = output.angle_end
    if a1 < a0:
        a1 += 360.0
    mask = (thetas_deg >= a0) & (thetas_deg <= a1)
    # also handle the wrapped case
    if a0 < -180:
        mask |= (thetas_deg >= a0 + 360) & (thetas_deg <= a1 + 360)
    if a1 > 180:
        mask |= (thetas_deg >= a0 - 360) & (thetas_deg <= a1 - 360)

    ax_polar.fill_between(np.radians(thetas_deg), 0, scores_plot,
                          where=mask, color=pc, alpha=0.35)

    # thresholds
    ax_polar.axhline(cfg.tau_shoot, color="red", ls="--", lw=1,
                     label=f"tau_shoot={cfg.tau_shoot}")
    ax_polar.axhline(cfg.tau_pass, color="green", ls="--", lw=1,
                     label=f"tau_pass={cfg.tau_pass}")

    # search range — recompute zone-based boundaries for visual reference
    try:
        from striker_action_advisor import (
            _detect_zone, _search_interval, ZONE_PARAMS,
        )
        zone = _detect_zone(B)
        interval = StrikerActionAdvisor._goal_angle_interval(
            B, inp.goal_posts[0], inp.goal_posts[1])
        pad_c, pad_o, _clamp, _, _, _ = ZONE_PARAMS[zone]
        s_lo, s_hi = _search_interval(interval, pad_c, pad_o, B.y, _clamp)
        s_lo_norm = s_lo - 360.0 if s_lo > 180.0 else s_lo
        s_hi_norm = s_hi - 360.0 if s_hi > 180.0 else s_hi
        for bound, style in ((s_lo_norm, "purple"), (s_hi_norm, "purple")):
            ax_polar.axvline(np.radians(bound), color=style, ls=":", lw=1.5, alpha=0.7)
    except Exception:
        pass

    ax_polar.set_theta_zero_location("E")
    ax_polar.set_theta_direction(1)  # counter-clockwise
    ax_polar.set_xlabel("θ (°) — 0° = +x")
    ax_polar.set_ylabel("S_total(θ)")
    ax_polar.legend(fontsize=7)
    ax_polar.set_title(f"action={output.action_type}  power={output.power}")

    fig.tight_layout()
    os.makedirs(os.path.dirname(save_path) or ".", exist_ok=True)
    fig.savefig(save_path, dpi=120)
    plt.close(fig)
    print(f"  viz saved → {save_path}")


# ====================================================================
# Main
# ====================================================================

def main() -> int:
    ap = argparse.ArgumentParser(description="StrikerActionAdvisor test harness")
    ap.add_argument("--cases", default="test_cases.yaml",
                    help="Path to YAML test cases (default: test_cases.yaml)")
    ap.add_argument("--visualize", action="store_true",
                    help="Generate matplotlib PNG for each test case")
    ap.add_argument("--output-dir", default="test_output",
                    help="Directory for visualisation output (default: test_output/)")
    ap.add_argument("--config", default=None,
                    help="Path to advisor config YAML (default: built-in defaults)")
    args = ap.parse_args()

    # Load
    if not os.path.exists(args.cases):
        print(f"Error: test cases file not found: {args.cases}")
        return 1

    cases = load_test_cases(args.cases)
    print(f"Loaded {len(cases)} test case(s) from {args.cases}\n")

    advisor = StrikerActionAdvisor(config_path=args.config)

    # Run
    results = run_tests(cases, advisor)
    n_fail = print_results(results)

    # Visualise
    if args.visualize:
        print(f"\nGenerating visualisations → {args.output_dir}/")
        for r in results:
            safe_name = r.case.name.replace(" ", "_").replace("/", "-")
            path = os.path.join(args.output_dir, f"{safe_name}.png")
            visualise(r.case, r.output, advisor, path)

    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
