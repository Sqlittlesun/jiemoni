#!/usr/bin/env python3
"""
Deep analysis: why the current logic & parameters lead to "straight-line attack".

For each test case, prints:
- Goal direction (straight line from ball to goal center)
- Chosen angle interval
- The S_total score at key angles (goal direction, ±30°, ±60°, ±90°)
- Whether turn cost or opponent repulsion dominates the choice
"""
import math
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from striker_action_advisor import (
    StrikerActionAdvisor, angle_diff, norm_angle, dist, midpoint,
)
from test_advisor import load_test_cases
from kick_strategy import Vec2

cfg = StrikerActionAdvisor("config/advisor_config.yaml")
cases = load_test_cases("test_cases.yaml")

print("=" * 100)
print("ANALYSIS: Why does the robot tend to attack in a straight line?")
print("=" * 100)

for case in cases:
    inp = case.inp
    out = cfg.evaluate(inp)
    B = inp.ball_pos
    goal_center = midpoint(inp.goal_posts[0], inp.goal_posts[1])
    goal_dir = math.degrees(math.atan2(goal_center.y - B.y, goal_center.x - B.x))

    # Sample scores around goal direction
    angles_to_check = [goal_dir, goal_dir + 15, goal_dir - 15,
                       goal_dir + 30, goal_dir - 30,
                       goal_dir + 45, goal_dir - 45,
                       goal_dir + 60, goal_dir - 60,
                       goal_dir + 90, goal_dir - 90]
    scores = {}
    for a in angles_to_check:
        scores[a] = cfg._score_direction(norm_angle(a), inp,
                                         cfg.cfg.sample_distances, cfg.cfg.weight_mode)

    chosen_mid = (out.angle_start + out.angle_end) / 2.0
    if out.angle_end < out.angle_start:
        chosen_mid += 180.0
    chosen_mid = norm_angle(chosen_mid)

    # Decompose: pure potential score (no turn cost) at chosen vs goal_dir
    # We need to hack: call _score_direction but without turn cost
    # Let's compute U at each sample point manually for key directions.

    print(f"\n--- {case.name} ---")
    print(f"  Action: {out.action_type} | Power: {out.power}")
    print(f"  Chosen angle: [{out.angle_start:.1f}°, {out.angle_end:.1f}°] mid={chosen_mid:.1f}°")
    print(f"  Goal dir: {goal_dir:.1f}° | Robot heading: {inp.robot_heading:.1f}°")
    print(f"  Angle diff (chosen vs goal): {angle_diff(chosen_mid, goal_dir):.1f}°")
    print(f"  Turn cost (chosen vs heading): Δ={angle_diff(chosen_mid, inp.robot_heading):.1f}° "
          f"→ cost={cfg.cfg.k_turn * angle_diff(chosen_mid, inp.robot_heading) / 180.0:.2f}")

    # Score comparison
    print(f"  S_total scores around goal:")
    for a in sorted(angles_to_check, key=lambda x: scores[x]):
        marker = " <-- CHOSEN" if abs(norm_angle(a) - chosen_mid) < 5 else ""
        marker = marker or (" <-- GOAL" if abs(a - goal_dir) < 1 else "")
        print(f"    θ={norm_angle(a):6.1f}°  S={scores[a]:8.3f}{marker}")

    # Analyze U contribution at goal_dir vs best available
    # Sample U along goal_dir ray
    if inp.opponents:
        print(f"  Opponent count: {len(inp.opponents)}")
        # Show U at the nearest sample point along goal direction
        d_test = 100  # middle sample distance
        p_test = Vec2(B.x + d_test * math.cos(math.radians(goal_dir)),
                      B.y + d_test * math.sin(math.radians(goal_dir)))
        u_test = cfg._compute_U(p_test, inp)
        print(f"  U at 100cm along goal_dir: {u_test:.2f}")
        # Check if opponents block this ray
        blocked = False
        for opp in inp.opponents:
            d_opp = dist(p_test, opp.pos)
            if d_opp < opp.sigma:
                print(f"    Within opp sigma (dist={d_opp:.0f}cm, sigma={opp.sigma}) — BLOCKED")
                blocked = True
        if not blocked:
            print(f"    No opponent within sigma at this point")

    # Key insight: k_turn * (Δ/180) vs tau_shoot
    turn_penalty_for_90deg = cfg.cfg.k_turn * 90.0 / 180.0
    print(f"  Key params: k_turn={cfg.cfg.k_turn}, turn_penalty(90°)={turn_penalty_for_90deg:.1f}")
    print(f"              tau_shoot={cfg.cfg.tau_shoot}, tau_pass={cfg.cfg.tau_pass}")
    print(f"              U_opp_max={cfg.cfg.U_opp_max}, k_att={cfg.cfg.k_att}")
