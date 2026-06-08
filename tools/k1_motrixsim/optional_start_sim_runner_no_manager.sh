#!/usr/bin/env bash
# set -euo pipefail

# Optional alternative to Step 1 only:
# From the MOS-SIM repo root, run this instead of the Sim Manager if you want a direct command-line sim.
# Default ZMQ port is 5555 and WebView is http://127.0.0.1:5811/.
# After this starts, run step2_start_decider_red0.sh and step3_start_decider_blue0.sh in other terminals.

REPO_ROOT="$(pwd)"

eval "$(conda shell.bash hook)"
conda activate mujoco312
cd "$REPO_ROOT"
cd simulation/motrixsim
python sim2sim_runner.py \
  --robot-type k1 \
  --red-robot-xml assets/robots/k1/K1_22dof_red_visual.xml \
  --blue-robot-xml assets/robots/k1/K1_22dof_blue_visual.xml \
  --team-size 3 \
  --real-time
