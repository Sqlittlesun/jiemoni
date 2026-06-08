#!/usr/bin/env bash
set -euo pipefail

# Step 1:
# From the MOS-SIM repo root, run this script in terminal 1 to start the MOS-SIM manager.
# Then open http://127.0.0.1:8000/ in your browser.
# In the page:
#   1. Set robot_type to k1.
#   2. Fill red_robot_xml:
#      simulation/motrixsim/assets/robots/k1/K1_22dof_red_visual.xml
#   3. Fill blue_robot_xml:
#      simulation/motrixsim/assets/robots/k1/K1_22dof_blue_visual.xml
#   4. Click Start Simulation.
#   5. Read the ZMQ port, then run Step 2/Step 3 in other terminals.

REPO_ROOT="$(pwd)"

eval "$(conda shell.bash hook)"
conda activate mujoco312
cd "$REPO_ROOT"
python simulation/motrixsim/sim_manager.py --host 0.0.0.0 --port 8000
