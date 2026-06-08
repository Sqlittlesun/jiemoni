#!/usr/bin/env bash
set -euo pipefail

# Step 2:
# From the MOS-SIM repo root, run this script in terminal 2 after Step 1 starts a simulation.
# Replace 5555 with the ZMQ port shown by the Sim Manager page if it is different.
# This starts red team robot 0 using the k1 agent env.

REPO_ROOT="$(pwd)"
ZMQ_PORT="${1:-5555}"

eval "$(conda shell.bash hook)"
conda activate k1
cd "$REPO_ROOT"
python decider/decider.py --simulation --ip 127.0.0.1 --port "$ZMQ_PORT" --color red --id 0
