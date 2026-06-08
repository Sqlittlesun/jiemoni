#!/usr/bin/env bash
set -euo pipefail

# Step 3:
# From the MOS-SIM repo root, run this in another terminal after the sim is started.
# Replace 5555 with the ZMQ port shown by Sim Manager if it is different.
# This starts blue team robot 0 using the k1 agent env.

REPO_ROOT="$(pwd)"
ZMQ_PORT="${1:-5555}"

eval "$(conda shell.bash hook)"
conda activate k1
cd "$REPO_ROOT"
python decider/decider.py --simulation --ip 127.0.0.1 --port "$ZMQ_PORT" --color blue --id 0
