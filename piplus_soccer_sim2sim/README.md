# PiPlus Soccer Sim2Sim

This is a self-contained MuJoCo sim2sim runner for the PiPlus soccer policy.
The policy, robot MJCF, meshes, and runtime scripts are all included in this
folder.

## Install

Install uv if needed:

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

From this folder:

```bash
uv sync
```

## Run

Default model path is `models/exported`, so this works without absolute paths:

```bash
uv run python -m sim2sim.run_soccer_transfer \
  --mode approach_kick \
  --kick_speed 2.0 \
  --no_render
```

Render with the native MuJoCo viewer:

```bash
uv run python -m sim2sim.run_soccer_transfer \
  --mode approach_kick \
  --kick_speed 2.0
```

Other useful modes:

```bash
uv run python -m sim2sim.run_soccer_transfer --mode kick --kick_speed 1.5 --kick_dir_deg 0
uv run python -m sim2sim.run_soccer_transfer --mode walk --keyboard_control
```

## Layout

```text
assets/PiPlus_S_12L8A0G2H0W/
  xml/mjmodel.xml          # robot MJCF
  meshes/                  # robot meshes referenced by MJCF
models/
  exported/actor.onnx      # policy
  params/env.yaml          # training env config used for scales/PD params
  params/agent.yaml        # original agent config for reference
sim2sim/
  run_soccer_transfer.py   # entry point
```

The runner generates `sim2sim/_generated_xml/PiPlus_S_12L8A0G2H0W_robot_only.xml`
and `models/exported/_soccer_scene/soccer_scene.xml` on first run.

## Notes

The actor input is a 632-dimensional proprioceptive history:

```text
8 * (base_ang_vel(3) + projected_gravity(3) + soccer_command(7)
     + joint_pos_rel(22) + joint_vel(22) + actions(22))
```

`models/params/env.yaml` is loaded automatically when `--model_dir models/exported`
is used. It supplies the training-time action scale, PD parameters, simulation
dt/decimation, and observation scales.
