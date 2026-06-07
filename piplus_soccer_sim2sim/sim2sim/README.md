# sim2sim Package

This package runs the exported PiPlus soccer ONNX actor in MuJoCo.

Use it from the repository root:

```bash
uv run python -m sim2sim.run_soccer_transfer \
  --mode approach_kick \
  --kick_speed 2.0 \
  --no_render
```

The package expects these relative assets:

- `../models/exported/actor.onnx`
- `../models/params/env.yaml`
- `../assets/PiPlus_S_12L8A0G2H0W/xml/mjmodel.xml`
- `../assets/PiPlus_S_12L8A0G2H0W/meshes/`

`run_soccer_transfer.py` defaults `--model_dir` to `../models/exported`.
`robot_model.py` resolves the PiPlus MJCF from `../assets/...` and writes a
generated robot-only MJCF into `sim2sim/_generated_xml/`.
