# MOS dbehavior Adapter Migration Notes

## Purpose

`mos_adapter` is the ROS-free boundary layer between MOS real-robot code and
MOS-SIM-PRACTICE simulation.

It is responsible for:

- converting MotrixSim ZMQ truth state into MOS-style messages;
- applying perception controls such as visibility, noise, dropout, and obstacles;
- preserving MOS behavior semantics without requiring ROS in simulation;
- converting MOS behavior output into simulator commands.

The old `decider/` tree remains the legacy decision stack. New MOS behavior
integration should live beside it in `mos_adapter/` and `dbehavior/`.

## Directory Roles

- `dbehavior/`: copied from `../MOS/core/src/dbehavior`. Treat this as the
  MOS source mirror used by simulation.
- `ext/`: copied from `../MOS/ext`. Keep this directory name at the project
  root because MOS striker code resolves `ext/striker-drx` from a workspace-like
  layout.
- `mos_adapter/compat/`: ROS-free compatibility shims for `rospy`, `dmsgs`,
  `geometry_msgs`, `std_msgs`, and `sensor_msgs`.
- `mos_adapter/sim/`: conversion from ZMQ simulator dictionaries to MOS message
  objects. This is also where truth-to-perception controls live.
- `mos_adapter/planner/`: Python port of selected `dplanner` logic.
- `mos_adapter/runtime/`: future single-frame runtime for stepping MOS behavior
  without launching a ROS node.
- `mos_adapter/tests/`: checkpoint tests that do not require the simulator.

## Runtime Parameters and Environment

Simulation should pass the MOS robot number as a startup argument, then let the
adapter inject the matching environment variables and ROS-style params. Do not
require users to pre-export them in the shell.

Required runtime inputs:

- `player_id`: simulator player number, 0-based. This selects the MotrixSim
  robot, for example `robot_rp0` or `robot_rp1`, and is sent as the ZMQ
  payload `id`.
- `robot_id`: MOS robot number, 1-based. This is the value written to
  `ZJUDANCER_ROBOTID`, `~RobotId`, and `TeamInfo.player_number`. If omitted,
  the runner defaults to `robot_id = player_id + 1`.
- `role_param`: launch/parameter role string, normally `striker`. This is
  written to `ZJUDANCER_ROLE`, `~role`, and `/ZJUDancer/Role`.
- `team_number`: written to `ZJUDANCER_TEAM_NUMBER` and
  `/ZJUDancer/TeamNumber`.
- `attack_right`: written to `ZJUDANCER_ATTACK_RIGHT` and
  `/ZJUDancer/AttackRight`. If omitted by the runner, red defaults to
  `AttackRight=True` and blue defaults to `AttackRight=False`, matching the
  normal MOS two-side semantics.

The behavior class and role parameter are intentionally separate:

- `behavior_class="GCDynamic"` selects the behavior tree class.
- `role_param="striker"` preserves the MOS launch parameter semantics used by
  `dbehavior.util.parameter.Parameter`.

`DBehaviorRuntime` inserts `dbehavior/src` into `sys.path`, so the Python import
name remains `dbehavior`. Keeping the repository directory named `dbehavior/`
also makes future syncs from `../MOS/core/src/dbehavior` a direct copy operation.

The runtime also sets:

- `MOS_ADAPTER_DBEHAVIOR_ROOT`: absolute path to the mirrored `dbehavior/`.
- `MOS_ADAPTER_EXT_ROOT`: absolute path to the mirrored `ext/`.
- `ZJUDANCER_SIMULATION=1`: marks ROS-free simulation execution.

The MOS runner intentionally does not accept the legacy `--id` argument because
that name is ambiguous between simulator player id and MOS robot id. Use
`--player-id` and `--robot-id` explicitly.

Coordinate handling follows MOS rather than the legacy decider. By default the
adapter keeps the simulator's physical field coordinates and lets MOS
dbehavior handle `AttackRight=False` with its existing `mirror()` logic.
`--mirror-blue` is only a compatibility switch for old experiments that forced
blue robots into a red-team view.

Example:

```bash
python -m mos_adapter.runtime.sim_runner \
  --ip 127.0.0.1 --port 5555 \
  --color red \
  --player-id 0 \
  --robot-id 1 \
  --quiet-mos-logs
```

For bring-up without manually operating the referee box, the MOS-visible GC
state can be overridden:

```bash
python -m mos_adapter.runtime.sim_runner \
  --ip 127.0.0.1 --port 5555 \
  --color red \
  --player-id 0 \
  --robot-id 1 \
  --steps 180 \
  --rate-hz 20 \
  --gc-state playing \
  --quiet-mos-logs
```

`--quiet-mos-logs` suppresses noisy MOS `print()` and `ros_shim` output during
each behavior step. The runner still prints its final summary, including
`nonzero_cmd_steps`, `first_nonzero_cmd_step`, `gait_counts`, and `last_cmd`.
The first non-zero command can appear after dozens of frames because MOS runs
the lower-board reconnect, head scan, and localization initialization branches
before normal play.

The ZMQ client reconnects its REQ socket after a receive timeout. This is
required because a timed-out REQ socket cannot legally send the next request
without receiving or being recreated.

## dplanner Translation Policy

The real robot source of truth remains:

`../MOS/core/src/dplanner/src/motion_hub_communicator.cpp`

Simulation currently uses:

`mos_adapter/planner/motion_hub.py`

This Python module is a manual port of the C++ gait logic. It exists because the
C++ file is not a pure library: ROS subscription, publishing, parameters, and
motion logic are mixed in one node. Direct Python-to-C++ binding would require
first splitting ROS dependencies from the algorithm.

Migration rules:

- Keep the Python class boundary compatible with MOS messages: input is
  `VisionInfo + ActionCommand`; output is `cmd_vel + Joy/kick + PlannerInfo`.
- Keep unit conversion explicit: MOS messages use cm/deg, planner output uses
  m/s and rad/s.
- When the C++ file changes on MOS, manually compare and port corresponding
  logic to `motion_hub.py`.
- If `dplanner` grows beyond a single C++ file, reconsider extracting a pure C++
  core library and binding that instead of continuing manual porting.

## Checkpoints

Checkpoint 0, no simulator:

- import `mos_adapter.compat`;
- install ROS shim;
- import MOS-style message classes.

Checkpoint 1, no simulator:

- convert a fake MotrixSim state into MOS `VisionInfo`, `MotionInfo`, `GCInfo`,
  and `TeamInfo`;
- verify ball visibility/noise controls are applied in one place.

Checkpoint 2, no simulator:

- run Python planner for gait `0`, `1`, `3`, and `4`;
- confirm `HeadCommand` is preserved on planner output;
- confirm `PlannerInfo` is emitted.

Checkpoint 3, simulator required:

- use real ZMQ state from MotrixSim;
- drive one robot with `cmd_vel` generated by MOS adapter/planner.
- if the simulator is headless with referee enabled, use `--gc-state playing`
  for adapter bring-up unless the referee has already been advanced to PLAYING.

Checkpoint 4, simulator recommended:

- enable perception controls: ball hiding, pose noise, ball noise, obstacle
  generation, and dropout.

Checkpoint 5, simulator required:

- multi-robot `TeamInfo` synthesis and dynamic role allocation.
