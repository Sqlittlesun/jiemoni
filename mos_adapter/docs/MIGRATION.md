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

## Runtime Interaction Flow

The simulator and MOS adapter communicate as a lockstep ZMQ request/response
loop:

1. MotrixSim runs a ZMQ `REP` server.
2. `mos_adapter.runtime.sim_runner.SimZmqClient` connects as a ZMQ `REQ`
   client.
3. Each request sends the command generated from the previous MOS frame:
   `{"cmd": [vx, vy, wz], "id": sim_robot_id, "kick": 0|1, ...}`.
4. The simulator applies that command, advances physics, and replies with
   `{"state": {"robots": [...], "ball": {...}, "gamecontroller": {...}}}`.
5. `StateAdapter` converts simulator truth into MOS-style `VisionInfo`,
   `MotionInfo`, `GCInfo`, and `TeamInfo`.
6. `DBehaviorRuntime` injects those messages into `DBlackboard`, runs one
   `dbehavior` behavior-tree step, and reads the resulting `ActionCommand`.
7. `MotionHubPlanner` converts `ActionCommand` into simulator `cmd_vel` and
   kick state, which becomes the next ZMQ request.

`dbehavior` is therefore not a ZMQ client and does not talk directly to the
simulator. It still constructs ROS subscribers and publishers, but in simulation
they are backed by `mos_adapter.compat.ros_shim` in-memory modules.

## Motion Hub Selection

The current default planner is the sim-first implementation in
`mos_adapter/planner/motion_hub.py`. The original Python port of MOS
`dplanner` is preserved unchanged in
`mos_adapter/planner/motion_hub_legacy.py`.

Both files keep the same public interface:

```python
MotionHubPlanner().step(vision: VisionInfo, action: ActionCommand) -> PlannerOutput
```

`PlannerOutput` still contains `cmd_vel`, `joy`, `planner_info`, `kick`,
`head_cmd`, `gait_type`, and `dribble_phase`. The runner defaults to the new
sim-first planner:

```bash
python -m mos_adapter.runtime.sim_runner --motion-hub sim
```

To compare with the previous behavior, explicitly select the legacy planner:

```bash
python -m mos_adapter.runtime.sim_runner --motion-hub legacy
```

The sim-first `DRIBBLE` controller treats `ActionCommand.bodyCmd` as a simulator
control intent:

- `body.x/body.y`: ball global position in cm.
- `body.t`: desired push or shooting direction in degrees.
- `body.power`: push strength in `[0, 1]`.

The default implementation is now a local, stability-first dribble controller.
It does not try to reproduce the old "go to a point behind the ball" logic.
Instead it only uses the ball in robot coordinates (`ball_field`) and applies a
small set of local behaviors:

- phase `1`: approach or recover the ball with bounded forward/lateral/yaw
  velocity;
- phase `2`: settle the ball into a stable slot in front of the robot;
- phase `4`: push forward once the ball is already in that slot.

There is intentionally no requirement that runtime behavior "align phase names"
with the old implementation. `dribble_phase` remains populated only as a coarse
diagnostic signal for callers that already expect an integer.

Anti-oscillation protection is built into the controller:

- lateral and yaw outputs are capped conservatively near the ball;
- `vx`, `vy`, and `wz` are passed through slew-rate limits;
- when lateral or yaw correction needs to change sign, the command crosses
  through `0` first instead of immediately flipping sides.

This makes the simulator behavior much less likely to left-right / spin
oscillate when the ball sits near the robot's feet.

`KICK_BALL` is currently a minimal compatibility path because the active MOS
attack branch emits `DRIBBLE`, not `KICK_BALL`.

Important sim2real warning: this sim-first controller intentionally prefers
stable local pushing over real-robot behavior fidelity. Its bounded local
recovery and sign-change damping are suitable for simulator experiments, but are
not a substitute for the real MOS motion / perception coordination stack. Do
not deploy this default planner directly to hardware. Use the real MOS motion
stack or the preserved legacy port for sim2real comparisons.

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
