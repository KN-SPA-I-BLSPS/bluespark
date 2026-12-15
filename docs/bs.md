# How `./bs` works

This is the "why and what happens underneath" companion to [BENCH.md](../BENCH.md).
BENCH.md tells you which command to type at the bench. This file explains what each
command actually does, so you can debug it when something goes wrong and extend it
without breaking the safety guarantees. **Everybody who runs the vehicle should read
it once.**

---

## The idea in one minute

`./bs` turns a bench session into four simple steps:

```
./bs start            ->  ./bs test / ./bs mission X (as many as you want)  ->  ./bs stop
   |                         |                                                  |
   stack comes up            every run is logged and ALWAYS ends with           disarm, stack down
   (mavros + control),       disarm + thrusters 1500                            session closed
   session folder opened
```

Four ideas hold the whole thing together:

1. **The stack and the mission are separate.** `./bs start` brings up only the
   flight-control stack (mavros + `rc_override_node`) and keeps it running. Missions are
   started on top of it, one at a time, as many times as you want, without restarting
   mavros.
2. **Every mission run ends safe.** Whatever happens (success, failure, crash, Ctrl+C,
   lost SSH), the runner disarms and sets every thruster to 1500 afterwards.
3. **Everything is logged, always.** One *session* folder per `./bs start` ... `./bs stop`,
   with a single human-readable `timeline.log` and one folder per mission run (console
   output, rosbag, result, git commit, uncommitted diff). You can always reconstruct
   what happened at the pool.
4. **Every answer comes from the Pixhawk.** "Armed", "mode ALT_HOLD" and "ready" are
   confirmed on `/mavros/state`, not just "request sent". A command that did not
   really happen prints `[FAIL]` with the reason and exits with code 1.

`bs` itself is only a thin bash wrapper around `docker compose` and `docker exec`. The real
logic is Python in `src/bluespark_bringup/`:

| Piece | File | Role |
| :-- | :-- | :-- |
| `bs` | `bs` | CLI on the host: starts the container, forwards commands into it |
| bench container | `compose.yaml`, profile `bench` (service `bluespark_bench`) | `colcon build`, then `governer.launch.py run_autonomy:=false` |
| launch | `launch/governer.launch.py` | starts mavros, `rc_override_node` and (optionally) `timeline_recorder`, all at once |
| `vehicle` | `vehicle.py`, `vehicle_cli.py` | short commands: status, ready, arm, disarm, mode, pwm, neutral, test |
| `mission_runner` | `mission_runner.py` | runs ONE mission with logs + the safety stop |
| `timeline_recorder` | `timeline_recorder.py` | writes `timeline.log` for the session |
| `run_mission` | `bluespark_autonomy/mission_runtime.py` | common `main()` of every mission: wait for FCU, tick once, exit code |

How a command travels:

```mermaid
flowchart TD
    U["./bs cmd" RUN INSIDE TMUX] --> BS["bs (bash)"]

    BS -->|"start / sim"| S1["create logs/DATE/ + session_info.txt"]
    S1 --> S2["docker compose --profile bench up"]
    S2 --> C

    subgraph C["container bluespark_bench"]
        B["colcon build"] --> L["governer.launch.py"]
        L --> MV["mavros"]
        L --> RC["rc_override_node"]
        L --> TL["timeline_recorder → timeline.log"]
    end

    BS -->|"status / arm / mode / pwm / disarm"| V["docker exec → vehicle (Python)"]
    BS -->|"mission name"| MR["docker exec → mission_runner (Python)"]
    BS -->|"stop"| ST["vehicle disarm, then docker compose down"]

    V --> MV
    MR -->|"runs mission tree, then ALWAYS: disarm + thrusters 1500 + mode MANUAL"| RC
    MR --> MV
    RC -->|"/mavros/rc/override"| MV
    MV -->|"MAVLink on /dev/ttyAMA0"| PX["Pixhawk (ArduSub)"]
    MV -->|"/mavros/state confirms it"| V
    
```

---

## Every command

All commands run on the governer Pi, in the repo folder. "Stack running" means the
`bluespark_bench` container is up.

### `./bs start`

Starts the stack against the real Pixhawk (USB).

1. Refuses if another `bluespark_*` container is running (e.g. prod
   `bluespark_governer`): two mavros on one serial port fight each other.
2. Creates the session folder `logs/<YYYY-MM-DD_HH-MM-SS>/`, writes `session_info.txt`
   (start time, host, mode, git commit/branch, list of uncommitted files) and stores the
   path in `logs/.current`.
3. `docker compose --profile bench up -d` with `FCU_URL=""` (the launch's
   default, the Pixhawk on the Pi pins, `/dev/ttyAMA0`) and `BS_SESSION_DIR` = the session folder.
4. Inside the container: `colcon build`, then
   `ros2 launch bluespark_bringup governer.launch.py run_autonomy:=false log_dir:=<session>`.
   Because `log_dir` is set, `timeline_recorder` starts first and writes `timeline.log`.
5. `bs` follows the container log until the build prints `Summary: ... finished`
   (timeout 600 s, or `[FAIL] The code does not build` with the errors).
6. Runs `vehicle ready --timeout 60`, which prints one line per step:
   `mavros running` -> `Flight controller connected` -> `Control services available`.
   The launch starts everything at once and orders nothing, so this check from outside
   is how we know the stack is usable.

If it fails: the last `[FAIL]` line names the step. `docker logs bluespark_bench` has
everything. "Flight controller connected" failing = no MAVLink (cable, power,
the wires to the Pi pins, `ls /dev/ttyAMA0`).

Already running? It says so, and refuses if the running session is a different mode
(sim vs Pixhawk).

### `./bs sim`

Same as `./bs start`, but against ArduSub SITL in Gazebo (repo `bluespark-simulation`,
container `bs_sim`) instead of the Pixhawk. Before starting it checks (`sim_preflight`):
`bs_sim` running, Gazebo running, `ardusub` + MAVProxy running, and UDP port 14550 free
(otherwise another mavros, e.g. in the dev container, already listens there). Then it
starts with `FCU_URL=udp://:14550@`. The session folder ends with `_sim`, so sim logs are
never mistaken for real ones.

### `./bs stop`

`vehicle disarm` (if the stack runs), then `docker compose down`, then removes
`logs/.current`. The session is closed: the next `./bs start` opens a new one. In sim
mode, Gazebo and ArduSub keep running.

### `./bs restart`

`stop` + `start` in the same mode as the current session (sim stays sim). Needed after
you add a new mission or a new entry point, because those only exist after a
`colcon build`, and the build runs when the container starts. (Edits to existing Python
files do not need it: the workspace is built with `--symlink-install`.)

### `./bs mission <name> [--ros-args -p key:=value ...]`

Runs one mission with full logging. `bs` only does
`docker exec ... mission_runner <name> <args>`. Everything else is in
`mission_runner.py`:

1. Checks that `<name>` is an executable of `bluespark_autonomy` (a `console_scripts`
   entry in its `setup.py`). Unknown name: lists the available ones, exit 2.
2. Waits up to 8 s to see `/mavros/state` with `connected = True`. If not: exits with 4,
   nothing is armed.
3. Creates the run folder `logs/<session>/NN_HH-MM-SS_<name>/` (NN = run number in the
   session). If the code has uncommitted changes, saves them to `git_diff.patch`, so you
   know exactly what code ran.
4. Starts `ros2 bag record` of all topics except camera images, into `bag/`
   (log in `bag_record.log`).
5. Publishes `START mission NN <name>` on `/bluespark/timeline` (shows up in
   `timeline.log` between `=====`).
6. Runs `install/lib/bluespark_autonomy/<name>` with your arguments, as its own process
   group. Every line it prints goes to your terminal and, with a timestamp, to
   `console.log`. Its ROS log files go to `ros_log/`.
7. When the mission exits: **safety stop** = disarm, then all thrusters 1500. This
   always happens, also after a failure, a crash or Ctrl+C.
8. Stops the bag, writes `info.txt` (mission, result, exit code, start/end/duration,
   result of the safety stop, command line, git commit) and publishes
   `END mission NN <name>: <result>`.

Ctrl+C (also `docker stop` and a lost SSH session, SIGHUP):

- **first time**: sends SIGINT to the mission (it stops its tree) and the safety stop
  runs when it is gone;
- **second time**: SIGKILL to the mission immediately, then the safety stop.

Result / exit code of `./bs mission` = exit code of the mission (from `run_mission`):

| Exit code | Result in `info.txt` | Meaning |
| :-- | :-- | :-- |
| 0 | `OK` | the tree's root finished with SUCCESS |
| 2 | `FAILED: setup` | FCU not connected or a service missing within `setup_timeout` |
| 3 | `FAILED: a step of the mission failed` | a behaviour returned FAILURE (the timeline shows which) |
| 130 | `INTERRUPTED` | Ctrl+C |
| other | `FAILED (exit code N)` / `KILLED` | crash (traceback in `console.log`) / killed by a signal |

### `./bs detach <name> [args]`

Same as `./bs mission`, but the runner is started with `docker exec -d`, so it is not
tied to your terminal: unplugging the laptop or losing SSH does not stop it (with
`./bs mission` it would, see SIGHUP above). `bs` follows `timeline.log` until it sees
`Mission '<name>' started` (then: "You can unplug the laptop now") or `END mission`
(it ended already, for example setup failed), for at most 90 s. Afterwards you stop it
with the kill switch, or `./bs disarm` / `./bs stop` when you are back on the cable.
Results: `./bs logs`. Needs a session with a `timeline.log` (a stack started by
`./bs start`, not by hand).

### `./bs missions`

Lists the missions. With the stack running: `ros2 pkg executables bluespark_autonomy`
(what is really built). Without it: the `console_scripts` names read from
`src/bluespark_autonomy/setup.py`. `autonomy_node` shows up in the list too, but it is
not a test mission.

### `./bs disarm`

**Emergency.** `vehicle disarm` = disarm (stops the thrusters at once), then all six axes
to 1500 (so the next arm does not jump). Each step prints `[ OK ]` or `[FAIL]` and is
confirmed on `/mavros/state` and `/mavros/rc/override`. If the stack is not running it
cannot do anything and says so: use the kill switch.

### `./bs status`

Without the stack: "NOT running" and the last session folder. With it: `vehicle status`:

```
Pixhawk    connected
Armed      no
Mode       MANUAL
Thrusters  pitch 1500  roll 1500  heave 1500  yaw 1500  surge 1500  sway 1500
Battery    15.83 V
Nodes      mavros, rc_override_node
```

`released` for a thruster means PWM 0 = no override, the Pixhawk ignores us on that
channel. `MISSING` lists stack nodes that are not running. It then prints the last 8
lines of `timeline.log`. Exit code 0 only if the Pixhawk is connected and no node is
missing.

### `./bs test [--step N] [--seconds S]`

**Thrusters spin.** Checks the whole chain step by step: stack nodes running, Pixhawk
connected, mode MANUAL, arm, then for each axis (surge, sway, heave, yaw, roll, pitch)
1500+`step` (default 1600) for `seconds` (default 2) and back to 1500. Each PWM is checked
on `/mavros/rc/override`, so a value that never reached mavros shows up as FAIL.
Then mode ALT_HOLD, back to MANUAL, and **always** disarm + 1500 at the end (also on
Ctrl+C). Prints `Result: ALL OK` or `PROBLEMS (...)` and marks `START/END bench test` in
the timeline.

### Manual control: `./bs arm`, `./bs mode <MODE>`, `./bs althold`, `./bs pwm <axis> <value>`, `./bs neutral`

All go through `vehicle`, need the stack running, and are confirmed:

- `arm`: `/mavros/cmd/arming` true, then waits for `armed` on `/mavros/state`. A
  refused arm (pre-arm check) prints the Pixhawk's answer.
- `mode <MODE>`: `/mavros/set_mode`, confirmed by the mode on `/mavros/state`. Examples:
  `MANUAL`, `STABILIZE`, `ALT_HOLD`.
- `althold`: shortcut for `mode ALT_HOLD` (the Pixhawk holds depth itself). Back with
  `./bs mode MANUAL`.
- `pwm <axis> <value>`: one axis through `rc_override_node` (`/control/set_<axis>`).
  Axes: `pitch roll heave yaw surge sway`; values 1100-1900, 1500 = stop. The value stays
  until you change it, so finish with `./bs neutral` or `./bs disarm`.
- `neutral`: all six axes to 1500.

Ctrl+C during `arm` or `pwm` runs the safety stop.

### `./bs logs` / `./bs logs -f`

`./bs logs`: the runs of the current (or last) session with the `result` from each
`info.txt`. `./bs logs -f`: follows `timeline.log` live (`tail -f`).

### `./bs shell`

A bash shell inside `bluespark_bench` with ROS sourced. This is plan B: anything `bs` does
you can also do by hand there (`ros2 run bluespark_bringup vehicle status`,
`ros2 topic echo /mavros/state`, ...). Files you create in `/workspace` are yours on the
host, because the container runs as your user.

### `./bs help`

The short list of all of the above.

---

## Logs

```
logs/
├── .current                         path of the running session (deleted by ./bs stop)
└── 2026-11-24_01-30-54[_sim]/       one session = ./bs start ... ./bs stop
    ├── session_info.txt             when, host, mode, git, uncommitted files
    ├── timeline.log                 EVERYTHING in order, from all nodes
    └── 01_01-31-07_forwardTurnBack/ one folder per mission run
        ├── info.txt                 what / when / result / exit code / safety stop / git
        ├── console.log              what the mission printed, with timestamps
        ├── bag/                     rosbag (mcap), all topics except camera images
        ├── bag_record.log
        ├── ros_log/                 ROS log files of the mission process
        └── git_diff.patch           only if the code had uncommitted changes
```

`timeline.log` is the place to start debugging. `timeline_recorder` writes one line per
event, flushed immediately (complete even after a crash):

- `INFO/WARN/ERROR [node] text`: every log line of every node from `/rosout`
  (level >= INFO; INFO noise of rosbag filtered out),
- `STATE`: connected / armed / mode changes from `/mavros/state`,
- `RC`: PWM changes per axis from `/mavros/rc/override`,
- `=====  text  =====`: markers from `mission_runner` and `vehicle test`.

Missions using `run_mission` also log every behaviour status change
(`[tree] Swim Forward: RUNNING -> SUCCESS`), so you can see exactly which step of the
tree failed and when.

In prod, `run_governer.sh` writes the same `timeline.log` to `logs/<date>_prod/`.

---

## Adding a mission

A mission is a console script of `bluespark_autonomy` whose `main()` calls
`run_mission()`. `forwardTurnBack.py` is the reference example.

1. Create `src/bluespark_autonomy/bluespark_autonomy/missions/myMission.py`:

   ```python
   from py_trees.composites import Sequence

   from bluespark_autonomy.behaviours.hardcoded_actions import MoveRC
   from bluespark_autonomy.mission_runtime import run_mission
   from bluespark_autonomy.missions.common import finish, params, pause, start_in_althold

   DEFAULTS = {"surge_pwm": 1600, "forward_sec": 3.0}   # tunable with -p key:=value


   def create_tree(node):
       p = params(node, DEFAULTS)                    # declares + logs the parameters
       mission = Sequence(name="My Mission", memory=True)
       start_in_althold(mission)                     # ALT_HOLD, confirmed, arm
       mission.add_child(MoveRC("Forward", duration_sec=p["forward_sec"], surge=p["surge_pwm"]))
       finish(mission)                               # stop, disarm
       return mission


   def main(args=None):
       run_mission("my_mission", create_tree, args=args)
   ```

2. Register it in `src/bluespark_autonomy/setup.py`, `console_scripts`:
   `'myMission = bluespark_autonomy.missions.myMission:main',`
3. `./bs restart` (a new entry point needs a build), then `./bs missions` shows it.
4. Try it in the simulation first: `./bs sim`, `./bs mission myMission`.

What `run_mission` gives you, so you do not write it yourself:

- waits for the FCU link and every service your behaviours use (within `setup_timeout`),
  and fails with exit code 2 instead of starting half-ready;
- ticks the tree until the root finishes **once**, then exits with a meaningful code
  (table above);
- logs every behaviour status change to the timeline;
- handles Ctrl+C.

Rules:

- **One run, then exit.** The root must finish (SUCCESS or FAILURE). A mission that
  should run "forever" (like `depthHoldTest`) ends with Ctrl+C.
- **Do not rely on your own disarm for safety.** Put `ArmRobot(arm=False)` at the end of
  the tree anyway (`finish()`), but the runner's safety stop is what guarantees it.
- **Make values parameters** (`params()`), so they can be tuned at the pool without
  editing code. The values used end up in the log and in `info.txt`.
- **A failing step should return FAILURE**, not hang in RUNNING: confirm what matters
  (e.g. `WaitForMode` after `SetFlightMode`).

`depthHoldTest` predates `run_mission` and still has its own `main()`. It works with
`./bs mission` (the runner does the safety stop), but it does not wait for the FCU and
always exits with 0.

---

## Adding a command to `./bs`

Keep `bs` thin: it should only start containers and forward commands. Anything that
talks to ROS belongs in Python in `bluespark_bringup`, so it also works without `bs`
(`ros2 run ...` in `./bs shell`, or from `run_governer.sh` in prod).

**A new vehicle action** (most cases):

1. Add the logic to `Vehicle` in `vehicle.py` if it is reusable (return `(ok, text)` and
   confirm the result on a topic, like `set_mode` does).
2. Add `cmd_<name>(v, args)` + a subparser + an entry in `commands` in `vehicle_cli.py`.
   Return `True`/`False`: that becomes the exit code 0/1.
3. In `bs`: add the name to the line `arm|mode|pwm|neutral|test) cmd_vehicle ...` in
   the `case` at the bottom, and a line in `cmd_help`.
4. Document it here and, if people use it at the bench, in BENCH.md.

**A host-side command** (logs, files, docker): write a `cmd_<name>()` function in `bs`,
add it to the `case` and to `cmd_help`. Use the helpers: `need_running` (fail if the
stack is down), `in_ros <cmd>` (run anything inside the container with ROS sourced and
`BS_SESSION_DIR` set), `bringup <exe>` (run a `bluespark_bringup` executable),
`session` (current session folder), `ok` / `fail` / `warn` / `say` for output.

Keep the conventions:

- exit code 0 = done **and confirmed**, non-zero = it did not happen, with a `[FAIL]`
  line that says why;
- anything that can move thrusters must end in a safe state on every path, Ctrl+C
  included (see `cmd_test` -> `finish`, or `mission_runner`);
- if it changes the vehicle's state, publish a marker on `/bluespark/timeline` so it
  shows up in `timeline.log`.

---

## Relation to prod

Prod (`compose.yaml` profile `prod` -> `run_governer.sh`) does not use `bs`. It uses the
same pieces: `governer.launch.py` with `run_autonomy:=true`, which starts the mission
(`autonomy_executable`) together with the stack and ends the launch when the mission
ends; `vehicle disarm` / `vehicle mode MANUAL` for cleanup; `timeline_recorder` for
`logs/<date>_prod/timeline.log`. Do not run `./bs start` and the prod container at the
same time: `./bs start` refuses for this reason.
