# Bench testing with `./bs`

`./bs` runs BlueSpark's control stack on the **governer Pi** for bench tests:
start it, check that everything works, run missions, control thrusters by hand,
stop it. Every session is logged automatically.

Everything is run on the governer Pi, in the repo folder (over SSH is fine).

What each command does underneath, how to debug it and how to add missions or
commands: [docs/bs.md](docs/bs.md). Read it once.

---

## Safety first

- `./bs test`, `./bs arm`, `./bs pwm` and missions **spin the thrusters**.
  Props off or guarded, hands away, kill switch within reach.
- **Emergency:** `./bs disarm` (disarm + all thrusters to stop). Works at any time
  while the stack runs, from any terminal.
- A mission is **always** stopped safely at the end: disarm + all thrusters to
  1500 (stop), also after Ctrl+C or when the mission crashes.

---

## Before the first session (once per Pi)

1. The repo is on the Pi, up to date, and the Docker image is downloaded
   (the image is prebuilt on GitHub, see [RASPBERRY_PI.md](RASPBERRY_PI.md)):
   ```bash
   cd ~/bluespark            # or wherever the repo is
   git checkout main
   git pull
   ./update_docker.sh        # newest image; again whenever the Dockerfile changed
   ```
2. Docker works without `sudo` (`docker ps` prints a table, not "permission denied").
3. The Pixhawk is wired to the Pi's GPIO pins (`/dev/ttyAMA0`, 57600 baud; the
   Pi needs `dtparam=uart0=on` in `/boot/firmware/config.txt`).
4. Nothing else is using the Pixhawk: if the production stack runs on this Pi,
   stop it first: `docker compose --profile prod down`.

---

## A normal session

### 1. Start

```
$ ./bs start
Starting the stack. Session logs: logs/2026-11-24_01-11-16/
Building the workspace (colcon)...
[ OK ] Workspace built
Waiting for mavros, the Pixhawk and the control nodes (up to 60 s)...
[ OK ] mavros running
[ OK ] Flight controller connected
[ OK ] Control services available

READY.  Next: ./bs test   or   ./bs mission <name>   (./bs missions lists them)
```

The first start after a `git pull` takes longer (it builds the code). If it stops
with `[FAIL]`, it says why; see [Troubleshooting](#troubleshooting).

### 2. Test everything

```
$ ./bs test
Bench test: thrusters WILL spin (1600 for 2 s per axis). Ctrl+C = stop + disarm.

 1. Stack nodes running          OK   mavros, rc_override_node
 2. Pixhawk connected            OK
 3. Mode MANUAL                  OK   mode MANUAL
 4. Arm                          OK   armed
 5. surge 1600 for 2 s           OK   1600 seen on /mavros/rc/override
 6. sway 1600 for 2 s            OK   1600 seen on /mavros/rc/override
 7. heave 1600 for 2 s           OK   1600 seen on /mavros/rc/override
 8. yaw 1600 for 2 s             OK   1600 seen on /mavros/rc/override
 9. roll 1600 for 2 s            OK   1600 seen on /mavros/rc/override
10. pitch 1600 for 2 s           OK   1600 seen on /mavros/rc/override
11. Mode ALT_HOLD                OK   mode ALT_HOLD
12. Mode MANUAL                  OK   mode MANUAL
    Disarm + thrusters 1500      OK

Result: ALL OK  (12/12 OK)
```

One axis at a time, so you can **watch which thrusters move** for each axis.
"seen on /mavros/rc/override" means our control node really sent the value to
mavros, which passes it to the Pixhawk. It does not prove the Pixhawk moved the
thrusters: that is what your eyes are for.
Gentler or longer: `./bs test --step 50 --seconds 3`.

### 3. Work

Run a mission (see [Test missions](#test-missions)):

```bash
./bs missions                  # what is there
./bs mission forwardTurnBack   # runs it once; Ctrl+C stops it safely
```

When it ends you get a summary:

```
============================================================
 forwardTurnBack: OK   (12.5 s)
 safety stop: OK: disarmed; thrusters neutral (1500)
 logs: logs/2026-11-24_01-30-54/01_01-31-07_forwardTurnBack/
============================================================
```

A mission runs **once** and ends. If any step fails, it stops right there and
the result says `FAILED`. Ctrl+C stops it; Ctrl+C twice kills it immediately.
In every case the vehicle is disarmed and the thrusters set to 1500 at the end.

Or control it by hand:

```bash
./bs mode MANUAL
./bs arm
./bs pwm surge 1600           # 1100-1900, 1500 = stop
./bs pwm surge 1500
./bs althold                  # hold depth (ALT_HOLD); back: ./bs mode MANUAL
./bs neutral                  # all thrusters 1500
./bs disarm
./bs status                   # what is going on now
```

Axes: `surge` (forward/back), `sway` (left/right), `heave` (up/down), `yaw`,
`roll`, `pitch`.

### 4. Stop

```
$ ./bs stop
Disarming...
[ OK ] disarmed
[ OK ] thrusters neutral (1500)
Stopping the stack...
[ OK ] Stopped
Session logs: logs/2026-11-24_01-11-16/
```

---

## Simulation (`./bs sim`)

The same session, but against the simulation instead of the Pixhawk: ArduSub
SITL (the Pixhawk firmware compiled for Linux) drives the BlueROV2 in Gazebo.
Runs on a laptop; nothing is plugged in. Everything below the start works the
same: `./bs test`, `./bs mission <name>`, `./bs pwm ...`, `./bs logs`, `./bs stop`.

0. Once (and for a newer image): `./update_docker.sh` here. It downloads the
   image for the laptop's processor (x86); `IMAGE_TAG=latest-base` in `.env`
   is enough for the simulation and smaller.
1. Start the simulation by hand, in the `bs_sim` container (repo
   `bluespark-simulation`, `./start_docker.sh`; see its README):
   - terminal 1: `bash scripts/run_gazebo.sh`
   - terminal 2: `bash scripts/run_ardusub.sh`, wait for the `MANUAL>` prompt
2. Here: `./bs sim`

```
$ ./bs sim
[ OK ] Simulation is up: Gazebo + ArduSub SITL in bs_sim
Starting the stack (SIMULATION, ArduSub SITL). Session logs: logs/...
Waiting for mavros, the ArduSub SITL and the control nodes (up to 60 s)...
[ OK ] mavros running
[ OK ] Flight controller connected
[ OK ] Control services available
```

- Before starting, `./bs sim` checks that `bs_sim`, Gazebo and ArduSub/MAVProxy
  run and that UDP port 14550 (where MAVProxy sends MAVLink) is free, and says
  what to start if not.
- `./bs restart` stays in simulation; `session_info.txt` has `mode sim`.
- Simulation sessions are marked so they are never mistaken for real tests:
  the folder ends with `_sim` (`logs/2026-11-26_22-40-00_sim/`), and
  `./bs logs` / `./bs status` show `[SIM]`.
- `./bs stop` stops only the stack; Gazebo and ArduSub keep running.
- Restarted ArduSub? Then also `./bs restart`.

---

## Test missions

| Mission | What it does | Own parameters (default) |
| :-- | :-- | :-- |
| `depthHold` | Go to `target_depth`, hold it (Pixhawk ALT_HOLD), surface | `hold_sec` (30.0) |
| `forward` | Go to `target_depth`, forward, stop, surface | `surge_pwm` (1600), `forward_sec` (1.5) |
| `forwardTurnBack` | **Not verified yet.** Go to `target_depth`, forward, stop, turn 180°, stop, forward back, surface | `surge_pwm` (1600), `forward_sec` (1.5), `yaw_pwm` (1600), `turn_sec` (4.8), `pause_sec` (2.0) |
| `depthHoldTest` | ALT_HOLD, arm, then our depth PID holds `target_depth` until Ctrl+C | `target_depth` (-1.0), `skip_fcu` (false) |

`depthHold`, `forward` and `forwardTurnBack` share the start and the end
(`missions/common.py`), with these parameters:

| Parameter (default) | |
| :-- | :-- |
| `start_delay_sec` (0.0) | wait **disarmed** first: e.g. 120 with `./bs detach`, to unplug and put the vehicle in the water |
| `target_depth` (-0.3) | after arming go to this depth (metres, negative = below the surface), **from above or below**; within 0.1 m the Pixhawk holds it |
| `surface_depth` (-0.2) | at the end go up until at least this shallow, then disarm: it floats up the rest. Not 0: the depth sensor stays below the waterline while floating |
| `depth_timeout_sec` (60.0) | each depth change: not there in time, the mission fails (and is disarmed) |
| `dive_pwm` (1410), `surface_pwm` (1590) | speed of going down / up |

In ALT_HOLD the heave channel is a climb rate with a dead zone around 1500
(THR_DZ): only the part beyond it moves the vehicle, so a little further from
1500 is a lot faster. Does not move: `dive_pwm:=1400` / `surface_pwm:=1600`.

**Depth = the Bar30's pressure**, read by the mission itself (MAVLink
`SCALED_PRESSURE2` from mavros' raw stream `/uas1/mavlink_source`), not
`/mavros/vfr_hud`: ArduSub's VFR_HUD altitude has the EKF origin altitude in it
(and is just 0 without an EKF origin). `/mavros/imu/static_pressure` is not it
either: that is `SCALED_PRESSURE`, baro 0 = the Pixhawk's internal baro.
Zero is set at the start of every mission (`Zero depth` step, ~1 s), so **start
the mission with the vehicle out of the water or floating, disarmed**. The
timeline then shows `surface reads ... m -> now 0.00 m`.

Check which baro is the Bar30 once, in QGroundControl (Analyze Tools ->
MAVLink Inspector): `SCALED_PRESSURE2` `press_abs` should go up ~100 hPa per
metre when the vehicle (or just the sensor) goes under water. If it is
`SCALED_PRESSURE` or `SCALED_PRESSURE3` instead, pass it to the mission:
`-p depth_pressure_msg:=SCALED_PRESSURE3`. Salt water: `-p water_density:=1025.0`.

The mission logs `depth now ... m, target ... m` before each depth change. No
depth at all for 5 s: the mission fails (`no depth ... no Bar30 pressure`).

`forwardTurnBack` is the reference for writing a new mission (`run_mission` +
`missions/common.py`, see `docs/bs.md`). It switches to ALT_HOLD, checks that the
Pixhawk really is in ALT_HOLD (if not, e.g. no depth sensor, the mission fails
before the thrusters move), arms, moves, stops, disarms. Moves are
**time-based** (a fixed PWM for a fixed time), so they need tuning at the pool.
Change a parameter without touching the code:

```bash
./bs mission forwardTurnBack --ros-args -p turn_sec:=3.5            # turned too far
./bs mission forwardTurnBack --ros-args -p forward_sec:=3.0 -p pause_sec:=1.0
./bs mission depthHold --ros-args -p hold_sec:=60.0 -p target_depth:=-0.5
./bs mission depthHoldTest --ros-args -p target_depth:=-0.5
```

The values used are written at the top of the mission's log (`Parameters: ...`)
and in `info.txt` (`command`).

Which way 1600 turns or moves the vehicle is **not confirmed yet**. If it goes the
wrong way, use the other side of 1500 (1400 instead of 1600).

### Running without the laptop (`./bs detach`)

```bash
./bs detach forward --ros-args -p start_delay_sec:=120   # waits until it runs, then returns
```

Set `start_delay_sec`: without it the vehicle arms and dives right away.

`./bs detach` works for any mission: the mission keeps running when SSH drops
(with `./bs mission` a lost terminal stops it). Nobody can press Ctrl+C in the
water: the person at the vehicle stops it with the **kill switch**; back on the
cable, `./bs disarm` / `./bs stop`. Results: `./bs logs` afterwards.

---

## All commands

| Command | What it does |
| :-- | :-- |
| `./bs start` | Start the stack (no mission). Shows each step, waits until ready. |
| `./bs sim` | The same, against the simulation (ArduSub SITL in Gazebo), see [Simulation](#simulation-bs-sim). |
| `./bs test` | Check the whole chain step by step. **Thrusters spin.** Options: `--step 50`, `--seconds 3` |
| `./bs mission <name>` | Run a mission once, with full logs. Ctrl+C = stop it safely. Parameters: `--ros-args -p name:=value` |
| `./bs detach <name>` | The same in the background: keeps running after the laptop is unplugged. |
| `./bs stop` | Disarm and stop everything. |
| `./bs disarm` | **Emergency**: disarm + all thrusters 1500. |
| `./bs status` | Pixhawk connected? Armed? Mode, thrusters, battery, nodes, last events. |
| `./bs arm` | Arm. The answer comes from the Pixhawk. |
| `./bs althold` | Mode ALT_HOLD (hold depth). |
| `./bs mode <MODE>` | Any mode: `MANUAL`, `STABILIZE`, `ALT_HOLD`, ... |
| `./bs pwm <axis> <value>` | One axis, 1100-1900, 1500 = stop. |
| `./bs neutral` | All thrusters 1500. |
| `./bs missions` | List the missions. |
| `./bs logs` | Mission runs of the session and their result. |
| `./bs logs -f` | Follow the session log live (Ctrl+C to quit). |
| `./bs restart` | Stop + start (e.g. after `git pull`), in the same mode (`sim` stays `sim`). |
| `./bs shell` | A shell inside the container: plan B, see below. |
| `./bs help` | This list, short. |

---

## Logs

Everything from `./bs start` to `./bs stop` is one **session**, in `logs/`
(a simulation session, `./bs sim`, has `_sim` at the end of the folder name):

```
logs/2026-11-24_01-11-16/
├── session_info.txt                  when, which Pi, which git commit, changed files
├── timeline.log                      everything that happened, in order
└── 01_01-31-07_forwardTurnBack/      one folder per mission run
    ├── info.txt                      result, times, safety stop, git commit
    ├── console.log                   everything the mission printed
    ├── bag/                          recording of all topics (no camera images)
    ├── bag_record.log
    ├── ros_log/                      ROS log files of the mission
    └── git_diff.patch                only if the code had uncommitted changes
```

### `timeline.log`: what happened, in order

The most useful file. Every line is one event, from all programs together:

```
01:11:36.802  =====  START bench test (./bs test)  =====
01:11:39.141  STATE  ARMED
01:11:39.432  RC     surge released -> 1600
01:11:41.532  RC     surge 1600 -> 1500, sway released -> 1600
01:11:52.562  STATE  mode MANUAL -> ALT_HOLD
01:11:54.637  STATE  DISARMED
01:11:54.638  =====  END bench test: 12/12 OK  =====
01:31:10.330  =====  START mission 01 forwardTurnBack (git 4e95764)  =====
01:31:10.746  INFO   [forward_turn_back_node] Parameters: surge_pwm=1600, forward_sec=1.5, ...
01:31:15.754  STATE  mode MANUAL -> ALT_HOLD
01:31:15.825  INFO   [forward_turn_back_node] [tree] Confirm ALT_HOLD: RUNNING -> SUCCESS (Pixhawk in ALT_HOLD)
01:31:16.753  STATE  ARMED
01:31:17.527  INFO   [forward_turn_back_node] [tree] Swim Forward: RUNNING -> SUCCESS
01:31:18.151  RC     yaw 1500 -> 1600
01:31:19.226  INFO   [forward_turn_back_node] [tree] Turn 180: RUNNING -> SUCCESS
01:31:22.869  STATE  DISARMED
01:31:22.877  =====  END mission 01 forwardTurnBack: OK (12.5 s)  =====
```

When a mission fails, the line with `FAILURE` says which step and why:

```
01:30:29.384  ERROR  [forward_turn_back_node] [tree] Confirm ALT_HOLD: RUNNING -> FAILURE (Pixhawk still in MANUAL after 5 s, not ALT_HOLD)
```

| Kind | Meaning |
| :-- | :-- |
| `=====` | Start / end of the session, a test or a mission |
| `STATE` | Pixhawk: connected / disconnected, armed / disarmed, mode |
| `RC` | Thruster commands per axis (only changes). `released` = no command |
| `INFO` `WARN` `ERROR` | A message of a program, `[name]` = which one. `[tree]` lines = mission steps. Messages from the Pixhawk itself (e.g. why it refused to arm) appear here too, from `mavros` |

Follow it live in a second terminal: `./bs logs -f`.

### Mission results (`info.txt`, `./bs logs`)

| Result | Meaning |
| :-- | :-- |
| `OK` | All steps done |
| `FAILED: a step of the mission failed` | A step failed, the mission stopped there. Which one and why: the `FAILURE` line in `timeline.log` |
| `FAILED: setup (services missing)` | The mission could not start: a part of the stack is not running. `./bs status`, `./bs restart` |
| `FAILED (exit code N, see console.log)` | The mission program crashed: the error is in `console.log` |
| `INTERRUPTED (Ctrl+C)` | Stopped with Ctrl+C |
| `KILLED` | Killed (e.g. Ctrl+C twice) |

`safe_stop` in `info.txt` says whether the disarm at the end was confirmed.

### Copy logs to a laptop

```bash
scp -r <user>@<pi-address>:<repo>/logs/2026-11-24_01-11-16 .
```

The `bag/` folder opens in PlotJuggler or Foxglove (`.mcap` file), or replays with
`ros2 bag play bag/`.

---

## Troubleshooting

| You see | Do this |
| :-- | :-- |
| `No Pixhawk. Check its power and the wires to the Pi pins` | Check that the Pixhawk is powered and its TELEM wires reach the Pi pins (TX↔RX crossed). `ls /dev/ttyAMA0` must exist. Then `./bs stop && ./bs start`. |
| `No MAVLink from ArduSub SITL` (`./bs sim`) | In `bs_sim`, `run_ardusub.sh` must be at the `MANUAL>` prompt. Then `./bs stop && ./bs sim`. |
| `UDP port 14550 is already in use` (`./bs sim`) | Another mavros listens there, e.g. a `ros2 launch ... governer.launch.py` in the dev container. Stop it. |
| `The code does not build` | Someone pushed broken code, or you have local changes: `git status`, `git pull`. Full log: `docker logs bluespark_bench`. |
| `The stack is not running` | `./bs start` |
| `Already running` after `./bs start` | Fine, it is already up. To start fresh: `./bs restart`. |
| Test step `Arm` FAIL | The Pixhawk refused. The reason is in the log: `./bs logs -f` or `timeline.log` (lines from `mavros`, e.g. PreArm ...). |
| Test step `Mode ALT_HOLD` FAIL, or a mission fails at `Confirm ALT_HOLD` | The Pixhawk refuses ALT_HOLD: it needs a working depth sensor. Check it in QGroundControl. |
| The vehicle turns / moves the wrong way in a mission | Use the other side of 1500 for that parameter, see [Test missions](#test-missions). |
| `... NOT seen on /mavros/rc/override` | The thruster commands do not reach the Pixhawk: `./bs status`, then `./bs restart`. |
| `Stack nodes running` FAIL | A program of the stack died: `./bs restart`. |
| A mission must be stopped now | Ctrl+C. Again Ctrl+C if it does not stop. Then check `./bs status`. |
| Thrusters keep spinning after something went wrong | `./bs disarm`. If that fails: kill switch. |
| `permission denied` from docker | Your user is not in the `docker` group: `sudo usermod -aG docker $USER`, log out and in. |
| Cannot delete files in `logs/` | Some are created by the container: `sudo rm -rf logs/<session>`. |

---

## Plan B: by hand

If `./bs` itself is in the way, everything still works by hand inside the container:

```bash
./bs shell                    # or: docker exec -it bluespark_bench bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 topic echo /mavros/state --once
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: false}"   # disarm
ros2 service call /control/set_surge bluespark_interfaces/srv/SetRCOverride "{pwm_value: 1600}"
ros2 run bluespark_bringup vehicle status        # the same tools ./bs uses
ros2 run bluespark_bringup mission_runner forwardTurnBack
```

Without `./bs` at all: `docker compose --profile bench up -d` /
`docker compose --profile bench down` (no session logs then).

---

## What `./bs` is not

- **Not production.** It uses the `bench` profile of `compose.yaml` (stack without a mission).
  The production setup (profile `prod`, `run_governer.sh`) is untouched.
- **No cameras.** Governer only.
