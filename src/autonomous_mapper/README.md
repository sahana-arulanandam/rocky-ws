# autonomous_mapper

Autonomous 2D mapping for the Rocky robot (ROS 2 Jazzy, Nav2, SLAM Toolbox), validated in
Gazebo Harmonic simulation.

The robot explores an unknown building by itself, in one of two modes:

* **global**: frontier exploration over the whole map; the next goal is always the best
  reachable frontier, wherever it is.
* **room**: the map is split into rooms at doorways, and the robot finishes one room before
  moving to the next. Each room ends as COMPLETED, PARTIALLY_EXPLORED or INACCESSIBLE.

When nothing reachable is left to explore, the robot verifies the result. Optionally it then
drives back to its start pose. It stops and waits for the operator to inspect the map in RViz.
The operator approves the map (or rejects it to keep exploring, or cancels) and gives it a
name. The Jetson saves the map, and the laptop copies it with SHA-256 verification. Existing
maps are never overwritten.

---------------------------------------------------------------------------------------------

## 1. Machines and responsibilities

| Machine | Container | Runs |
|---|---|---|
| Laptop | `ros2_jazzy_hmi` | Gazebo simulation, RViz, the operator console (`mission_cli`), the laptop copy of saved maps |
| Jetson Orin Nano (`amr@192.168.169.4`) | `rocky_jazzy` | Laser self-filter, SLAM Toolbox, Nav2, map saver, `exploration_server`, `map_transfer_server` |

Both machines use the workspace `/root/autonomous_mapper/rocky_ws`, `ROS_DOMAIN_ID=34` and
Fast DDS. Source the environment in every terminal on both machines:

```bash
source /root/autonomous_mapper/rocky_ws/env.sh
```

Maps are saved on the Jetson in `/root/autonomous_mapper/rocky_ws/maps/<name>/`. The laptop
copy goes to the same path in the laptop container.

## 2. Build (once per machine, and after changing the interfaces)

```bash
cd /root/autonomous_mapper/rocky_ws
colcon build --symlink-install
source env.sh
```

On the Jetson only these packages are needed:
`--packages-select autonomous_mapper_interfaces autonomous_mapper rosbot_description`.
With `--symlink-install`, edits to Python files and YAML configs take effect without a rebuild.
New files (worlds, launch files) and interface changes do need a rebuild.

Extra apt package used on the laptop: `ros-jazzy-topic-tools` (throttles `/clock` and
`/joint_states`).

## 3. Running a mission

**Laptop, terminal 1: simulation and RViz**

```bash
ros2 launch autonomous_mapper sim.launch.py                      # hospital world, Gazebo GUI + RViz
ros2 launch autonomous_mapper sim.launch.py world:=rooms         # six-room test world
ros2 launch autonomous_mapper sim.launch.py headless:=true       # no Gazebo window (saves RAM/CPU)
```

`sim.launch.py` already includes RViz (`rviz:=false` to skip it). RViz alone is
`ros2 launch autonomous_mapper operator.launch.py`.

**Jetson, terminal 2: mapping stack**

```bash
ros2 launch autonomous_mapper mapping.launch.py mode:=global                      # starts exploring at once
ros2 launch autonomous_mapper mapping.launch.py mode:=room return_to_start:=true
ros2 launch autonomous_mapper mapping.launch.py start_mission:=false              # wait for the console
```

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `global` | `global` or `room` |
| `start_mission` | `true` | `false` = stack comes up idle; start from the console |
| `return_to_start` | `false` | drive back to the start pose after exploring |
| `use_sim_time` | `true` | `false` on the real robot |
| `params_file` | `config/exploration.yaml` | exploration parameters |
| `nav2_params` | `config/nav2_exploration.yaml` | Nav2 parameters |
| `slam_params` | `config/slam_mapping.yaml` | SLAM Toolbox parameters |
| `log_level` | `warn` | log level of the Nav2 / SLAM nodes |

When the mission is finished (DONE) or cancelled, the whole Jetson stack shuts itself down
after 5 s (parameter `shutdown_when_done`).

**Laptop, terminal 3: operator console**

```bash
ros2 run autonomous_mapper mission_cli                  # interactive
ros2 run autonomous_mapper mission_cli status           # one-shot commands also work
```

```
start [global|room] [--return] [--no-spin] [--max <seconds>]   start a mapping mission
pause | resume | stop            control a running mission (stop keeps the map for review)
status                           print the full status
approve                          accept the map shown in RViz (then you are asked for a name)
reject                           reject the map and continue exploring
cancel                           reject the map and end the mission without saving
save <name>                      save the approved map under <name>
fetch <name>                     copy a saved map from the Jetson to this laptop
maps                             list maps saved on the Jetson
skip                             finish without copying the map to the laptop
```

### Typical session

1. Start the simulation, then the Jetson stack (`start_mission:=false`), then the console.
2. `start room --return`. The robot spins once and explores. The console prints each state
   change and room transition.
3. When exploration ends, the console prints the report:
   - outcome and its reason;
   - explored area, boundary closure and distance travelled;
   - goals sent, succeeded and failed;
   - the room list;
   - the unexplored regions with their cause;
   - the return-to-start status.

   Meanwhile the robot stands still: Nav2 is paused and SLAM is paused, but `/map` stays
   available.
4. Inspect the map in RViz.
   - `reject` resumes exploration. Temporary blacklists are cleared, and the mission ends
     again normally.
   - `cancel` ends the mission without saving.
   - `approve` accepts the map.
5. `save hospital_floor1`. The Jetson writes the map, and the console then fetches and
   verifies it automatically.
   - Saving before approval is refused.
   - Invalid names (spaces, `/`, more than 64 characters) are refused.
   - Existing names are refused with a suggested free name (for example `hospital_floor1_002`).
6. The mission ends with DONE and the Jetson stack shuts down.

### What gets saved

```
maps/<name>/
  map.pgm, map.yaml           occupancy map (trinary, 0.05 m), loadable by nav2 map_server
  posegraph.data/.posegraph   SLAM Toolbox pose graph (to continue mapping or localise later)
  metadata.yaml               mission report + SHA-256 and size of every file
```

The map is first written to `maps/.<name>.partial/`. It is then checked: the image size must
match the live map and the YAML must be complete. Only then is the directory renamed to
`maps/<name>/`, so a half-written map never carries a final name. The laptop copy is also
assembled in a `.partial` directory, and only renamed after every checksum matches.

## 4. Mission states and outcomes

```
IDLE -> PREFLIGHT -> INITIAL_OBSERVATION -> EXPLORING <-> PAUSED
     -> VERIFYING_COMPLETION -> [RETURNING_TO_START] -> STOPPING -> AWAITING_REVIEW
     -> (reject: back to EXPLORING) | (cancel: CANCELLED)
     -> AWAITING_FILENAME -> SAVING -> AWAITING_TRANSFER -> DONE
```

| Outcome | Meaning |
|---|---|
| `FULLY_EXPLORED` | no frontier left, the map outline is closed (`full_closure_ratio`, 95 %) |
| `PARTIALLY_EXPLORED` | stopped by the operator or time limit, or rooms only partly done, or outline not closed |
| `INACCESSIBLE_REGIONS_REMAIN` | unknown space remains that the robot cannot reach (e.g. door too narrow); listed in the report |
| `EXPLORATION_FAILED` | preflight failed, sensor lost, or 6 consecutive navigation failures |

Room states: `UNEXPLORED`, `EXPLORING`, `COMPLETED`, `PARTIALLY_EXPLORED` (entered but
something could not be finished), and `INACCESSIBLE`. A room is INACCESSIBLE when its free
space lies outside the region the robot can reach with its footprint.

Return to start reports `REACHED` or `FAILED` (with the remaining distance). The return is not
attempted after `EXPLORATION_FAILED`.

## 5. How it works

### Frontier pipeline (`core/frontiers.py`, NumPy + OpenCV, about 10 ms on the hospital map)

1. Classify cells as free, unknown or occupied. Remove unknown specks and thin ray-gap streaks,
   so a lidar gap between rays is not a frontier.
2. Compute the obstacle-clearance distance transform. **Reachable region** = free cells with
   clearance ≥ `robot_radius` + `safety_margin`, connected to the robot.
3. **Accessible band** = geodesic dilation of the reachable region through free space. Frontier
   cells in the band are explorable. Frontiers outside it (seen through gaps the robot cannot
   pass) are reported as inaccessible, provided they border at least 1 m² of free space.
   Smaller ones are ray leaks.
4. Cluster and split frontiers into segments of at most 2 m.
5. Pick a goal for each segment: a reachable cell about 0.45 m back from the frontier, with at
   least `goal_clearance_m` (0.50 m) clearance. That covers the footprint's turning radius
   (0.354 m) plus Nav2's goal tolerance (0.15 m), so the robot can turn wherever it stops.
   **A frontier without such a cell has no goal.** The robot never drives into a slot it could
   not turn out of.
6. Compute the information gain: unknown area connected to the frontier within the sensor disc
   (occlusion-aware).

### Target selection

Every frontier is scored on:

- efficiency (gain per travel time);
- gain;
- distance;
- obstacle proximity;
- path difficulty;
- previous failures;
- a small bonus for keeping the current target.

The best 5 are verified with the Nav2 planner (`ComputePathToPose`) and the best verified one
wins. If no path is found, the global costmap is cleared and the planning retried once, because
stale obstacle marks can hide a real path.

### Room segmentation (`core/rooms.py`)

1. Erode free space by half `max_door_width_m` (via the distance transform), so doorways
   disappear. The remaining blobs are room seeds.
2. Grow the seeds back with a wavefront and merge fragments smaller than `min_room_area_m2`.
3. Accessible and inaccessible space are segmented separately.
4. Room IDs persist across map updates by overlap matching. COMPLETED rooms are frozen.
5. In room mode, candidates are limited to the active room. Interior frontiers come before
   doorway frontiers.
6. A room is finished after `room_stable_cycles` cycles without a candidate, or after
   `room_timeout_s`.
7. A finished room that shows new frontiers is reopened, at most `room_max_attempts` times.

### Failure handling

- Per-goal watchdog:
  - no robot movement of `progress_epsilon_m` within `no_progress_timeout_s`;
  - a time limit of factor × path length / speed + base;
  - pre-emption when the target frontier disappears (the area was seen on the way);
  - **goal re-validation**: on every map update while driving, the clearance at the goal is
    recomputed. If newly seen obstacles leave too little room to turn there (for example
    furniture beside a wall, invisible when the goal was chosen), the goal is abandoned before
    the robot drives in. A new goal is chosen, and this is not counted as a failure.
- Blacklist: a goal failure is counted; the second failure makes it temporary (TTL); after the
  final sweep it becomes permanent.
- Recovery escalates with consecutive failures:
  - 2: clear costmaps, back off and spin;
  - 4: back up and return to the last good position;
  - 6: `EXPLORATION_FAILED`.
- Completion check:
  - up to 2 final sweeps (release the temporary blacklist, spin);
  - then the map must be stable for `completion_stable_cycles` cycles and
    `completion_stable_time_s` seconds before the outcome is classified.
- Laser timeout (3 s): the mission pauses and holds. If the laser is gone for longer than
  `health_timeout_s`, the mission ends as `EXPLORATION_FAILED`.
- Whenever motion is halted, a zero velocity is commanded explicitly. A deactivated Nav2 stops
  publishing, and a base driver without a command timeout would otherwise keep executing the
  last command.

### Process layout (CPU on the Jetson)

`exploration_server` keeps high-rate inputs (TF, scan, map) and the Nav2 action clients on
three small helper nodes, each with its own single-threaded executor. That keeps the rclpy
wait-set overhead off the main node. Measured: about 20–33 % of one core, about 205 MB RSS.

### Interfaces (`autonomous_mapper_interfaces`)

| Name | Type | Purpose |
|---|---|---|
| `/autonomous_mapper/explore` | action `ExploreMap` | start a mission (mode, return, spin, time limit); feedback = status |
| `/autonomous_mapper/status` | msg `MissionStatus` (latched, 1 Hz) | state, counters, rooms, outcome, saved map |
| `/autonomous_mapper/pause`, `resume`, `stop`, `skip_transfer` | `std_srvs/Trigger` | operator control |
| `/autonomous_mapper/review_map` | srv `ReviewMap` | APPROVE / RESUME / CANCEL |
| `/autonomous_mapper/save_map` | srv `SaveNamedMap` | save the approved map (errors: WRONG_STATE, NAME_INVALID, NAME_EXISTS, SAVE_FAILED) |
| `/autonomous_mapper/list_map_files`, `get_map_chunk`, `confirm_transfer` | srv | laptop pulls a map in 256 KB chunks |
| `/autonomous_mapper/frontiers`, `rooms` | MarkerArray | RViz: frontiers by status, room labels by state, doorways |
| `/autonomous_mapper/room_grid` | OccupancyGrid | RViz: room segmentation |
| `/autonomous_mapper/current_goal`, `status_text` | PoseStamped / Marker | RViz |

Frontier colours in RViz:

- green: eligible;
- magenta: selected;
- red: blacklisted;
- orange: unreachable / no safe goal;
- blue: deferred (another room);
- grey: too small.

## 6. Parameters (`config/exploration.yaml`)

The most relevant ones; every value in `DEFAULTS` of `exploration_server.py` can be set.

| Parameter | Default | Notes |
|---|---|---|
| `robot_radius` | 0.28 | passage clearance: half the robot width (0.238 m) plus margin; with `safety_margin_m`, gaps narrower than about 0.66 m (as mapped) count as impassable |
| `goal_clearance_m` | 0.50 | clearance required at a goal: turning radius 0.354 + goal tolerance 0.15 |
| `safety_margin_m` | 0.05 | added to `robot_radius` for reachability |
| `preferred_clearance_m` | 0.50 | goals and paths closer than this to obstacles are penalised |
| `min_frontier_length_m` / `max_frontier_length_m` | 0.30 / 2.0 | cluster size limits |
| `min_gain_m2` | 0.20 | ignore frontiers with less unknown area behind them |
| `significant_gain_m2` | 1.0 | leftovers below this do not count as unexplored regions |
| `min_inaccessible_area_m2` | 1.0 | smaller unreachable free pockets are ray leaks |
| `planner_candidates` | 5 | frontiers verified with the planner per cycle |
| `no_progress_timeout_s` | 25 | goal aborted if the robot has not moved `progress_epsilon_m` (0.25 m) |
| `max_attempts_per_frontier` | 2 | failures before a frontier is blacklisted |
| `blacklist_ttl_s` | 120 | temporary blacklist lifetime |
| `max_consecutive_failures` | 6 | then `EXPLORATION_FAILED` |
| `completion_stable_cycles` / `_time_s` | 5 / 10 | map stability required before finishing |
| `full_closure_ratio` | 0.95 | outline closure needed for `FULLY_EXPLORED` |
| `max_door_width_m` | 1.10 | wider openings do not split rooms |
| `min_room_area_m2` | 1.5 | smaller regions are merged into a neighbour |
| `room_priority` | `nearest_first` | or `largest_gain_first` |
| `room_timeout_s` / `room_max_attempts` | 600 / 3 | per room |
| `return_to_doorway` | false | drive to the doorway after finishing a room |
| `max_mission_duration_s` | 0 | 0 = unlimited |
| `shutdown_when_done` | true | stop the Jetson stack after DONE / CANCELLED |
| `maps_root` | `/root/autonomous_mapper/rocky_ws/maps` | |

### Nav2 configuration (`config/nav2_exploration.yaml`)

Derived from `rosbot_nav2_bringup/params/nav2_params.yaml`. The header comment lists every
difference. The important ones:

- **True rectangular footprint** `±0.245 × ±0.25 m` (`rocky.xacro`: body 0.466 × 0.322 m,
  wheels out to ±0.238 m). The former `robot_radius: 0.28` circle let the corners (0.333 m)
  hit walls when turning in tight spots.
- **Regulated Pure Pursuit** controller (rotate to heading, then track). DWB oscillated in place
  under doorways.
- Global costmap inflation: radius 0.7, `cost_scaling_factor` 2.0. Narrow gaps cost more, so
  the planner prefers a detour to squeezing between furniture and a wall. (Footprint padding on
  the global costmap was tried and rejected: it closed SLAM-thickened doorways, and the planner
  could no longer plan out of tight spots.)
- Goal checker xy tolerance 0.15 m. Behaviours look ahead 1.0 s (`simulate_ahead_time`), so a
  short, slow back-off is not refused in tight spots.
- Planner `allow_unknown: false`, so a planned path means the goal is really reachable.
- Collision monitor: only the footprint "approach" polygon, 1.0 s look-ahead,
  `base_shift_correction` off. Blocking TF waits in its callback had starved its bond
  heartbeat, and the lifecycle manager then shut Nav2 down.
- Inflation 0.6 m, `cost_scaling_factor` 3.0 (paths keep to the middle of doorways); obstacles
  marked from 0 m.

### Simulation fixes in `rosbot_description` (`rocky.xacro` untouched)

- `rosbot.gazebo`: `wheel_separation` changed from 0.31 to 0.388, calibrated against Gazebo
  ground truth (odometry/true yaw ratio 0.999). The old value made the odometry heading wrong.
- `launch/gazebo.launch.py`: `/clock` throttled to about 95 Hz and `/joint_states` to 20 Hz
  before they reach the network. This greatly reduces DDS load on the Jetson. Spawn pose and
  world are arguments.
- Laser self-filter box ±0.12 m (`config/laser_filter.yaml`). ±0.30 m hid real obstacles near
  the robot.

## 7. Test worlds

- `hospital`: from `rosbot_description`, about 216 m² reachable; spawn at (-6, 0).
- `rooms` (`worlds/rooms.sdf`, regenerate with `worlds/generate_rooms_world.py`):
  - a 16 × 10 m floor with a corridor and three rooms on each side;
  - doors 1.0 m and 0.9 m wide, except the south-east room, whose 0.45 m opening the robot
    cannot pass (it must be reported INACCESSIBLE);
  - three boxes as furniture;
  - spawn at (1, 5).

## 8. Results in simulation

All with the stack on the Jetson and the simulation on the laptop.

| Run (final configuration) | Result |
|---|---|
| Hospital, global mode, return to start, with a pause/resume mid-run | `FULLY_EXPLORED`: 216.2 m², 98 % outline closure, 17 goals (16 reached, 1 frontier still visible, **0 failed**), 67 m driven, 372 s including a 20 s pause; robot stationary while paused; returned to start |
| Hospital, global mode (previous run) | `FULLY_EXPLORED` 216.5 m², 98 %; reject → re-explore → ends again correctly; approve; saved as `hospital_global`, transferred, SHA-256 verified; stack shut itself down |
| Rooms world, room mode, return to start | all 6 reachable rooms `COMPLETED`; the 0.45 m-door room `INACCESSIBLE`; outcome `INACCESSIBLE_REGIONS_REMAIN` (the one leftover region lies inside that room); 22 goals, 1 failed, 3 abandoned safely when furniture appeared; 134 m²; returned to start; saved as `rooms_room_mode_002` after `rooms_room_mode` was refused (exists) |
| Rooms world, room mode (earlier run) | 6 rooms `COMPLETED` + 1 `INACCESSIBLE`, 17/17 goals, returned to within 0.23 m of the true start pose (Gazebo ground truth) |
| Operator flows | save before approval refused; invalid name refused; existing name refused with a suggestion; `stop` mid-run → `PARTIALLY_EXPLORED` ("stopped by the operator") → review; `cancel` → nothing saved, stack shuts down; `skip` → map stays on the Jetson only; during review Nav2 is inactive and SLAM paused |

## 9. Known limitations

- Rooms are geometric (constrictions narrower than `max_door_width_m`), not semantic. Open-plan
  areas joined by wide openings form one room.
- A space narrower than about 1.0 m (twice `goal_clearance_m`) never receives a goal. Its
  frontier is reported as "no safe reachable goal" instead of being driven into. Corridors of
  1.2 m and more are fine.
- `fetch` needs the map transfer server, which is part of the Jetson stack. After `skip` (or once
  the stack has shut down), copy a map later by starting the stack with `start_mission:=false`
  and running `mission_cli fetch <name>`.
- The information gain counts unknown space behind walls the robot has not seen yet. Small
  unseen gaps at the end of narrow slots can therefore appear as unexplored regions of a few
  m².
- The Gazebo diff-drive plugin keeps executing the last velocity command if nothing else is
  published. The exploration server sends zero velocity whenever it halts, but any other
  process stopping mid-command has the same effect. Real base drivers normally have a command
  timeout.
- Developed and validated in simulation only; for the real robot set `use_sim_time:=false` and
  re-check the laser filter, footprint and speeds.

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `lifecycle_manager_navigation: CRITICAL FAILURE: SERVER <node> IS DOWN after not receiving a heartbeat`, a different node each time; goals then `rejected`; `velocity_smoother` never publishes | Stale Fast DDS shared-memory segments from processes that were killed (`kill -9`), which breaks communication between processes on the Jetson. Stop the stack and run `fastdds shm clean` in the container, then start again. A normal shutdown (Ctrl-C, or the automatic one after DONE/CANCELLED) does not leave stale segments. |
| `ros2 node list` shows a node twice / "more than one action server" warnings | A previous stack is still running somewhere on domain 34 (for example on the other machine, or an orphaned process). Stop it before starting a new one. |
| Preflight fails: `missing: map, laser scan, TF` | The simulation is not running, or the laptop and Jetson cannot reach each other (`ping 192.168.169.4`; both must use `ROS_DOMAIN_ID=34`, i.e. `source env.sh`). |
| Console: `service ... is not available` | The stack is not running, or discovery has not finished yet; the console waits up to 10 s. |
| Robot keeps moving after Nav2 was stopped by hand (simulation) | The Gazebo diff-drive keeps the last command; publish a zero `TwistStamped` on `/cmd_vel`. The exploration server does this itself whenever it halts. |
