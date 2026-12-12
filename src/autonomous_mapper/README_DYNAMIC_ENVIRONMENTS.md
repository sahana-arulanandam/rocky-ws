# autonomous_mapper: cluttered and dynamic environments (pass 2)

This document covers the second development pass. It extends the system described in
`README.md` from static demo rooms to environments that look like real buildings:

- dense furniture (desks, chairs and tables whose legs are all a 2D lidar sees, shelves, crates);
- narrow gaps;
- **people walking around** while the robot maps.

`README.md` is unchanged and still describes the architecture, the operator workflow and the
first-pass results. Where the two documents differ (parameters, planner details, outcome
wording), **this document is the current state**. Everything was tested in Gazebo with the
mapping stack on the Jetson, as before.

---------------------------------------------------------------------------------------------

## 1. Summary

| | Pass-1 system in the cluttered world | Final pass-2 system |
|---|---|---|
| Area mapped (share of the true free space) | 57 %: the east half was never reached | **92.6–94.7 %** (93.7 % after ray-gap fill) |
| People traces left in the map ("ghost obstacles") | 0.245 m² in 35 clusters | **0.015–0.035 m²** |
| Chair legs (4 cm) in the map | 48 of 48 seen | **78–80 of 80** seen |
| Collisions with people | **1 contact** | **0** in all 9 measured runs after the baseline |
| Failed navigation goals | 3 of 10 | **0 of 31** (global), 2 of 40 (room mode) |
| Robot trapped in a slot / pinned | — | slots avoided; pinned robot frees itself |
| Map transfer, 30 MB | 6 min 14 s (78 KB/s) | **about 5 s (6–8 MB/s)** |
| Static worlds (regression) | hospital `FULLY_EXPLORED`, 6.2 min | hospital `FULLY_EXPLORED`, 6.3 min, 0 failures |

## 2. Running the cluttered world

```bash
# laptop: cluttered office + 5 walking people (+ RViz; headless:=true / rviz:=false as before)
ros2 launch autonomous_mapper sim.launch.py world:=clutter
ros2 launch autonomous_mapper sim.launch.py world:=clutter people:=false        # people stand still
ros2 launch autonomous_mapper sim.launch.py world:=clutter people_speed:=1.5    # faster walkers

# Jetson and operator console: exactly as in README.md
ros2 launch autonomous_mapper mapping.launch.py mode:=global return_to_start:=true
ros2 run autonomous_mapper mission_cli

# laptop, after saving a map: compare it with the ground truth of the world
ros2 run autonomous_mapper map_eval /root/autonomous_mapper/rocky_ws/maps/<name>
```

RViz shows the people as orange cylinders (display "People (simulation ground truth)", topic
`/sim/people`).

### The test world (`worlds/clutter.sdf`, 20 × 14 m)

`worlds/generate_clutter_world.py` generates three files: the world, the people's routes and
the ground truth. It also checks that every walking route is collision-free.

| Area | Content |
|---|---|
| Open-plan office (x 0–10, y 8–14) | two desk clusters (4 desks, 8 chairs with 4 cm legs), bins, cabinets, a pillar; open to the corridor over 4 m |
| Meeting room (x 10–15, y 8–14) | 2.4 m table, 6 chairs, cabinet, plant; 1.0 m door |
| Storage (x 15–20, y 8–14) | three 3 m shelves with 1.1 m aisles, crates, a **0.725 m slot** behind the shelf ends; 0.9 m door |
| Corridor (y 6–8) | bench (narrows it to 1.4 m), bin |
| Lobby (x 0–12, y 0–6) | sofas, pedestal tables with chairs, reception desk, plants; 3 m opening |
| Two offices (x 12–20, y 0–6) | desk, chair, cabinet / shelf, crate; 0.9 m doors |

The lidar plane is about 0.19 m above the floor. Table tops and chair seats are above it, so
only legs are visible, exactly as on the real robot.

The **people** (`worlds/clutter_people.yaml`) are 0.5 m cylinders walking at 0.3–0.6 m/s:

- one patrols the whole corridor;
- one loops through the lobby;
- one walks between the desks;
- one walks in the south-east office;
- one **stands in the meeting-room doorway for 15 s** and in the room for 10 s.

### Simulation tools (in `autonomous_mapper/sim/`; never used on the robot)

- `obstacle_mover`:
  - Walks the people with Gazebo's VelocityControl, using ground-truth poses from a
    PosePublisher on each person (and on the robot, added to `rosbot.gazebo`).
  - People yield to the robot. After 8 s they **step aside** (away from the robot, keep right),
    let it pass and carry on, and they wait for each other.
  - It writes safety statistics to `rocky_ws/log/people_stats.yaml`: the minimum distance
    between the robot's footprint rectangle and any person, near misses (< 0.30 m) and
    contacts.
- `map_eval`:
  - Aligns a saved map with the world's ground truth and reports **coverage**, **boundary
    recall** (real surfaces present in the map), **ghost obstacles** (occupied where nothing is),
    **missed obstacles** by type (chair legs, table legs, …) and wall error.
  - Writes `rocky_ws/log/eval_<map>.yaml` and `.png`:
    - white: mapped free;
    - light red: real free space not mapped;
    - black: obstacles found;
    - blue: obstacles not in the map;
    - magenta: ghosts.
  - Saved maps are never modified.

## 3. What was wrong, and what changed

Each item was found in a test run and verified in a later one. The run numbers refer to
section 6.

### 3.1 People in the map (SLAM)

| Problem | Change |
|---|---|
| People left traces in the SLAM map (baseline: 0.245 m², 35 clusters). The traces split the corridor in the reachability analysis, and the whole east half became "unreachable" | `slam_mapping.yaml`: `occupancy_threshold` from 0.10 to **0.20**. A cell is occupied only if at least 20 % of the rays reaching it were hits. A passing person is hit a few times and crossed many more times, so the trace is cleared. 0.30 also erased thin chair legs seen from far away (20 of 48 missing), so 0.20 is the compromise |
| Too few scans to clear traces and fill rooms | `minimum_travel_distance` / `minimum_travel_heading` from 0.3 to **0.2** |
| Rooms seen from far away are streaked with thin unknown ray gaps | Saved `map.pgm` gets **thin unknown ray gaps filled** (`fill_ray_gaps`). The untouched SLAM output is kept as `map_raw.pgm` / `map_raw.yaml`; both are checksummed in `metadata.yaml`, which records the number of cells filled |

### 3.2 Moving obstacles while navigating

The explorer now knows when a **person**, not the building, is in the way. It keeps the latest
raw scan and decodes it only when needed. Scan points near the robot that fall on cells the SLAM
map knows to be **free**, with no mapped obstacle within 0.25 m, mean that something moved
there.

| Situation | Behaviour |
|---|---|
| Stalled next to a person | the no-progress watchdog extends its patience (up to 45 s) instead of aborting |
| A goal fails while a person is (or was within 10 s) next to the robot | wait up to 12 s for the space to clear, then retry. **Not a failure, nothing blacklisted** (2 retries per goal) |
| A goal keeps being blocked by people | **deferred for 60 s** (up to 3 times): explore elsewhere first and come back. Deferrals never count towards blacklisting |
| Return to start blocked by a person | wait and retry (3 attempts) |
| A person stands in a far doorway | the global costmap marks obstacles only within **2.5 m** (it still clears to 6 m), so distant people do not block plans |
| Blacklisting | a location becomes **permanently** blocked only if its failures span at least **120 s**; a person standing in a doorway can no longer write off a room. Up to 4 final sweeps (30 s apart) re-check temporarily blocked goals |
| Approaching people | collision monitor `SlowdownAhead` zone: 40 % speed with anything within 0.55 m ahead of the bumper; scan timeout 0.5 s (0.2 s stopped the robot on late packets) |

### 3.3 Clutter: furniture, slots and tight spots

| Problem (run) | Change |
|---|---|
| `robot_radius: 0.28` circle in Nav2, but the robot's corners reach 0.333 m; it wedged itself beside a box | Nav2 uses the **true rectangle** `±0.245 × ±0.25 m` |
| DWB oscillated in place under doorways | **Regulated Pure Pursuit** controller (rotate to heading, then track) |
| Goals in pockets the robot cannot turn in | `goal_clearance_m` **0.50** (turning radius 0.354 + goal tolerance 0.15); goal tolerance 0.15 m |
| Furniture appears only when the robot gets close | **goal re-validation** while driving: on every map update, a goal that no longer has room to turn (or is surrounded by legs) is abandoned (not a failure) |
| Goals placed *under desks* (the map shows free space between the legs) | **furniture zones**: no goal with 3 or more leg-like obstacles (isolated blobs of 8 cells or fewer, after closing 0.1 m gaps so wall fragments do not count) within 0.8 m |
| Frontiers inside furniture zones or behind gaps have no goal next to them | **viewpoints**: such a frontier (at least 1 m² behind it) is observed from a safe, reachable cell up to 3.5 m away with a clear line of sight (the ray may pass one leg) |
| NavFn routes the robot through gaps it cannot turn in (the 0.725 m slot, crate gaps), where controller and collision monitor then refuse to move | the explorer checks every candidate path. If it passes closer than **0.32 m** to an obstacle (a gap under about 0.64 m as mapped), the goal is **set aside for 30 s** (not a failure). Global costmap: small planning margin `footprint_padding: 0.05`, inflation 0.7 m / scaling 2.0 |
| Robot **pinned** against a wall (footprint touching): every plan, spin and back-up refuses | **escape**: creep straight forward or backward, whichever the live scan shows freer, by at most 0.3 m at 6 cm/s, stopping 3 cm before anything. Used only when the scan shows an obstacle within 6 cm of the footprint |
| Planner reports the start pose occupied: every frontier "fails" and gets blacklisted | the start is treated as the problem: clear costmaps, wait for people, back off or escape. Nothing is blacklisted |
| Reachability seeded from the single safe region nearest the robot: in a doorway or next to a person, the whole building looked unreachable and the mission ended early | seeded from **every** safe region within 1 m that the robot can reach through free space. A **sanity guard** refuses to declare the end while under half the mapped free space looks reachable and big frontiers remain (looks around, re-checks up to 3 times) |
| Long tail: dozens of goals for pockets behind chair legs | `min_gain_m2` **0.5**. **Diminishing returns**: if the last 6 reached goals together revealed less than 3 m², exploration finishes (in room mode the current room finishes) |
| Mission aborted after 6 failures although the robot was moving fine | abort only if the robot stayed within **1.5 m** (net displacement) during the failure streak |
| Passage clearance for goals | `robot_radius` 0.30 (gaps under about 0.70 m as mapped are not passed for goals; 0.9 m doors map as about 0.8 m) |

### 3.4 Room mode in furnished rooms

| Problem | Change |
|---|---|
| Chair and table legs split rooms into many fragments; room IDs churned | segmentation **ignores isolated obstacles up to 0.1 m²** (legs, bins, poles); `min_room_area_m2` 4.0 |
| Finished rooms reopened for a single doorway sliver | reopen only for a **significant** new frontier (at least 1 m²) |
| Diminishing returns ended the whole mission | in room mode it finishes **the current room** and moves on |
| Unvisited rooms were reported COMPLETED at mission end | a room with significant frontiers never visited is **PARTIALLY_EXPLORED**; INACCESSIBLE is decided first (rooms the robot cannot enter may still be looked into from outside) |

### 3.5 Operations and reliability

| Problem | Change |
|---|---|
| Map transfer at 78 KB/s (30 MB in 6 min). Bulk data over DDS/UDP stalls because the Jetson's socket buffers are the Ubuntu default (212 KB): measured 1.17 M receive-buffer and 2.09 M send-buffer errors | `map_transfer_server` serves the files over a small **read-only HTTP endpoint** (`http_port` 8765, `http_bind` to restrict the interface). The console picks the fastest reachable Jetson address, downloads, verifies SHA-256 as before, and **falls back to the ROS chunk service** if HTTP is unreachable |
| A run started while Nav2 was not yet active: early plans failed and frontiers were blacklisted before Nav2 was up | preflight waits for the lifecycle manager to report Nav2 **active** |
| Nav2 occasionally hangs during start-up (a node waits forever for a lost DDS reply) | preflight timeout 150 s; if the lifecycle manager is idle and Nav2 still down after 60 s, Nav2 is started again once; otherwise a clear message says to restart the stack (see section 7) |
| Operator `stop` reported "RETURN TO START FAILED" | return is **SKIPPED** after an operator stop (`RETURN_SKIPPED=3` in the action result) |
| Leftover report | distinguishes regions that **could not be reached** from small regions **not visited (diminishing returns)** |

### 3.6 Tried and rejected

| Tried | Why not |
|---|---|
| SLAM `occupancy_threshold` 0.30 | erased thin chair legs seen from far away |
| Global footprint padding 0.08–0.12 m | closed SLAM-thickened doorways; the planner could not plan out of tight spots |
| Smac **Lattice** planner (full-footprint planning) | needs the exact final heading; took 2–5 s to fail on ordinary goals in confined rooms; frequent "start occupied" |
| DWB controller (pass 1) | oscillated in place under doorways |
| Many pipelined chunk requests over DDS | made transfers worse: replies lost to buffer overruns |

## 4. New and changed parameters (`config/exploration.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `robot_radius` | 0.30 | passage clearance for goals (half width 0.238 + margin) |
| `goal_clearance_m` | 0.50 | clearance at a goal: room to turn wherever the robot stops |
| `leg_max_cells` / `leg_radius_m` / `max_legs_near_goal` | 8 / 0.8 / 3 | furniture zones (0 = off) |
| `view_radius_m` / `view_max_hits` / `view_min_gain_m2` | 3.5 / 1 / 1.0 | viewpoint fallback (0 radius = off) |
| `min_path_clearance_m` / `tight_path_defer_s` | 0.32 / 30 | reject squeezing paths for a while |
| `min_gain_m2` | 0.5 | smallest frontier worth a goal |
| `dynamic_check_radius_m`, `dynamic_min_points` | 1.2, 4 | moving-obstacle detector |
| `dynamic_wait_s`, `dynamic_max_retries` | 12, 2 | wait and retry when a person blocks a goal |
| `dynamic_defer_s`, `dynamic_max_deferrals` | 60, 3 | set a goal aside when people keep blocking it |
| `dynamic_max_extension_s`, `dynamic_memory_s` | 45, 10 | extra patience; how long a seen person explains a failure |
| `blacklist_permanent_min_span_s` | 120 | failures must span this long to become permanent |
| `max_final_sweeps` / `final_sweep_interval_s` | 4 / 30 | extra end-of-mission re-checks while goals are temporarily blocked |
| `progress_window_goals` / `progress_min_m2` | 6 / 3.0 | diminishing returns (0 goals = off) |
| `stuck_distance_m` | 1.5 | abort on failures only if the robot stayed this close |
| `preflight_timeout_s` | 150 | start-up budget (Nav2 restart once after 60 s) |
| `min_room_area_m2` | 4.0 | room mode: smaller regions are merged |
| `fill_ray_gaps` | true | saved map clean-up (raw map kept) |
| `http_port` / `http_bind` | 8765 / 0.0.0.0 | map transfer server (0 = chunk service only) |

Nav2 (`config/nav2_exploration.yaml`, every change listed in its header):

- true footprint and `footprint_padding: 0.05` on the global costmap;
- Regulated Pure Pursuit controller;
- goal xy tolerance 0.15 m;
- global inflation 0.7 m with scaling 2.0;
- global obstacle marking up to 2.5 m;
- behaviours `simulate_ahead_time` 1.0 s;
- collision monitor `SlowdownAhead` zone and scan timeout 0.5 s.

SLAM (`config/slam_mapping.yaml`): `occupancy_threshold` 0.20 and travel thresholds 0.2.

## 5. Process notes for operators

- Start the simulation (or the robot drivers) **before** the Jetson stack. Preflight waits up to
  150 s for map, scan, TF and an active Nav2.
- `mission_cli fetch` uses HTTP (TCP port 8765 on the Jetson) when reachable, otherwise the ROS
  chunk service.
- Saved maps now contain `map.pgm`/`map.yaml` (ray gaps filled), `map_raw.pgm`/`map_raw.yaml`
  (untouched SLAM output), the pose graph and `metadata.yaml`. The metadata adds
  `dynamic_obstacle_waits`, `ray_gap_cells_filled` and the room / region report.

## 6. Test record (clutter world with 5 walking people, stack on the Jetson)

Coverage, recall, ghosts and missed obstacles are from `map_eval`; people statistics from
`obstacle_mover`.

| Run | Configuration | Result |
|---|---|---|
| baseline | pass-1 system, global | 363 s, `INACCESSIBLE_REGIONS_REMAIN`; never reached the east half. Coverage 57.4 %, recall 0.86, ghosts 0.245 m², missed chair legs 0/48. **1 contact**, 4 near misses. 3 of 10 goals failed |
| 2 | SLAM 0.30 + moving-obstacle waits | coverage 78.1 %, ghosts 0.008 m², but **20 of 48 chair legs erased**; 0 contacts; ended `EXPLORATION_FAILED` (6 failures under a desk) |
| 3 | SLAM 0.20 + furniture zones + abort-only-when-stuck | coverage 95.3 %, recall 0.90, ghosts 0.035 m², missed 4/80 chair legs; robot wedged in the storage slot (stopped) |
| 6 | + viewpoints, deferrals | coverage 94.0 %, ghosts 0.015 m², **0 of 108 legs missed**, 0 contacts; 21 min (long tail) |
| 14 | + squeeze check, escape | coverage 94.7 %, 79/80 chair legs, 1 of 32 goals failed, 8 moving-obstacle waits, 0 contacts |
| **15** | **final, global** | **785 s, 26 of 31 goals, 0 failed**, diminishing-returns finish, **returned to start**. Coverage 92.6 % (**93.7 %** after ray-gap fill), recall 0.91, ghosts 0.035 m², 78/80 chair legs, 28/28 table legs. **0 contacts**, 8 near misses, closest 0.08 m |
| **19** | **final, room mode** | 1165 s, 28 of 40 goals, 2 failed. Rooms: open area (diminishing returns) and meeting room PARTIALLY_EXPLORED, storage and one office COMPLETED, other office PARTIALLY_EXPLORED. Coverage 93.0 %, no missed obstacles, **0 contacts**, returned to start. Some SLAM drift in the south offices (ghosts 0.32 m², recall 0.80) after 151 m of driving |
| regression | hospital, global (static) | `FULLY_EXPLORED`, 217 m², 96 % closure, 379 s, 17 of 19 goals, **0 failed**, returned (pass 1: 372 s) |
| regression | rooms world, room mode (static) | 5 rooms COMPLETED, narrow-door room INACCESSIBLE, returned. 16.5 min, slower than pass 1 (7.75 min); the reopen threshold and room-state fixes made afterwards address the extra time |

Network: a laptop↔Jetson link monitor ran through all pass-2 tests (about 5.5 h,
`rocky_ws/log/netmon_session2.log`) and recorded **no dropouts**.

## 7. Known limitations and recommendations

- **Jetson socket buffers (recommended fix, outside this workspace).** The Jetson runs with the
  Ubuntu default limits `net.core.rmem_max = wmem_max = 212992`. Fast DDS then drops UDP
  packets: over a million errors were measured. Effects:
  - slow bulk data (now avoided with HTTP);
  - occasional collision-monitor stops on late scans;
  - in 3 of about 30 start-ups, a Nav2 node hanging in start-up on a lost reply.

  The standard ROS 2 remedy is a host setting on the Jetson, and preferably the laptop too:
  ```bash
  sudo sysctl -w net.core.rmem_max=8388608 net.core.wmem_max=8388608 \
                 net.core.rmem_default=4194304 net.core.wmem_default=4194304
  # persistent: put the same keys in /etc/sysctl.d/60-ros2-dds.conf
  ```
  This was **not** applied: it changes the host outside `rocky_ws`.
- **SLAM drift in long, busy missions.** Room-mode missions drive about twice as far as global
  ones. In one run, scan matching in the large, feature-poor lobby while a person walked
  through it shifted part of the map by about 0.1–0.2 m. Shorter (global) missions were well
  registered.
- **People standing still are obstacles to SLAM** until the robot sees that spot empty again
  while moving (SLAM integrates scans only when the robot moves or turns). The explorer works
  around them (deferrals, viewpoints, re-checks), but a person who stands still for a long time
  can leave a mark.
- **Moving-obstacle detection needs known free space.** A person standing in a part of the
  building that has not been mapped yet looks like furniture.
- **2D lidar blind spots:** obstacles lower than about 0.19 m (cables, low boxes) and overhangs
  (table tops above the robot) are invisible. Goals are kept out of furniture zones, but a taller
  robot would need 3D sensing.
- **Narrow places are not driven into.** Gaps narrower than about 0.64–0.70 m (as mapped) and
  pockets without 0.5 m turning clearance are only observed from outside. Their unknown area is
  reported, not explored.
- **Time.** Cluttered, busy buildings take longer: 13 min for 245 m² in global mode, 19 min in
  room mode. The diminishing-returns rule bounds the tail.
- **The simulated people are cooperative** (they yield and step aside). Real crowds can be less
  predictable; the robot-side behaviour (wait, defer, slow down, escape) does not rely on it.

## 8. Files added or changed in this pass

```
src/autonomous_mapper/
  README_DYNAMIC_ENVIRONMENTS.md        this document (README.md unchanged)
  autonomous_mapper/exploration_server.py   moving obstacles, escape, viewpoints, deferrals, ...
  autonomous_mapper/core/frontiers.py       furniture zones, viewpoints, robust reachability
  autonomous_mapper/core/rooms.py           segmentation ignores small obstacles
  autonomous_mapper/mission/blacklist.py    deferrals, minimum span for permanent blocks
  autonomous_mapper/map_transfer_server.py  HTTP bulk transfer
  autonomous_mapper/mission_cli.py          HTTP download + fallback, clearer messages
  autonomous_mapper/sim/obstacle_mover.py   NEW - simulated people
  autonomous_mapper/sim/map_eval.py         NEW - ground-truth map evaluation
  worlds/generate_clutter_world.py, clutter.sdf, clutter_people.yaml, clutter_truth.yaml   NEW
  config/exploration.yaml, nav2_exploration.yaml, slam_mapping.yaml
  launch/sim.launch.py                      world:=clutter, people, people_speed
  rviz/mapping.rviz                         people display
src/autonomous_mapper_interfaces/
  srv/ListMapFiles.srv (http_urls), action/ExploreMap.action (RETURN_SKIPPED), msg/MissionStatus.msg
src/rosbot_description/urdf/rosbot.gazebo   ground-truth PosePublisher (Gazebo topic only)
AUTONOMOUS_MAPPER_DYNAMIC_QUICKSTART.md     NEW - quick start for this pass
```
