> **Real robot:** this workspace is the real-robot version; see README_REAL_ROBOT.md (the text below describes the simulation setup).

# Autonomous mapper: quick start for cluttered, busy buildings (pass 2)

Full details: `src/autonomous_mapper/README_DYNAMIC_ENVIRONMENTS.md` (what changed and why, test
results, limitations). The base system and the operator workflow: `src/autonomous_mapper/README.md`.

```bash
# every terminal, both machines
source /root/autonomous_mapper/rocky_ws/env.sh

# laptop (container ros2_jazzy_hmi): cluttered office with 5 walking people, + RViz
ros2 launch autonomous_mapper sim.launch.py world:=clutter
#   people:=false        people stand still
#   people_speed:=1.5    faster walkers
#   world:=hospital | rooms   the static worlds still work as before

# Jetson (container rocky_jazzy): SLAM + Nav2 + exploration, waiting for the operator
ros2 launch autonomous_mapper mapping.launch.py start_mission:=false

# laptop: operator console
ros2 run autonomous_mapper mission_cli
  > start global --return            # or: start room --return
  ...  (inspect the map in RViz when asked)
  > approve
  > save office_map                  # saved on the Jetson, copied over HTTP, SHA-256 verified

# laptop: score a saved map against the simulated world's ground truth
ros2 run autonomous_mapper map_eval /root/autonomous_mapper/rocky_ws/maps/office_map
#   -> rocky_ws/log/eval_office_map.yaml + .png
#   -> rocky_ws/log/people_stats.yaml: closest approach to people, near misses, contacts
```

What the robot does differently around people and furniture:

- It waits for people instead of failing, sets blocked goals aside and comes back.
- It slows down when something is close ahead.
- It keeps out of furniture it cannot turn in, looking at those areas from outside.
- It frees itself if pinned against a wall.
- It stops chasing tiny unknown pockets (diminishing returns).

Saved maps contain `map.*` (thin ray gaps filled) and `map_raw.*` (untouched SLAM output).

Recommended once, on the Jetson host (outside the workspace, not applied): enlarge the kernel
socket buffers for DDS. See section 7 of the README.
