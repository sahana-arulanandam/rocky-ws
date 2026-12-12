> **Real robot:** this workspace is the real-robot version; see README_REAL_ROBOT.md (the text below describes the simulation setup).

# Autonomous mapper: quick start

The full documentation (architecture, parameters, test results, troubleshooting) is in
`src/autonomous_mapper/README.md`.

```bash
# every terminal, both machines
source /root/autonomous_mapper/rocky_ws/env.sh

# laptop (container ros2_jazzy_hmi): simulation + RViz
ros2 launch autonomous_mapper sim.launch.py world:=hospital        # or world:=rooms

# Jetson (container rocky_jazzy): SLAM + Nav2 + exploration, waiting for the operator
ros2 launch autonomous_mapper mapping.launch.py start_mission:=false

# laptop: operator console
ros2 run autonomous_mapper mission_cli
  > start global --return        # or: start room --return
  ...  (inspect the map in RViz when asked)
  > approve
  > save my_map_name             # saved on the Jetson, copied to the laptop, SHA-256 verified
```

Maps are written to `maps/<name>/` on the Jetson and on the laptop (`map.pgm`, `map.yaml`,
pose graph, `metadata.yaml`). An existing name is never overwritten.

Packages:

- `src/autonomous_mapper`: the system itself.
- `src/autonomous_mapper_interfaces`: its action, messages and services.
- `src/rosbot_description`: the simulated robot. `rocky.xacro` is unchanged; Gazebo odometry
  is calibrated and `/clock` is throttled.
