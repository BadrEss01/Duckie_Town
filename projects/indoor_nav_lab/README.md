# Indoor Navigation Lab | ROS 2 interface and fault-injection benchmark

**December 2026 · AI-assisted portfolio extension.** A new software experiment
in this repository, separate from the historical ROS 1 Duckietown coursework.
The owner should reproduce the results and review the design before representing
this work as an individually implemented project.

## Design

A four-connected A* grid planner uses Manhattan distance, treats unknown/occupied
cells as impassable and can inflate obstacles by a configurable cell radius.
A simulator advances by one cell along the current path, re-planning at each
tick. It injects a changing corridor, a five-tick map outage and a fully blocked
map. No-route and stale-input states return an empty path rather than reusing an
old route. The discrete benchmark is intentionally dependency-free.

The ROS 2 Jazzy package wraps the same planner as a node using standard
`nav_msgs/OccupancyGrid`, `geometry_msgs/PoseStamped` inputs and
`nav_msgs/Path` output. This is a path-planner demonstrator **not a motor
controller**, Nav2 plugin, or safety-rated system. It rejects mismatched frames
and unsupported rotated map origins; timestamps reflect receipt age using a
monotonic clock. For static maps, configure the map timeout for the actual
publisher/use case. It does not check sensor acquisition age or TF transforms.

## Reproduce the verified benchmark

From this directory, Python 3.10+ (standard library only):

```bash
python -m unittest discover -s test -v
python -m indoor_nav_lab.benchmark --json
```

Measured on Python 3.12.16; ten tests passed. The four deterministic cases:

| Scenario | Goal reached | Moved cells | Hold ticks | Collisions |
|---|---:|---:|---:|---:|
| Nominal | yes | 27 | 0 | 0 |
| Corridor change | yes | 15 | 0 | 0 |
| Map dropout | yes | 27 | 5 | 0 |
| Fully blocked | no | 0 | 1 | 0 |

See [benchmark-results.json](benchmark-results.json). The changed corridor is
shorter because the experiment opens a different route, not because A* improves
over time. Zero collisions means only that the discrete cell motion avoided
occupied cells in these four scenarios. Test results are not physical-world
performance or a guarantee. There is no velocity, inertia, continuous geometry,
lidar physics or Gazebo measurement in the harness; inflation is separately
unit-tested.

## ROS 2 integration (Jazzy smoke verified in CI)

Install ROS 2 Jazzy and colcon on a compatible Linux system. Copy this package to
a ROS 2 workspace's src directory and build:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select indoor_nav_lab
source install/setup.bash
ros2 run indoor_nav_lab planner
```

Inputs: /map (reliable transient-local OccupancyGrid), /planner_pose and
/planner_goal (PoseStamped in the map frame). Outputs: /research_path and
/planner_status. Parameters: map_timeout (10 s), pose_timeout (1 s), inflation_cells
(1). A valid publisher should refresh map/pose snapshots at appropriate rates;
the planner intentionally holds once receipt age exceeds the configured time.
No robot command topic is published. Subscribe in RViz to visualize the
research path. The [22 December 2026 CI run](https://github.com/BadrEss01/Duckie_Town/actions/runs/51045921192) built this package with colcon inside the official ROS Jazzy container, ran all ten tests, and verified actual ROS 2 message transport: a three-cell path and empty-path response to stale pose input. Gazebo and Nav2 can supply occupancy maps and pose through an explicit adapter; their end-to-end integration and physics simulation remain **unverified**. See
[Nav2 Gazebo setup](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/gazebo/).
Never connect this research output to a physical robot without a separately
validated controller, transforms, emergency stop and independent watchdog.

## Review checklist for Badr

1. Re-run the tests and explain why Manhattan distance is admissible on a
   four-connected unit-cost map, then intentionally introduce a blocked-cell
   bug and observe failing tests.
2. Change corridor geometry, map dropout duration, and obstacle inflation; report
   the measured route/hold differences.
3. Build the actual ROS 2 package and verify map/pose/goal/path topic traffic,
   stale-input behavior and frame handling in RViz; save the logs.
4. Only then add a Gazebo experiment through a separately validated simulator
   controller, record data and document limitations.

Keep dated commits and measured logs of the owner's own experiments separately
from this AI-assisted initial implementation.
