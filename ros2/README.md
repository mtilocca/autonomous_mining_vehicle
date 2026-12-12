# mine_sim_ros

Thin ROS 2 (rclpy, `ament_python`) wrapper around the `mine_sim` library. All algorithms live in
`src/mine_sim` and stay ROS-free; the nodes only translate messages.

```
 goal_pose ─▶ planner_node ── plan (nav_msgs/Path) ─▶ controller_node ── cmd_vel (Twist) ─▶ vehicle_sim_node
              ▲  ▲                                     ▲   ▲                                 │ │ │ │
        /map ─┘  └─ gps/fix                  gps/fix ───┘   └─ odom                  /map, gps/fix, odom, TF map→base_link
```

| Node | Does |
|---|---|
| `vehicle_sim_node` | Bicycle model + RTK GPS sim. Publishes `/map` (OccupancyGrid, latched), `gps/fix` (NavSatFix with covariance from the fix quality), `odom`, TF. |
| `planner_node` | On `goal_pose`, plans from the latest GPS fix. Param `planner`: `astar`, `dijkstra`, `rrt*`. |
| `controller_node` | Stanley (lateral) + PID (speed) on GPS position + odom heading → `cmd_vel`. |

## Run

Native (ROS 2 sourced, Jazzy or newer):
```bash
pip install -e .                       # mine_sim, from repo root
cd ros2 && colcon build && source install/setup.bash
ros2 launch mine_sim_ros demo.launch.py planner:=astar
# then: rviz2 -> Fixed Frame "map", add Map(/map), Path(/plan), TF; use "2D Goal Pose"
# or: ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 85.0, y: 85.0}}}"
```
Docker, published image (multi-arch amd64/arm64, built by CI on every merge to `main`):
```bash
docker run --rm --name mine-sim ghcr.io/mtilocca/autonomous_mining_vehicle/mine-sim-ros:latest
# in a second terminal, send a goal and watch the logs:
docker exec mine-sim bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 85.0, y: 85.0}}}"'
docker exec mine-sim bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 param set /planner planner "rrt*"'   # switch planner at runtime
```
Docker, local build: `docker build -f ros2/Dockerfile -t mine-sim-ros .` (pass `--build-arg ROS_DISTRO=lyrical` once the
`ros:lyrical-ros-base` tag exists for you; Jazzy is the default).

## Known limits (v0.1)
- **Not yet run against a live ROS 2 install** (written on a machine without ROS). Compiles and is
  lint-clean; first real run will likely need small fixes. Unit-tested pieces: `mine_sim.geo` (lat/lon ↔ local).
- Terrain elevation is not transmitted (OccupancyGrid carries obstacles only), so slope limits are inactive in ROS.
- Every node derives the map from the same seeded parameters; the planner reads obstacles from `/map`.
- Local frame is x=east, y=north in metres; `origin_lat/lon` params anchor it for `NavSatFix`.

## Next steps
Swap `controller_node` for a Nav2 `FollowPath` plugin, expose the planner as a `nav2_core::GlobalPlanner`
(the C++ library from step 2 makes this natural), add `robot_localization` to fuse GPS + odom, and Gazebo for 3-D terrain.
