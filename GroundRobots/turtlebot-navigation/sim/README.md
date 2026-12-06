# Kobuki simulator (runs on a Mac)

A lightweight stand-in for the Kobuki so you can develop navigation code away from the lab.
`fake_kobuki.py` behaves like `kobuki_node`: it listens on `/commands/velocity` and publishes
`/odom` and the `odom → base_footprint` TF, so `click_to_go.py` (or anything else written
for the real robot) runs against it unchanged. Everything runs in Docker with ROS 2 Jazzy,
including `foxglove_bridge`, so Foxglove connects to `ws://localhost:8765` with no SSH tunnel.

## Run it

One-time: install [Docker Desktop](https://www.docker.com/products/docker-desktop/) and start it.
Apple Silicon is fine, the image is native arm64.

```bash
cd UAS_BOLZ/GroundRobots/turtlebot-navigation/sim
./run.sh
```

The first run builds the image (a few minutes). Then it starts the fake Kobuki,
`foxglove_bridge` and `click_to_go.py`. Ctrl-C stops everything.

In Foxglove desktop: **Open connection → Foxglove WebSocket → `ws://localhost:8765`**, and set
up the 3D panel exactly as in [CLICK_TO_GO.md](../CLICK_TO_GO.md) (Display frame `odom`,
Follow mode Off, turn on `/tf`, `/planned_path`, `/planned_goal`, `/robot_trail`).
Also turn on `/sim/robot` to see the robot as a disc. Then publish a pose and it drives there.

## Obstacles, A* and replanning

```bash
./run.sh --world worlds/example.yaml
```

In Foxglove also turn on `/sim/obstacles` (red), `/map` and `/planner_costmap`. Click a goal
behind the chair leg at (1.5, 0) and the path bends around it.

The sim publishes its obstacles as a map on `/map` (`nav_msgs/OccupancyGrid`, 5 cm cells),
the same message a lidar map will give later, and `click_to_go.py` runs A* on it. Without
`--world` the map is just empty, so the path is straight.

**Drop an object in the robot's way while it drives** (a stand-in for the overhead camera
spotting something new). Either:

- in Foxglove's 3D panel settings, **Publish → Point topic = `/sim/add_obstacle`**, then use
  **Publish point** to click in front of the moving robot (set it back to `/clicked_point`
  for waypoints), or
- from a second terminal: `./run.sh --shell`, then
  ```bash
  ros2 topic pub --once /sim/add_obstacle geometry_msgs/msg/PointStamped "{header: {frame_id: odom}, point: {x: 1.5, y: 0.0}}"
  ```

The object (yellow, 0.15 m radius, `added_obstacle_radius`) goes into `/map`, `/scan` and the
bumper straight away. `click_to_go` logs `Path is blocked near …, replanning.` and swerves
around it. Remove the added ones with
`ros2 topic pub --once /sim/clear_obstacles std_msgs/msg/Empty {}`.

| Command | What it does |
|---|---|
| `./run.sh` | sim + bridge + click_to_go |
| `./run.sh --no-planner` | sim + bridge only, so you can run your own node |
| `./run.sh --world worlds/example.yaml --scan` | add obstacles and a fake lidar on `/scan` |
| `./run.sh --world worlds/lab.yaml` | the lab: a 6 x 5 m room (rough estimate, edit `worlds/lab.yaml` with real measurements and furniture) |
| `./run.sh --args "-p noise_linear:=0.03 -p noise_angular:=0.05"` | any fake_kobuki parameter |
| `./run.sh --shell` | second terminal into the running sim (`ros2 topic echo /odom`, run your node, …) |
| `./run.sh --test` | unit tests + end-to-end tests: drive to a goal, around an obstacle, and replan around one dropped mid-drive |
| `./run.sh --rebuild` | rebuild the image (after editing the Dockerfile) |

The whole `turtlebot-navigation` folder is mounted into the container at `/nav`, so edits
you make on the Mac are live. Restart `./run.sh` (or the node inside `--shell`) to pick them up.
To run your own node: start `./run.sh --no-planner`, then in another terminal
`./run.sh --shell` and `python3 scripts/your_node.py`.

## fake_kobuki parameters

| Parameter | Default | Meaning |
|---|---|---|
| `max_linear` / `max_angular` | 0.7 m/s / 3.14 rad/s | Kobuki hardware limits; commands are clamped |
| `max_linear_accel` / `max_angular_accel` | 0 (off) | m/s², rad/s². 0 means instant response |
| `cmd_timeout` | 0.6 s | stop if no command arrives, like the real base |
| `noise_linear` / `noise_angular` | 0 (off) | fractional std dev on measured wheel speeds, so `/odom` drifts |
| `rate_hz` | 50 | odom / TF rate |
| `world` | (none) | YAML file of obstacles, see [worlds/example.yaml](worlds/example.yaml) |
| `enable_scan` | false | publish a 2D `LaserScan` on `/scan` (360 samples, 10 Hz, 12 m) |
| `scan_samples`, `scan_rate`, `scan_range_max`, `scan_noise` | 360, 10, 12.0, 0 | lidar settings |
| `seed` | 0 (random) | fix the noise for repeatable runs |
| `publish_map` | true | publish the obstacles on `/map` (latched) |
| `map_resolution` / `map_margin` | 0.05 / 1.0 m | map cell size; extra space around the obstacles (the map always covers ±6 m around the start) |
| `map_frame` | `odom` | frame of `/map` |
| `added_obstacle_radius` | 0.15 m | size of obstacles dropped with `/sim/add_obstacle` |

Extra topics: `/sim/ground_truth` (PoseStamped, where the robot really is, which differs from
`/odom` when noise is on), `/sim/robot` (robot disc marker), `/sim/obstacles` (MarkerArray),
`/map` (OccupancyGrid). Inputs: `/sim/add_obstacle` (PointStamped), `/sim/clear_obstacles` (Empty).

## What's simulated and what isn't

- Unicycle kinematics, speed limits, command timeout, optional accel limits and odom noise.
- Obstacles are circles and axis-aligned boxes. On contact the robot stops translating (like
  the bumper) but can still turn. The fake lidar ray-casts against the same obstacles, and
  `/map` is a perfect map of them. With odom noise on, the map stays put while `/odom` drifts,
  so the robot can clip obstacles it planned around, as it would on the real robot without
  localisation.
- Not simulated: wheel slip dynamics, the IMU, Marvelmind, the Kinect, bumper/cliff topics.
- The robot starts at (0, 0) facing +x, and world coordinates equal odom coordinates until
  noise makes odom drift.

## Files

| File | |
|---|---|
| `fake_kobuki.py` | the simulator node (kinematics and geometry are plain Python at the top, ROS at the bottom) |
| `run.sh` | the one command, run on the Mac |
| `start.sh` | what runs inside the container |
| `Dockerfile` | `ros:jazzy-ros-base` + `foxglove_bridge` |
| `worlds/` | obstacle files |
| `tests/` | pytest: kinematics/geometry, A* (`test_grid_planner.py`), and fake_kobuki + click_to_go end to end |
