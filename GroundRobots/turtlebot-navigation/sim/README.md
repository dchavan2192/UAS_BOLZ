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

| Command | What it does |
|---|---|
| `./run.sh` | sim + bridge + click_to_go |
| `./run.sh --no-planner` | sim + bridge only, so you can run your own node |
| `./run.sh --world worlds/example.yaml --scan` | add obstacles and a fake lidar on `/scan` |
| `./run.sh --args "-p noise_linear:=0.03 -p noise_angular:=0.05"` | any fake_kobuki parameter |
| `./run.sh --planner-args "-p max_goal_distance:=20.0"` | any click_to_go parameter (see CLICK_TO_GO.md) |
| `./run.sh --shell` | second terminal into the running sim (`ros2 topic echo /odom`, run your node, …) |
| `./run.sh --test` | unit tests + an end-to-end test that drives click_to_go to a goal |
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

Extra topics: `/sim/ground_truth` (PoseStamped, where the robot really is, which differs from
`/odom` when noise is on), `/sim/robot` (robot disc marker), `/sim/obstacles` (MarkerArray).

## What's simulated and what isn't

- Unicycle kinematics, speed limits, command timeout, optional accel limits and odom noise.
- Obstacles are circles and axis-aligned boxes. On contact the robot stops translating (like
  the bumper) but can still turn. The fake lidar ray-casts against the same obstacles. These
  are the hooks for the A* and RPLIDAR C1 work; for a lidar map later, add walls to a world file.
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
| `tests/` | pytest: kinematics/geometry, and fake_kobuki + click_to_go end to end |
