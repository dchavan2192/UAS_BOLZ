# Click-to-go in Foxglove

Click a spot in Foxglove's 3D panel, and the Kobuki plans a path there, shows it, and drives it.
Uses wheel odometry only (`/odom`), so no Marvelmind, IMU or Nav2 is needed. If a map is
published on `/map`, it plans around obstacles with A*; without one it drives straight lines.

Script: [`scripts/click_to_go.py`](scripts/click_to_go.py), with the A* planner in
[`scripts/grid_planner.py`](scripts/grid_planner.py) next to it. Plain Python files, so you
don't need a colcon build.

## What it does

- **Plan:** with a map on `/map` (`nav_msgs/OccupancyGrid`), A* on the grid. Obstacles are
  inflated by `inflation_radius` (Kobuki radius 0.177 m + margin), and cells near obstacles
  cost extra, so the path keeps away from walls when there's room. The jagged grid path is
  then straightened where that doesn't bring it closer to anything. Without a map, it's a
  straight line, as before. Either way it's sampled every 5 cm, and with waypoints it goes
  robot → waypoint 1 → … → goal. A goal inside an obstacle is moved to the nearest free spot
  within 0.3 m, or rejected.
- **Replan:** every time the map changes, and twice a second, it checks the part of the path
  still ahead. If something now blocks it, it plans again from where the robot is, without
  stopping. If there's no way through, it stops and keeps retrying for 15 s
  (`blocked_timeout`), in case the object moves away.
- **Follow:** pure pursuit on `/odom`, sending `Twist` to `/commands/velocity`. Default limits
  are 0.20 m/s and 0.8 rad/s, with gentle acceleration. It turns in place first if the goal is
  behind it, and at the end it turns to face the arrow you dragged.
- **Stops** when it arrives, when you click a new goal (it brakes, then replans), when odometry
  goes stale for 0.5 s, when you press Ctrl-C, or when anything is published on `/cancel_goal`.
- Goals more than 6 m away are ignored (`max_goal_distance`), so a stray click can't send it
  across the room.

| Topic | Type | Direction |
|---|---|---|
| `/move_base_simple/goal`, `/goal_pose` | `geometry_msgs/PoseStamped` | in: goal from Foxglove |
| `/clicked_point` | `geometry_msgs/PointStamped` | in: add a waypoint |
| `/cancel_goal` | `std_msgs/Empty` | in: stop |
| `/odom` | `nav_msgs/Odometry` | in |
| `/commands/velocity` | `geometry_msgs/Twist` | out |
| `/planned_path` | `nav_msgs/Path` | out: the planned route |
| `/planned_goal` | `geometry_msgs/PoseStamped` | out: the goal arrow |
| `/robot_trail` | `nav_msgs/Path` | out: where the robot actually drove |
| `/map` | `nav_msgs/OccupancyGrid` | in (optional): obstacles. The simulator publishes it; later a lidar map |
| `/planner_costmap` | `nav_msgs/OccupancyGrid` | out: the map as the planner sees it, inflated |

## Run it

### One-time setup (done 2026-12-03)

- **Pi:** `sudo apt install ros-jazzy-foxglove-bridge`. The Kobuki driver in `~/kobuki_ws` is
  already built, so nothing else is needed.
- **Mac:** install the Foxglove desktop app from foxglove.dev/download (it needs a free account),
  then turn Foxglove on under **System Settings → Privacy & Security → Local Network**.
- `ROS_DOMAIN_ID` on the Pi is unset, which means the default of 0.

### On the Pi (3 SSH terminals)

Get the code (once):

```bash
cd ~/UAS_BOLZ && git pull
```

**Terminal 1: Kobuki driver**
```bash
source /opt/ros/jazzy/setup.bash
source ~/kobuki_ws/install/setup.bash
ros2 launch kobuki_node kobuki_node-launch.py
```

**Terminal 2: Foxglove bridge**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

**Terminal 3: click-to-go**
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/UAS_BOLZ/GroundRobots/turtlebot-navigation/scripts/click_to_go.py
```
You should see `click_to_go ready.` Leave it running. Press Ctrl-C to stop it, which also stops the robot.

### On the Mac

**Use an SSH tunnel. Don't connect to the Pi's IP directly.** On the phone hotspot, the Mac can't
reach the Pi's IP (`ping 172.20.10.2` times out), even though the bridge listens on
`0.0.0.0:8765` and `ufw` is inactive. The hotspot blocks device-to-device traffic, but SSH
still gets through. So tunnel the bridge port over SSH:

```bash
ssh -L 8765:localhost:8765 uas@<address you normally ssh to>
```
Replace the angle-bracket part with your real address, for example `uas@bolzpi2.local`.
Leave that terminal open. Then in Foxglove: **Open connection → Foxglove WebSocket → `ws://localhost:8765`**.

### Foxglove 3D panel setup (once)

1. Open the 3D panel's settings: click the gear in the **3D** panel's own header, or click the grid.
   Make sure it isn't the gear of another panel, like Image. The sidebar title should say 3D.
2. **Frame → Display frame:** `odom`. **Follow mode:** Off.
3. **Topics:** turn on (the eye icon) `/planned_path`, `/planned_goal`, `/robot_trail`, and `/tf`
   so you can see the robot. New topics start **hidden** (crossed-out eye), so you won't see
   anything until you turn them on.
   - Optionally, click `/planned_path` and set its color to something bright and its line width to about 0.03.
     Give `/robot_trail` a different color.
4. **Publish** section: **Type = Pose**, **Topic = `/move_base_simple/goal`** (the default).
   `/goal_pose` also works. The node listens on both.
   - Point type uses `/clicked_point`, the default. That's for waypoints, see below.

To save the layout so you don't have to redo this: **Layout menu → Save / Export**.

### Send a goal

1. The **Publish** button is in the small vertical toolbar at the top right of the 3D view
   (arrow, "3D", ruler, then a **round icon with a tiny triangle in its corner**). Click and hold
   it, or click the triangle, and choose **Publish pose**. It defaults to point.
2. **Click** where you want the robot to go, **drag** to point which way it should face at the
   end, then **release**.
3. The path line (`/planned_path`) appears and the robot starts driving. Terminal 3 logs
   `New goal …` and then `Goal reached.`
4. Click a new goal at any time. The robot stops and replans.

**Waypoints (optional):** switch the Publish tool to **Publish point** and click a few spots.
Each one is queued, and a preview line is drawn. Then switch back to **Publish pose** and click
the final goal. The robot drives through the points in order.

**Emergency stop:** Ctrl-C in Terminal 3, or from any Pi terminal:
```bash
ros2 topic pub --once /cancel_goal std_msgs/msg/Empty {}
```

### Optional: avoid the lab's walls and furniture (Terminal 4)

`scripts/map_publisher.py` publishes the room from [`sim/worlds/lab.yaml`](sim/worlds/lab.yaml)
(the same file the simulator uses) on `/map`, and `click_to_go` then plans around it with A*.

1. **Before** starting the Kobuki driver (Terminal 1), put the robot at the world file's start
   spot: for `lab.yaml`, 0.5 m from the west wall, halfway between the long walls, facing along
   the long wall. Odometry starts at (0, 0) wherever the driver starts, and the map assumes that
   spot. If the map and the room stop lining up (odometry drift), drive back, stop the driver,
   and start it again at the start spot.
2. Start it:
   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 ~/UAS_BOLZ/GroundRobots/turtlebot-navigation/scripts/map_publisher.py
   ```
3. In Foxglove turn on `/map`, `/planner_costmap` and `/map_obstacles`.

To mark an object by hand (until the overhead camera exists), set the 3D panel's
**Publish → Point topic** to `/add_obstacle` and click where it is: it's added to the map and
the robot replans around it. `ros2 topic pub --once /clear_obstacles std_msgs/msg/Empty {}`
removes those. `lab.yaml` is a rough 6 × 5 m estimate with walls only; measure the room and
add furniture to it.

## Tuning

Pass parameters on the command line, for example:
```bash
python3 click_to_go.py --ros-args -p max_linear:=0.15 -p lookahead:=0.4
```

| Parameter | Default | Meaning |
|---|---|---|
| `max_linear` | 0.20 | m/s |
| `max_angular` | 0.8 | rad/s |
| `lookahead` | 0.30 | m. Bigger is smoother but cuts corners more |
| `goal_tolerance` | 0.08 | m |
| `yaw_tolerance` | 0.10 | rad, for the final heading |
| `align_final_yaw` | true | turn to face the dragged arrow at the end |
| `max_goal_distance` | 6.0 | m. Goals farther than this are ignored |
| `odom_topic` | `/odom` | use `/marvelmind_odom` once fusion is running |
| `cmd_topic` | `/commands/velocity` | |
| `use_map` | true | false = always straight lines |
| `map_topic` | `/map` | any `OccupancyGrid` (lidar SLAM, map_server, the sim) |
| `inflation_radius` | 0.22 | m. The path's centre line never comes closer than this to an obstacle |
| `cost_radius` / `cost_weight` | 0.5 / 3.0 | within `cost_radius`, steps cost up to 1 + `cost_weight` times more |
| `unknown_is_free` | true | how to treat unknown (-1) cells in a lidar map |
| `goal_snap_distance` | 0.3 | m. How far a goal inside an obstacle may be moved |
| `blocked_timeout` | 15 | s. How long to keep retrying when there's no way through |

## Notes and limits

- **Localisation.** With a localiser publishing `map → odom` (slam_toolbox with the lidar;
  try it in the sim, [sim/README.md](sim/README.md#lidar-mapping-and-localisation-slam)),
  set Foxglove's Display frame to `map`. Goals are then in the map, and click_to_go shifts
  the route as the localiser corrects odometry drift.
- **Wheel odometry drifts.** `odom` starts at (0, 0) facing +x wherever the Kobuki was when
  the driver started. Over a few metres and turns, the position will drift by several cm or more.
  For accurate positions, switch to Marvelmind fusion later (`-p odom_topic:=/marvelmind_odom`
  and Display frame `map`).
- **Obstacle avoidance needs a map.** On the real robot, run `map_publisher.py` (above);
  without it, it drives straight lines, so keep the path clear. The Kobuki's bumper still stops the motors
  on contact. When the RPLIDAR C1 arrives, anything that publishes `/map` (e.g. slam_toolbox)
  plugs straight in. If that map is in a `map` frame, a TF `map → odom` is needed, which SLAM
  provides. Try it all in the simulator now: [sim/README.md](sim/README.md).
  If you run Nav2's `map_server` (the old Marvelmind map in `nav2_config/`) at the same time,
  `click_to_go` would use that map too; pass `-p use_map:=false` to stop it.
- A* runs in plain Python: about 0.1 s for a 20 × 20 m map at 5 cm on a laptop, a few times
  slower on the Pi. Fine for clicking goals; a big lidar map updated many times a second
  would want a coarser resolution.
- If you click with a Display frame other than `odom`, the node tries to convert the goal
  through TF. If it can't, it logs an error asking you to set the Display frame to `odom`.
