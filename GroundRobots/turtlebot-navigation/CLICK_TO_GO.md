# Click-to-go in Foxglove

Click a spot in Foxglove's 3D panel, and the Kobuki plans a path there, shows it, and drives it.
Uses wheel odometry only (`/odom`), so no Marvelmind, IMU, map or Nav2 is needed.

Script: [`scripts/click_to_go.py`](scripts/click_to_go.py). It is a single Python file, so you
don't need a colcon build.

## What it does

- **Plan:** a straight line from the robot to the goal, sampled every 5 cm. With waypoints it
  goes robot → waypoint 1 → … → goal. There's no map yet, so it doesn't avoid obstacles.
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

## Notes and limits

- **Wheel odometry drifts.** `odom` starts at (0, 0) facing +x wherever the Kobuki was when
  the driver started. Over a few metres and turns, the position will drift by several cm or more.
  For accurate positions, switch to Marvelmind fusion later (`-p odom_topic:=/marvelmind_odom`
  and Display frame `map`).
- **No obstacle avoidance.** It drives a straight line, so keep the path clear. The Kobuki's
  bumper still stops the motors on contact.
- If you click with a Display frame other than `odom`, the node tries to convert the goal
  through TF. If it can't, it logs an error asking you to set the Display frame to `odom`.
