#!/usr/bin/env bash
# Runs inside the container: fake Kobuki + foxglove_bridge (+ click_to_go unless disabled).
# Started by run.sh. Settings come from environment variables:
#   SIM_PLANNER=1|0   SIM_WORLD=path   SIM_SCAN=1|0   SIM_ARGS="extra --ros-args for fake_kobuki"
#   SIM_SLAM=map|localize|""   SIM_MAP=name (in sim/maps, for localize)   SIM_START="x y yaw"
set -e
source /opt/ros/jazzy/setup.bash
cd /nav

pids=()
names=()
cleanup() {
    trap - INT TERM EXIT
    # Background jobs ignore SIGINT in a non-interactive shell, so use SIGTERM.
    for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

sim_args=()
[ -n "${SIM_WORLD:-}" ] && sim_args+=(-p "world:=${SIM_WORLD}")
[ "${SIM_SCAN:-0}" = "1" ] && sim_args+=(-p enable_scan:=true)
if [ -n "${SIM_START:-}" ]; then
    read -r sx sy syaw <<< "${SIM_START}"
    sim_args+=(-p "start_x:=${sx:-0.0}" -p "start_y:=${sy:-0.0}" -p "start_yaw:=${syaw:-0.0}")
fi
slam_params=""
case "${SIM_SLAM:-}" in
    map)
        # Lidar SLAM builds /map (frame map) from /scan; the sim's own perfect map is off.
        sim_args+=(-p enable_scan:=true -p publish_map:=false -p world_frame:=map)
        slam_launch=online_async_launch.py
        slam_params=/nav/sim/slam/mapping.yaml
        ;;
    localize)
        map_file="/nav/sim/maps/${SIM_MAP:-lab}"
        if [ ! -f "${map_file}.posegraph" ]; then
            echo "No saved map ${map_file}.posegraph. Make one with --slam, then --save-map NAME."
            exit 1
        fi
        sim_args+=(-p enable_scan:=true -p publish_map:=false -p world_frame:=map)
        slam_launch=localization_launch.py
        slam_params=/tmp/localization.yaml
        cp sim/slam/localization.yaml "$slam_params"
        # Start by assuming the robot is at the map origin; correct it in Foxglove with
        # "2D pose estimate" (/initialpose) if it was put down somewhere else.
        printf '    map_file_name: %s\n    map_start_pose: [0.0, 0.0, 0.0]\n' "$map_file" >> "$slam_params"
        ;;
esac
# shellcheck disable=SC2206
extra=(${SIM_ARGS:-})

python3 sim/fake_kobuki.py --ros-args "${sim_args[@]}" "${extra[@]}" &
pids+=($!); names+=(fake_kobuki)

if [ -n "$slam_params" ]; then
    ros2 launch slam_toolbox "$slam_launch" slam_params_file:="$slam_params" use_sim_time:=false &
    pids+=($!); names+=(slam_toolbox)
fi

ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 address:=0.0.0.0 &
pids+=($!); names+=(foxglove_bridge)

if [ "${SIM_PLANNER:-1}" = "1" ]; then
    python3 scripts/click_to_go.py &
    pids+=($!); names+=(click_to_go)
fi

echo
echo "=== Simulator running. In Foxglove desktop: Open connection -> ws://localhost:8765 ==="
echo "=== Ctrl-C to stop. ==="
echo
# Stop everything if any one process dies (e.g. a crash in your node), so a broken
# sim never looks like it is running.
while true; do
    for i in "${!pids[@]}"; do
        if ! kill -0 "${pids[$i]}" 2>/dev/null; then
            echo "${names[$i]} exited, shutting the simulator down."
            exit 1
        fi
    done
    sleep 1
done
