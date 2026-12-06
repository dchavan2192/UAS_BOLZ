#!/usr/bin/env bash
# Runs inside the container: fake Kobuki + foxglove_bridge (+ click_to_go unless disabled).
# Started by run.sh. Settings come from environment variables:
#   SIM_PLANNER=1|0   SIM_WORLD=path   SIM_SCAN=1|0   SIM_ARGS="extra --ros-args for fake_kobuki"
#   PLANNER_ARGS="extra --ros-args for click_to_go"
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
# shellcheck disable=SC2206
extra=(${SIM_ARGS:-})

python3 sim/fake_kobuki.py --ros-args "${sim_args[@]}" "${extra[@]}" &
pids+=($!); names+=(fake_kobuki)

ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 address:=0.0.0.0 &
pids+=($!); names+=(foxglove_bridge)

if [ "${SIM_PLANNER:-1}" = "1" ]; then
    # shellcheck disable=SC2206
    planner_extra=(${PLANNER_ARGS:-})
    if [ ${#planner_extra[@]} -gt 0 ]; then
        python3 scripts/click_to_go.py --ros-args "${planner_extra[@]}" &
    else
        python3 scripts/click_to_go.py &
    fi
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
