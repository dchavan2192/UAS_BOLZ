#!/usr/bin/env bash
# One command to start the Kobuki simulator on a Mac (or any machine with Docker).
#
#   ./run.sh                       fake Kobuki + foxglove_bridge + click_to_go
#   ./run.sh --no-planner          without click_to_go (run your own node instead)
#   ./run.sh --world worlds/example.yaml --scan     obstacles + fake lidar on /scan
#   ./run.sh --planner-args "-p max_goal_distance:=20.0"   parameters for click_to_go
#   ./run.sh --shell               open a shell in a running sim (ros2 topic echo, etc.)
#   ./run.sh --test                run the unit + end-to-end tests
#   ./run.sh --rebuild             rebuild the Docker image first
#
# Then connect Foxglove desktop to ws://localhost:8765 (no SSH tunnel needed).
set -euo pipefail

IMAGE=uas-kobuki-sim
NAME=kobuki-sim
SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NAV_DIR="$(dirname "$SIM_DIR")"

planner=1 world="" scan=0 mode=run rebuild=0 extra="" planner_extra=""
while [ $# -gt 0 ]; do
    case "$1" in
        --no-planner) planner=0 ;;
        --world) world="sim/${2#sim/}"; shift ;;
        --scan) scan=1 ;;
        --shell) mode=shell ;;
        --test) mode=test ;;
        --rebuild) rebuild=1 ;;
        --args) extra="$2"; shift ;;
        --planner-args) planner_extra="$2"; shift ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) echo "Unknown option: $1 (try --help)"; exit 1 ;;
    esac
    shift
done

# Docker Desktop puts its CLI here; add it in case the shell's PATH doesn't have it yet.
if ! command -v docker >/dev/null 2>&1 && [ -x /Applications/Docker.app/Contents/Resources/bin/docker ]; then
    export PATH="$PATH:/Applications/Docker.app/Contents/Resources/bin"
fi
if ! command -v docker >/dev/null 2>&1; then
    echo "The docker command isn't installed or isn't on your PATH."
    echo "Install Docker Desktop, then open a new terminal window and try again."
    exit 1
fi
if ! docker_err=$(docker info 2>&1 >/dev/null); then
    echo "Can't talk to the Docker engine. Is Docker Desktop open and showing 'Engine running'?"
    echo "docker info said:"
    echo "$docker_err" | head -5
    exit 1
fi

if [ "$mode" = shell ]; then
    exec docker exec -it "$NAME" bash -c 'source /opt/ros/jazzy/setup.bash && cd /nav && exec bash'
fi

if [ "$rebuild" = 1 ] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "Building $IMAGE (first time takes a few minutes)..."
    docker build -t "$IMAGE" "$SIM_DIR"
fi

if [ "$mode" = test ]; then
    exec docker run --rm -v "$NAV_DIR":/nav "$IMAGE" bash -c \
        'source /opt/ros/jazzy/setup.bash && cd /nav && python3 -m pytest -q -p no:cacheprovider sim/tests'
fi

docker rm -f "$NAME" >/dev/null 2>&1 || true
exec docker run --rm -it --name "$NAME" \
    -p 8765:8765 \
    -v "$NAV_DIR":/nav \
    -e SIM_PLANNER="$planner" -e SIM_WORLD="$world" -e SIM_SCAN="$scan" -e SIM_ARGS="$extra" -e PLANNER_ARGS="$planner_extra" \
    "$IMAGE"
