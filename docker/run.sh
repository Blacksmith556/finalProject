#!/bin/bash
# Usage:
#   docker/run.sh build          build the image (once, ~15-25 min)
#   docker/run.sh                start the dev container (simulation; GPU + Gazebo window)
#   docker/run.sh real           start it with USB/device access for the D435i (real robot)
#   docker/run.sh shell          open another terminal in the running container
#   docker/run.sh rebuild-ws     wipe the container's colcon build/install (keeps the image)
set -euo pipefail

IMAGE=kinova_scan_paths:jazzy
NAME=kinova_scan_dev
VOLUME=kinova_scan_ws          # holds /ws/build, /ws/install, /ws/log between runs
REPO="$(cd "$(dirname "$0")/.." && pwd)"
DATA="${SCAN_DATA:-$HOME/scan_data}"
CUSER=dev

mode="${1:-sim}"

case "$mode" in
  build)
    exec docker build -f "$REPO/docker/Dockerfile" -t "$IMAGE" \
      --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" "$REPO"
    ;;
  shell)
    exec docker exec -it "$NAME" bash
    ;;
  rebuild-ws)
    exec docker volume rm "$VOLUME"
    ;;
  sim|real) ;;
  *) echo "unknown mode: $mode (build | sim | real | shell | rebuild-ws)"; exit 1 ;;
esac

mkdir -p "$DATA"

args=(
  -it --rm --name "$NAME" --hostname "$NAME"
  --gpus all
  --network host --ipc host          # ROS 2 DDS discovery with the robot / other machines
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  -v "$VOLUME":/ws
  -v "$REPO/kinova_scan_paths":/ws/src/kinova_scan_paths
  -v "$DATA":/home/$CUSER/scan_data
)

# Gazebo / RViz window on the host display (skipped if there is none; use headless:=true then).
if [ -n "${DISPLAY:-}" ]; then
  args+=(-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
  if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
    args+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY":/tmp/.Xauthority:ro)
  elif [ -f "$HOME/.Xauthority" ]; then
    args+=(-e XAUTHORITY=/tmp/.Xauthority -v "$HOME/.Xauthority":/tmp/.Xauthority:ro)
  fi
fi

if [ "$mode" = real ]; then
  # D435i over USB: needs the device nodes and hotplug (the camera re-enumerates on start).
  args+=(--privileged -v /dev:/dev -v /run/udev:/run/udev:ro)
fi

exec docker run "${args[@]}" "$IMAGE" bash
