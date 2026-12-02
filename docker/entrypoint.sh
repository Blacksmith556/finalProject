#!/bin/bash
# Sources ROS + ros2_kortex + the dev workspace. Builds the workspace on first start.
# Also sourced from ~/.bashrc with --source-only (no build, no exec).

source /opt/ros/jazzy/setup.bash
source /opt/kortex_ws/install/setup.bash

ws_build() {
    (cd /ws && colcon build --symlink-install --packages-select kinova_scan_paths) && source /ws/install/setup.bash
}

if [ "$1" = "--source-only" ]; then
    [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
    return 0 2>/dev/null || exit 0
fi

if [ ! -f /ws/install/setup.bash ]; then
    echo "[entrypoint] first start: building kinova_scan_paths (symlink install)"
    ws_build || echo "[entrypoint] build failed; fix and run: cd /ws && colcon build --symlink-install"
fi
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

exec "$@"
