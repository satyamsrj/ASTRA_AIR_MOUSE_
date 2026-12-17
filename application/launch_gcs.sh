#!/usr/bin/env bash
set -e
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "/opt/ros/noetic/setup.bash" ]; then
    source /opt/ros/noetic/setup.bash
fi
if [ -f "$APP_DIR/../catkin_ws/devel/setup.bash" ]; then
    source "$APP_DIR/../catkin_ws/devel/setup.bash"
fi
cd "$APP_DIR/desktop"
if [ ! -d "node_modules" ]; then
    npm install --no-audit --no-fund
fi
exec npm run dev
