#!/usr/bin/env bash
# Quick build script for Linux/WSL2
set -e
cd "$(dirname "$0")"
colcon build --symlink-install
echo ""
echo "Build complete. Run:"
echo "  source install/setup.bash"
echo "  ros2 launch radar_simulation simulation.launch.py"
