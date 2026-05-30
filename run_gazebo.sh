#!/usr/bin/env bash
# Gazebo model onbellegini temizle ve simulasyonu baslat
set -e

echo "Gazebo model onbellegi temizleniyor..."
rm -rf ~/.gazebo/models/scanner_robot
rm -rf ~/.gazebo/models/scanner_beam
rm -rf ~/.gazebo/models/aerial_drone

WS="$HOME/robot_simulation"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

killall gzserver gzclient 2>/dev/null || true
sleep 1

export DISPLAY=:0
echo "Simulasyon baslatiliyor..."
ros2 launch radar_simulation simulation_gazebo.launch.py
