#!/usr/bin/env bash
# Tek komutla simülasyonu başlat
set -e

WS="$HOME/robot_simulation"

if [ ! -d "$WS/src/radar_simulation" ]; then
  echo "Proje bulunamadi. Once kopyalayin:"
  echo "  cp -r \"/mnt/c/Users/eceze/Desktop/robot_simülasyon\" ~/robot_simulation"
  exit 1
fi

# Ic ice kopya varsa uyar
if [ -d "$WS/robot_simülasyon" ]; then
  echo "UYARI: $WS/robot_simülasyon klasoru cakisma yaratir, siliniyor..."
  rm -rf "$WS/robot_simülasyon"
fi

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export DISPLAY=:0

echo "Simulasyon baslatiliyor..."
ros2 launch radar_simulation simulation.launch.py
