#!/usr/bin/env bash
# Start the GRASS portal visualisation (RViz2) from anywhere.
# Usage: ./run_portal.sh [--build] [launch args]
#   ./run_portal.sh                                   # demo + control window (starts paused, press Play)
#   ./run_portal.sh gui:=false                        # no control window, the demo plays right away
#   ./run_portal.sh mode:=sliders                     # joint sliders for still images
#   ./run_portal.sh hold_station:=3 hold_plant:=10    # skip ahead to a plant, paused
#   ./run_portal.sh --build                           # force a rebuild first
# In the demo, click a plant with the RViz 'Publish Point' tool to send the robot there.
# The package is rebuilt automatically when a file in src/grass_portal_viz changed.
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG=grass_portal_viz
cd "$WS"

# ROS 2: Jazzy if installed, else Humble (setup.bash is not nounset-safe, so no set -u)
for distro in jazzy humble; do
  if [ -f "/opt/ros/$distro/setup.bash" ]; then source "/opt/ros/$distro/setup.bash"; break; fi
done
if [ -z "$ROS_DISTRO" ]; then echo "No ROS 2 installation found in /opt/ros" >&2; exit 1; fi

stamp="install/$PKG/share/$PKG/package.xml"
build=0
if [ "$1" = "--build" ]; then build=1; shift; fi
if [ ! -f "$stamp" ] || [ -n "$(find "src/$PKG" -newer "$stamp" -type f -not -path '*/media/*' -print -quit)" ]; then
  build=1
fi
if [ "$build" = 1 ]; then
  echo "Building $PKG ..."
  colcon build --packages-select "$PKG"
  touch "$stamp"
fi

source install/setup.bash
exec ros2 launch "$PKG" portal_demo.launch.py "$@"
