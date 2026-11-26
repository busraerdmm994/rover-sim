#!/bin/bash
# Container içinde tek komut: SITL + Gazebo + köprüler + MAVROS (sim.launch.py).
# Örnek: run_sim.sh gui:=false world:=duz kamera_egim:=5
# SITL parametreleri $SITL_CALISMA/eeprom.bin'de kalır (varsayılan ~/sitl_calisma); temiz başlangıç için silin.
set -e
"$(dirname "$(readlink -f "$0")")/stop.sh" >/dev/null
source ~/ros2_ws/install/setup.bash
export GZ_VERSION=harmonic
CALISMA="${SITL_CALISMA:-$HOME/sitl_calisma}"
mkdir -p "$CALISMA"
cd "$CALISMA"
exec ros2 launch ~/rover_sim/launch/sim.launch.py "$@"
