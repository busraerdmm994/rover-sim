#!/bin/bash
# Tek komut (host): SITL + Gazebo + ZED 2i + köprüler + MAVROS. Önce ./baslat.sh
# Örnekler: ./sim.sh
#           ./sim.sh world:=duz gui:=false
#           ./sim.sh kamera_egim:=5 kamera_yukseklik:=0.5
exec docker exec -it rover_sim bash -ic '~/rover_sim/run_sim.sh "$@"' _ "$@"
