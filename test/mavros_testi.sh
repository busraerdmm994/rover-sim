#!/bin/bash
# MAVROS testi: GUI'siz sim.launch.py (SITL + Gazebo + MAVROS) başlatır, mavros_testi.py'yi koşar, durdurur.
# Container İÇİNDE:  docker exec -it rover_sim bash ~/test/mavros_testi.sh [sartname|duz]
# Günlük: /tmp/mavros_testi/sim.log. Çıkış kodu: 0 = GEÇTİ, 1 = KALDI.
ROVER_SIM="${ROVER_SIM_DIR:-$HOME/rover_sim}"
DUNYA="${1:-sartname}"
LOG=/tmp/mavros_testi
mkdir -p "$LOG"
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
temizle() { "$ROVER_SIM/stop.sh" >/dev/null 2>&1; }
trap temizle EXIT
# Temiz parametre: eeprom.bin geçici dizinde
export SITL_CALISMA=$(mktemp -d /tmp/mavros_sitl.XXXXXX)
setsid nohup "$ROVER_SIM/run_sim.sh" gui:=false world:="$DUNYA" > "$LOG/sim.log" 2>&1 < /dev/null &
echo "sim.launch.py başlatıldı (dünya: $DUNYA, günlük: $LOG/sim.log). Test başlıyor ..."
python3 "$(dirname "$(readlink -f "$0")")/mavros_testi.py"
KOD=$?
echo "Test çıkış kodu: $KOD"
exit $KOD
