#!/bin/bash
# Duman testi: GUI'siz simülasyonu başlatır, duman_testi.py'yi koşar, her şeyi durdurur.
# Container içinde:  bash ~/test/duman_testi.sh [duz|sartname]   (varsayılan duz)
# Günlük: /tmp/duman_testi/sim.log. Çıkış kodu: 0 = GEÇTİ, 1 = KALDI.
ROVER_SIM="${ROVER_SIM_DIR:-$HOME/rover_sim}"
DUNYA="${1:-duz}"
LOG=/tmp/duman_testi
mkdir -p "$LOG"
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
trap '"$ROVER_SIM/stop.sh" >/dev/null 2>&1' EXIT
# Her test temiz SITL parametreleriyle başlar
export SITL_CALISMA=$(mktemp -d /tmp/duman_sitl.XXXXXX)
setsid nohup "$ROVER_SIM/run_sim.sh" gui:=false zed:=false world:="$DUNYA" > "$LOG/sim.log" 2>&1 < /dev/null &
echo "Simülasyon başlatıldı (dünya: $DUNYA, günlük: $LOG/sim.log)"
python3 "$(dirname "$(readlink -f "$0")")/duman_testi.py"
