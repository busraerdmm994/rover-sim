#!/bin/bash
# Simülasyon süreçlerini durdurur (container içinde).
# Kullanım: stop.sh [sitl|gazebo|ugv]   argümansız = hepsi
#
# Desenlerdeki [x] köşeli parantezi, pkill'in bu betiğin kendi komut satırını eşleştirmesini önler.
# gz sim SIGTERM'i bazen yok sayar; bu yüzden 2 sn sonra SIGKILL gönderilir.

durdur() {
  local d
  for d in "$@"; do pkill -f "$d" 2>/dev/null; done
  sleep 2
  for d in "$@"; do pkill -9 -f "$d" 2>/dev/null; done
}

SITL=("[s]im.launch.py" "[s]itl.launch.py" "[a]rdurover" "[m]icro_ros_agent" "[m]avproxy" "[m]avros_node")
GAZEBO=("[g]azebo.launch.py" "[g]z sim" "[r]uby /usr/bin/gz" "[r]viz2" "[r]obot_state_publisher"
        "[p]arameter_bridge" "[t]opic_tools" "[s]tatic_transform_publisher")
# UGV çalışma alanı düğümleri: önceki koşudan sahipsiz kalanlar yeni koşuyla karışmasın.
UGV=("[u]gv_sim.launch" "[s]erit(_sim)?\.launch" "[u]gv_ws/install/ugv_(serit|planlayici|kontrol)/lib")

case "${1:-hepsi}" in
  sitl)   durdur "${SITL[@]}" ;;
  gazebo) durdur "${GAZEBO[@]}" ;;
  ugv)    durdur "${UGV[@]}" ;;
  hepsi)  durdur "${UGV[@]}" "${SITL[@]}" "${GAZEBO[@]}" ;;
  *)      echo "kullanım: stop.sh [sitl|gazebo|ugv]"; exit 2 ;;
esac

# SITL TCP 5760 portu (onaltılık 1680) eski bağlantılardan boşalana kadar bekle.
if [ "${1:-hepsi}" != "gazebo" ]; then
  for _ in $(seq 1 90); do grep -q ":1680 " /proc/net/tcp || break; sleep 1; done
fi
echo "durduruldu: ${1:-hepsi}"
