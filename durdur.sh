#!/bin/bash
# Simülasyon süreçlerini durdurur. Container'ı da kaldırmak için: ./durdur.sh --kapat
cd "$(dirname "$(readlink -f "$0")")" || exit 1
docker exec rover_sim bash -c '~/rover_sim/stop.sh' || echo "Container çalışmıyor olabilir."
[ "$1" = "--kapat" ] && docker compose down
exit 0
