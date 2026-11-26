#!/bin/bash
# Container'ı arka planda başlatır ve Gazebo penceresi için X11 erişimi verir.
# GPU'suz: COMPOSE_FILE=docker-compose.nogpu.yml ./baslat.sh
cd "$(dirname "$(readlink -f "$0")")" || exit 1
xhost +local: >/dev/null 2>&1 || echo "Uyarı: xhost çalışmadı, Gazebo penceresi açılmayabilir."
docker compose up -d || exit 1
echo "Container hazır. Simülasyon: ./sim.sh"
