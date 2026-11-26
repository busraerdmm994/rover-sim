#!/bin/bash
# MAVProxy konsolu: SITL'in 14550 çıkışını dinler (14551 testlere, 14555 MAVROS'a ayrılmıştır).
exec docker exec -it rover_sim bash -ic 'mavproxy.py --master=udpin:127.0.0.1:14550 "$@"' _ "$@"
