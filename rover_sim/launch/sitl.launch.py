"""ArduPilot Rover SITL (JSON fizik = Gazebo) + micro-ROS DDS ajanı + MAVProxy çıkışları.

Parametreler sırayla yüklenir, sonraki öncekini ezer:
  rover-skid.parm (ArduPilot), dds_udp.parm (ArduPilot), config/rover_sim.parm (bu proje)

MAVLink çıkışları: 14550 kullanıcı konsolu (mavproxy.sh), 14551 test betikleri, 14555 MAVROS.
SITL parametreleri çalışma dizinindeki eeprom.bin'de kalıcıdır (run_sim.sh: ~/sitl_calisma).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

KOK = Path(os.environ.get("ROVER_SIM_DIR", Path.home() / "rover_sim"))


def generate_launch_description():
    sitl = Path(get_package_share_directory("ardupilot_sitl"))
    parametreler = [
        sitl / "config" / "default_params" / "rover-skid.parm",
        sitl / "config" / "default_params" / "dds_udp.parm",
        KOK / "config" / "rover_sim.parm",
    ]
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sitl / "launch" / "sitl_dds_udp.launch.py")),
            launch_arguments={
                "command": "ardurover",
                "model": "json",
                "sim_address": "127.0.0.1",
                "synthetic_clock": "True",
                "speedup": "1",
                "slave": "0",
                "instance": "0",
                "wipe": "False",
                "defaults": ",".join(str(p) for p in parametreler),
                "transport": "udp4",
                "port": "2019",
                "master": "tcp:127.0.0.1:5760",
                "sitl": "127.0.0.1:5501",
                # Paket 14551'i kendisi ekler; ikinci çıkış --out metnine eklenerek verilir.
                "out": "127.0.0.1:14550 --out 127.0.0.1:14555",
            }.items(),
        )
    ])
