"""TEK KOMUT: ArduPilot Rover SITL + Gazebo (+ ZED kamera) + ROS köprüsü + MAVROS.

Kullanım (container içinde): run_sim.sh [argümanlar]   (host'ta: ./sim.sh [argümanlar])
Argümanlar: world:=sartname|duz (varsayılan sartname), gui:=true|false, rviz:=true|false,
zed:=true|false, kamera_yukseklik:=m, kamera_egim:=derece, kamera_yaw:=derece (boş: config/zed_kamera.yaml),
fcu_url:=... (varsayılan udp://:14555@ = SITL'in MAVProxy çıkışı).

Sıra: SITL önce, Gazebo GAZEBO_GECIKME_S sonra (duman testindeki gibi), MAVROS SITL ile birlikte.
MAVLink çıkışları (MAVProxy): 14550 kullanıcı konsolu (mavproxy.sh), 14551 betikler (duman testi), 14555 MAVROS.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER_SIM = os.environ.get("ROVER_SIM_DIR", os.path.expanduser("~/rover_sim"))
GAZEBO_GECIKME_S = 3.0
GAZEBO_ARGUMANLARI = ["world", "gui", "rviz", "zed", "kamera_yukseklik", "kamera_egim", "kamera_yaw"]


def generate_launch_description():
    mavros_share = get_package_share_directory("mavros")
    sitl = IncludeLaunchDescription(PythonLaunchDescriptionSource(ROVER_SIM + "/launch/sitl.launch.py"))
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ROVER_SIM + "/launch/gazebo.launch.py"),
        launch_arguments={a: LaunchConfiguration(a) for a in GAZEBO_ARGUMANLARI}.items(),
    )
    mavros = Node(
        package="mavros",
        executable="mavros_node",
        # namespace YOK: UAS düğümünün adı zaten "mavros"; namespace="mavros" topic'leri /mavros/mavros/... yapıyor.
        output="screen",
        parameters=[
            os.path.join(mavros_share, "launch", "apm_pluginlists.yaml"),
            os.path.join(mavros_share, "launch", "apm_config.yaml"),
            os.path.join(ROVER_SIM, "config", "mavros.yaml"),
            {"fcu_url": LaunchConfiguration("fcu_url"), "gcs_url": "", "use_sim_time": True},
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="sartname", description="sartname | duz"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("zed", default_value="true"),
            DeclareLaunchArgument("kamera_yukseklik", default_value=""),
            DeclareLaunchArgument("kamera_egim", default_value=""),
            DeclareLaunchArgument("kamera_yaw", default_value=""),
            DeclareLaunchArgument("fcu_url", default_value="udp://:14555@", description="MAVROS FCU bağlantısı"),
            sitl,
            mavros,
            TimerAction(period=GAZEBO_GECIKME_S, actions=[gazebo]),
        ]
    )
