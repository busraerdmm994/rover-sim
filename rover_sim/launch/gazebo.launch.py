"""Gazebo dünyası + wildthumper rover + ROS 2 köprüleri (+ isteğe bağlı ZED 2i ve RViz).

SITL bu dosyada başlatılmaz (sitl.launch.py). Tek komut için sim.launch.py ikisini birlikte açar.

Argümanlar:
  world:=sartname|duz   sartname = UGVC-10 şerit pisti, duz = engelsiz düz zemin
  gui:=true|false       Gazebo penceresi
  rviz:=true|false
  zed:=true|false       ZED 2i kameralı model (ayar: config/zed_kamera.yaml, üretici: models/zed_ekle.py)
  kamera_yukseklik:=m kamera_egim:=derece kamera_yaw:=derece   boşsa zed_kamera.yaml

Köprü konuları ArduPilot'un resmi ardupilot_gz_bringup/config/wildthumper_bridge.yaml şablonundan
üretilir (dünya ve robot adı doldurulur, LiDAR girdileri çıkarılır); böylece konu adları resmi paketle aynı kalır.
"""
import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KOK = Path(os.environ.get("ROVER_SIM_DIR", Path.home() / "rover_sim"))
URETILEN = KOK / "uretilen"
sys.path.insert(0, str(KOK / "models"))
import zed_ekle  # noqa: E402

DUNYA_ADI = "rover_pist"     # tüm dünya SDF'lerindeki <world name>; köprü konuları buna bağlı
ROBOT_ADI = "wildthumper"
DUNYALAR = {
    "sartname": KOK / "worlds" / "sartname" / "sartname.sdf",
    "duz": KOK / "worlds" / "duz_pist.sdf",
}


def _kopru_dosyasi() -> Path:
    """Resmi şablonu doldurup uretilen/kopru.yaml'a yazar."""
    sablon = Path(get_package_share_directory("ardupilot_gz_bringup")) / "config" / "wildthumper_bridge.yaml"
    metin = sablon.read_text().replace("{{ world_name }}", DUNYA_ADI).replace("{{ robot_name }}", ROBOT_ADI)
    girdiler = [g for g in yaml.safe_load(metin) if "lidar" not in g["gz_topic_name"] and g["ros_topic_name"] != "scan"]
    URETILEN.mkdir(parents=True, exist_ok=True)
    hedef = URETILEN / "kopru.yaml"
    hedef.write_text(yaml.safe_dump(girdiler, sort_keys=False, allow_unicode=True))
    return hedef


def _montaj(context):
    return zed_ekle.montaj_ustu({a: LaunchConfiguration(a).perform(context) for a in zed_ekle.MONTAJ_ARGUMANLARI})


def _kur(context):
    dunya = LaunchConfiguration("world").perform(context)
    if dunya not in DUNYALAR:
        raise RuntimeError(f"Bilinmeyen world:={dunya} (seçenekler: {', '.join(DUNYALAR)})")
    zed_acik = LaunchConfiguration("zed").perform(context) == "true"
    eylemler, zed_dugumleri = [], []

    model_sdf = Path(get_package_share_directory("ardupilot_sitl_models")) / "models" / ROBOT_ADI / "model.sdf"
    dunya_sdf = DUNYALAR[dunya]
    if zed_acik:
        # Kameralı kopya uretilen/wildthumper'a yazılır; arama yolunun BAŞINA konur ki model://wildthumper onu bulsun.
        model_sdf, zed_kopru, k = zed_ekle.uret(montaj_ust=_montaj(context))
        # Arama yolu sırasına güvenmeden kameralı modeli kesin yüklemek için dünyanın bir kopyası,
        # model://wildthumper yerine üretilen modelin tam yolunu gösterir.
        kopya = URETILEN / f"dunya_{dunya}.sdf"
        kopya.write_text(dunya_sdf.read_text().replace(
            f"<uri>model://{ROBOT_ADI}</uri>", f"<uri>{Path(model_sdf).parent}</uri>"))
        dunya_sdf = kopya
        eylemler.append(SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", f"{URETILEN}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"))
        zed_dugumleri.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="zed_bridge",
                                  parameters=[{"config_file": str(zed_kopru)}], output="screen"))
        for ebeveyn, cocuk, (x, y, z, r, p, w) in zed_ekle.zed_tf_listesi(k):
            zed_dugumleri.append(Node(
                package="tf2_ros", executable="static_transform_publisher", name="tf_" + cocuk,
                arguments=["--x", str(x), "--y", str(y), "--z", str(z), "--roll", str(r), "--pitch", str(p),
                           "--yaw", str(w), "--frame-id", ebeveyn, "--child-frame-id", cocuk]))

    # robot_state_publisher (sdformat_urdf) kaynakları SDF_PATH'te arar ve package:// ister.
    os.environ["SDF_PATH"] = ":".join(filter(None, [os.environ.get("SDF_PATH"), os.environ.get("GZ_SIM_RESOURCE_PATH")]))
    tanim = Path(model_sdf).read_text().replace(
        f"model://{ROBOT_ADI}", f"package://ardupilot_sitl_models/models/{ROBOT_ADI}")

    gz_sim = str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")
    eylemler += [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim),
                                 # Sunucu kamera render'ını EGL ile yapar; GLX/X11 yolunda render bağlamı
                                 # bu container'da hiç kurulmuyor ("Waiting for init"). Pencere (-g) ayrı süreçtir.
                                 launch_arguments={"gz_args": f"-v4 -s -r --headless-rendering {dunya_sdf}"}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim),
                                 launch_arguments={"gz_args": "-v4 -g"}.items(),
                                 condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[{"robot_description": tanim, "frame_prefix": ""}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="rover_bridge", output="screen",
             parameters=[{"config_file": str(_kopru_dosyasi()),
                          "qos_overrides./tf_static.publisher.durability": "transient_local"}]),
        # Gazebo'nun odom -> base_link pozunu /tf'ye aktar
        Node(package="topic_tools", executable="relay", arguments=["/gz/tf", "/tf"], output="screen"),
        Node(package="rviz2", executable="rviz2", parameters=[{"use_sim_time": True}],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]
    return eylemler + zed_dugumleri


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="sartname", description="sartname | duz"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("zed", default_value="true"),
        *[DeclareLaunchArgument(a, default_value="", description=f"ZED montajı ({k}); boş = zed_kamera.yaml")
          for a, k in zed_ekle.MONTAJ_ARGUMANLARI.items()],
        OpaqueFunction(function=_kur),
    ])
