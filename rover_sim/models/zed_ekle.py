#!/usr/bin/env python3
"""wildthumper modeline ZED 2i (rgbd kamera) ekler ve ZED köprü dosyasını üretir.

Girdi : config/zed_kamera.yaml, imajdaki ardupilot_sitl_models/models/wildthumper/
Çıktı : uretilen/wildthumper/{model.sdf, model.config, meshes -> , materials -> }
        uretilen/zed_bridge.yaml
        (elle DÜZENLEMEYİN; gazebo.launch.py her açılışta yeniden üretir)
Kullanım: python3 zed_ekle.py   (container içinde; launch dosyası kendisi çağırır)

uretilen/ GZ_SIM_RESOURCE_PATH'in BAŞINA eklenir: model://wildthumper bu kopyayı bulur. Model adı
aynı kaldığı için config/bridge.yaml konuları (/model/wildthumper/..., /world/rover_pist/model/wildthumper/...)
değişmez.

ZED frame zinciri zed-ros2-wrapper v5.4.1 zed_macro.urdf.xacro (model zed2i) ile aynıdır:
  base_link -> zed_camera_link (SDF eklemi, montaj) -> zed_camera_center (z +yükseklik/2)
  -> zed_left_camera_frame (x optik_ofset, y +taban/2) -> zed_left_camera_frame_optical (-90°, 0, -90°)
zed_camera_link'ten sonrası gerçek araçta wrapper'ın robot_state_publisher'ı, sim'de rover.launch.py'deki
statik TF'ler tarafından yayınlanır (zed_tf_listesi).
"""
import math
from pathlib import Path

import yaml

KOK = Path(__file__).resolve().parent.parent           # rover_sim/
AYAR = KOK / "config" / "zed_kamera.yaml"
CIKTI = KOK / "uretilen"

# ZED 2i gövde geometrisi (zed_macro.urdf.xacro, model zed2i). Kamera donanımına ait sabitler.
ZED2I_GOVDE_YUKSEKLIK_M = 0.03   # height: vida deliğinden merkeze height/2
ZED2I_OPTIK_OFSET_X_M = -0.01    # optical_offset_x: merkez -> sol/sağ kamera ileri ofseti
OPTIK_RPY = (-math.pi / 2, 0.0, -math.pi / 2)   # kamera çerçevesi -> optik çerçeve (ROS REP-103)


HFOV_TOLERANS_DERECE = 1.0      # hfov_derece ile fx'ten hesaplanan HFOV arasındaki izinli fark
# Launch argümanı -> montaj anahtarı (boş argüman = yaml değeri). gazebo.launch.py ve rover.launch.py kullanır.
MONTAJ_ARGUMANLARI = {"kamera_yukseklik": "merkez_yerden_m",   # m
                      "kamera_egim": "egim_derece",            # derece, + aşağı
                      "kamera_yaw": "yaw_derece"}              # derece, + sola


def montaj_ustu(arg_degerleri):
    """{launch argümanı: değer} -> ayarlari_oku'nun montaj_ust sözlüğü."""
    return {MONTAJ_ARGUMANLARI[a]: v for a, v in arg_degerleri.items()}


def ayarlari_oku(yol=AYAR, montaj_ust=None):
    """zed_kamera.yaml -> (montaj, kamera) sözlükleri. montaj_ust: {anahtar: değer} ile montaj ezilir
    (launch argümanları; boş/None değerler yok sayılır). hfov_derece fx ile tutarsızsa SystemExit."""
    with open(yol, encoding="utf-8") as f:
        a = yaml.safe_load(f)
    m, k = a["montaj"], a["kamera"]
    m.update({ad: float(v) for ad, v in (montaj_ust or {}).items() if v not in (None, "")})
    fx_hfov = math.degrees(2 * math.atan(k["genislik_px"] / 2 / k["ic"]["fx"]))
    if abs(fx_hfov - k["hfov_derece"]) > HFOV_TOLERANS_DERECE:
        raise SystemExit(f"zed_kamera.yaml: hfov_derece {k['hfov_derece']} ile fx'ten hesaplanan {fx_hfov:.2f} uyusmuyor")
    return m, k


def kaynak_model():
    """İmajdaki orijinal wildthumper klasörü (ardupilot_sitl_models paketi)."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("ardupilot_sitl_models")) / "models" / "wildthumper"


def montaj_pozu(m):
    """base_link -> zed_camera_link pozu (x y z roll pitch yaw). merkez_yerden_m kamera merkezinin
    yüksekliği; vida deliği merkezden yükseklik/2 aşağıda. Eğim küçük olduğu için bu yarım gövdelik
    düşey fark eğimle döndürülmez (hata < 1 mm)."""
    z = m["merkez_yerden_m"] - m["base_link_yerden_m"] - ZED2I_GOVDE_YUKSEKLIK_M / 2
    return (m["ileri_m"], m["yan_m"], z, 0.0, math.radians(m["egim_derece"]), math.radians(m["yaw_derece"]))


def kamera_pozu(taraf, k):
    """zed_camera_link içinde sol (+1) / sağ (-1) kameranın pozu. gz kamerası +x'e bakar, +z yukarı:
    wrapper'ın zed_left_camera_frame'i ile aynı yönelim (optik değil)."""
    return (ZED2I_OPTIK_OFSET_X_M, taraf * k["taban_m"] / 2, ZED2I_GOVDE_YUKSEKLIK_M / 2, 0.0, 0.0, 0.0)


def poz_metni(p):
    return " ".join(f"{v:.6g}" for v in p)


def sensor_sdf(ad, tur, topic, frame, poz, k):
    """Tek kamera sensörü (rgbd_camera ya da camera) SDF parçası."""
    derinlik = (f"<depth_camera><clip><near>{k['derinlik_min_m']}</near>"
                f"<far>{k['derinlik_max_m']}</far></clip></depth_camera>") if tur == "rgbd_camera" else ""
    i = k["ic"]
    # intrinsics -> camera_info, projection -> render (gz-sensors 8'de ikisi ayrı; aynı değerler verilmeli).
    lens = (f"<lens><intrinsics><fx>{i['fx']}</fx><fy>{i['fy']}</fy><cx>{i['cx']}</cx><cy>{i['cy']}</cy><s>0</s>"
            f"</intrinsics><projection><p_fx>{i['fx']}</p_fx><p_fy>{i['fy']}</p_fy><p_cx>{i['cx']}</p_cx>"
            f"<p_cy>{i['cy']}</p_cy><tx>0</tx><ty>0</ty></projection></lens>")
    return f"""
      <sensor name="{ad}" type="{tur}">
        <pose>{poz_metni(poz)}</pose>
        <always_on>1</always_on>
        <update_rate>{k['fps']}</update_rate>
        <visualize>false</visualize>
        <topic>{topic}</topic>
        <gz_frame_id>{frame}</gz_frame_id>
        <camera name="{ad}">
          <horizontal_fov>{math.radians(k['hfov_derece']):.6f}</horizontal_fov>
          <image>
            <width>{k['genislik_px']}</width>
            <height>{k['yukseklik_px']}</height>
            <format>R8G8B8</format>
          </image>
          <clip><near>{k['yakin_m']}</near><far>{k['derinlik_max_m'] * 3}</far></clip>
          {lens}
          {derinlik}
        </camera>
      </sensor>"""


def zed_sdf(m, k):
    """base_link'e sabitlenen zed_camera_link (küçük kutu görsel + sensörler) ve eklemi."""
    ad = k["ad"]
    sensorler = sensor_sdf(f"{ad}_left", "rgbd_camera", f"{ad}/left", f"{ad}_left_camera_frame_optical",
                           kamera_pozu(+1, k), k)
    if k["sag_kamera"]:
        sensorler += sensor_sdf(f"{ad}_right", "camera", f"{ad}/right/image", f"{ad}_right_camera_frame_optical",
                                kamera_pozu(-1, k), k)
    govde = (0.03, 0.175, ZED2I_GOVDE_YUKSEKLIK_M)    # ZED 2i dış ölçüsü (görsel; çarpışma yok)
    return f"""
    <!-- ZED 2i (zed_ekle.py ile eklendi; ayar: config/zed_kamera.yaml) -->
    <link name="{ad}_camera_link">
      <pose relative_to="{ad}_camera_joint">0 0 0 0 0 0</pose>
      <inertial>
        <mass>0.001</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="{ad}_visual">
        <pose>{ZED2I_OPTIK_OFSET_X_M} 0 {ZED2I_GOVDE_YUKSEKLIK_M / 2} 0 0 0</pose>
        <geometry><box><size>{poz_metni(govde)}</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>{sensorler}
    </link>
    <joint name="{ad}_camera_joint" type="fixed">
      <pose relative_to="base_link">{poz_metni(montaj_pozu(m))}</pose>
      <parent>base_link</parent>
      <child>{ad}_camera_link</child>
    </joint>
"""


def zed_tf_listesi(k):
    """zed_camera_link'ten sonraki statik TF'ler [(ebeveyn, çocuk, (x y z r p y)), ...] (wrapper xacro'su ile aynı)."""
    ad, h = k["ad"], ZED2I_GOVDE_YUKSEKLIK_M
    tf = [(f"{ad}_camera_link", f"{ad}_camera_center", (0, 0, h / 2, 0, 0, 0))]
    for taraf, isaret in (("left", +1), ("right", -1)):
        kare = f"{ad}_{taraf}_camera_frame"
        tf.append((f"{ad}_camera_center", kare, (ZED2I_OPTIK_OFSET_X_M, isaret * k["taban_m"] / 2, 0, 0, 0, 0)))
        tf.append((kare, kare + "_optical", (0, 0, 0) + OPTIK_RPY))
    return tf


def kopru_listesi(k):
    """gz -> ROS köprü girdileri. ROS adları zed-ros2-wrapper v5.4.1 varsayılanları (/<ad>/<dugum>/...)."""
    kok, ad = f"/{k['ad']}/{k['dugum']}/", k["ad"]
    img = ("sensor_msgs/msg/Image", "gz.msgs.Image")
    info = ("sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo")
    g = [(f"{ad}/left/image", kok + "rgb/color/rect/image", img),
         (f"{ad}/left/camera_info", kok + "rgb/color/rect/camera_info", info),
         (f"{ad}/left/image", kok + "left/color/rect/image", img),
         (f"{ad}/left/camera_info", kok + "left/color/rect/camera_info", info),
         (f"{ad}/left/depth_image", kok + "depth/depth_registered", img),
         (f"{ad}/left/camera_info", kok + "depth/camera_info", info)]
    if k["sag_kamera"]:
        g += [(f"{ad}/right/image", kok + "right/color/rect/image", img),
              (f"{ad}/right/camera_info", kok + "right/color/rect/camera_info", info)]
    if k["nokta_bulutu"]:
        g.append((f"{ad}/left/points", kok + "point_cloud/cloud_registered",
                  ("sensor_msgs/msg/PointCloud2", "gz.msgs.PointCloudPacked")))
    return [{"ros_topic_name": r, "gz_topic_name": z, "ros_type_name": t[0], "gz_type_name": t[1],
             "direction": "GZ_TO_ROS"} for z, r, t in g]


def baglanti(hedef, kaynak):
    """hedef -> kaynak sembolik bağlantısı (varsa yenilenir)."""
    if hedef.is_symlink() or hedef.exists():
        hedef.unlink()
    hedef.symlink_to(kaynak)


def uret(ayar=AYAR, cikti=CIKTI, kaynak=None, montaj_ust=None):
    """Modeli ve köprü dosyasını üretir. montaj_ust: launch argümanlarından montaj değerleri (bkz. ayarlari_oku).
    Döndürür: (model.sdf yolu, zed_bridge.yaml yolu, kamera ayarları)."""
    m, k = ayarlari_oku(ayar, montaj_ust)
    kaynak = Path(kaynak) if kaynak else kaynak_model()
    model = cikti / "wildthumper"
    model.mkdir(parents=True, exist_ok=True)
    for alt in ("meshes", "materials"):
        baglanti(model / alt, kaynak / alt)
    (model / "model.config").write_text((kaynak / "model.config").read_text())
    sdf = (kaynak / "model.sdf").read_text()
    son = sdf.rindex("</model>")
    uyari = "<!-- ÜRETİLDİ: models/zed_ekle.py + config/zed_kamera.yaml. Elle düzenlemeyin. -->\n"
    (model / "model.sdf").write_text(uyari + sdf[:son] + zed_sdf(m, k) + "  " + sdf[son:])
    kopru = cikti / "zed_bridge.yaml"
    kopru.write_text("# ÜRETİLDİ: models/zed_ekle.py (config/zed_kamera.yaml). Elle düzenlemeyin.\n"
                     + yaml.safe_dump(kopru_listesi(k), sort_keys=False, allow_unicode=True))
    return model / "model.sdf", kopru, k


if __name__ == "__main__":
    sdf_yolu, kopru_yolu, _ = uret()
    print("uretildi:", sdf_yolu, kopru_yolu)
    if "ÖLÇÜLMEDİ" in AYAR.read_text(encoding="utf-8"):
        print("UYARI: config/zed_kamera.yaml montaj degerleri olculmedi (gecici).")
