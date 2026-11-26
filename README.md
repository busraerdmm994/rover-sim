# rover-sim

ArduPilot Rover SITL + Gazebo Harmonic + ROS 2 Humble + MAVROS üzerinde, UGV geliştirme ve test için
Docker içinde çalışan rover simülasyonu. Araç: ArduPilot SITL_Models içindeki **wildthumper**
(skid-steer). İsteğe bağlı **ZED 2i** rgbd kamera ve **UGVC-10 şartname pisti** içerir.

Altyapı ArduPilot'un resmi [ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz) düzenini izler.
Bu depo üçüncü taraf kaynak kod içermez; Dockerfile onları resmi depolarından sabit commit'lerle indirip derler.

## Gereksinimler

- Ubuntu 22.04 / 24.04, X11 grafik oturumu
- NVIDIA sürücüsü + NVIDIA Container Toolkit (GPU'suz yedek: `docker-compose.nogpu.yml`)
- Docker Engine + Compose v2, kullanıcı `docker` grubunda
- ~20 GB boş disk (imaj ~8 GB, derleme sırasında geçici ek alan)

## Kurulum ve çalıştırma

```bash
docker compose build     # ilk derleme ~30 dk
./baslat.sh              # container'ı başlatır
./sim.sh                 # SITL + Gazebo + ZED + köprüler + MAVROS (şartname pisti)
```

Sık kullanılan argümanlar:

```bash
./sim.sh world:=duz gui:=false                  # düz zemin, penceresiz
./sim.sh zed:=false                             # kamerasız
./sim.sh kamera_yukseklik:=0.5 kamera_egim:=5   # ZED montajını geçici olarak değiştir
./sim.sh fcu_url:=udp://:14555@                 # MAVROS bağlantısı (varsayılan)
```

Diğer betikler: `./mavproxy.sh` (MAVProxy konsolu), `./kabuk.sh` (container kabuğu), `./durdur.sh [--kapat]`.

## MAVLink portları

| Port | Kullanan |
| --- | --- |
| UDP 14550 | Kullanıcı konsolu (`./mavproxy.sh`, GCS) |
| UDP 14551 | Test betikleri |
| UDP 14555 | MAVROS |
| TCP 5760 | SITL ana bağlantı |

MAVROS ayarı `rover_sim/config/mavros.yaml`; gerçek araçla tek fark `fcu_url`.
SITL parametreleri container içinde `~/sitl_calisma/eeprom.bin`'de kalıcıdır; temiz başlangıç için silin.

## ROS 2 konuları

Konu adları resmi `ardupilot_gz_bringup` wildthumper köprü şablonundan üretilir:
`/odometry`, `/imu`, `/navsat`, `/joint_states`, `/tf`, `/clock` ve MAVROS'un `/mavros/...` konuları.

ZED 2i (zed-ros2-wrapper v5.4.1 adlarıyla):
`/zed/zed_node/rgb/color/rect/image`, `.../rgb/color/rect/camera_info`, `.../left/color/rect/image`,
`.../depth/depth_registered` (32FC1, metre). TF zinciri:
`base_link → zed_camera_link → zed_camera_center → zed_left_camera_frame → zed_left_camera_frame_optical`.
Kamera ayarlarının tek yeri `rover_sim/config/zed_kamera.yaml`.

## Dünyalar

| Ad | Dosya | Açıklama |
| --- | --- | --- |
| `sartname` (varsayılan) | `rover_sim/worlds/sartname/sartname.sdf` | UGVC-10 şerit pisti: asfalt, 8 cm beyaz çizgi, 60 cm çukurlar |
| `duz` | `rover_sim/worlds/duz_pist.sdf` | Engelsiz düz zemin |

`sartname.sdf` üretilmiş bir dosyadır. Parametreler `pist_uret.py` başında; yeniden üretmek için:
`python3 rover_sim/worlds/sartname/pist_uret.py`.

## Testler (container içinde, `./kabuk.sh`)

```bash
bash ~/test/duman_testi.sh            # arm öncesi kayma, ileri gidiş, devrilme
bash ~/test/mavros_testi.sh           # MAVROS: bağlantı, GUIDED hız, dönüş yönü, RC override
python3 ~/test/cv_bridge_testi.py     # ZED görüntüsünün renk kanalları (sim çalışırken)
python3 ~/test/rc_olcum.py            # SITL RC ölçümü (sim çalışırken)
```

Simülasyon ile gerçek araç arasındaki bilinen farklar: `ACIK_SORUNLAR.md`.

## Dizin yapısı

```
Dockerfile, docker/getsha.sh          imaj (üçüncü taraf kaynaklar sabit commit'lerle indirilir)
docker-compose*.yml                   container (GPU / GPU'suz)
baslat.sh sim.sh mavproxy.sh kabuk.sh durdur.sh
rover_sim/                            container'a ~/rover_sim olarak bağlanır (değişiklik için yeniden derleme gerekmez)
  launch/{sim,sitl,gazebo}.launch.py
  config/{rover_sim.parm,mavros.yaml,zed_kamera.yaml,fastdds/}
  models/zed_ekle.py                  wildthumper'a ZED 2i ekler (uretilen/ altına)
  worlds/{duz_pist.sdf,sartname/}
  run_sim.sh stop.sh
test/
```

## Lisans

Bu depodaki dosyalar MIT lisanslıdır (`LICENSE`). İmaj derlenirken indirilen ArduPilot (GPL-3.0),
ardupilot_gazebo (LGPL-3.0), ardupilot_gz (GPL-3.0), SITL_Models, ros_gz ve diğerleri kendi lisanslarına tabidir;
bu depoda bulunmazlar.
