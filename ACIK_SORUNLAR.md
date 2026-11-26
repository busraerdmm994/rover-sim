# Açık sorunlar (sim ↔ gerçek araç)

Gerçek araç koduna (`~/Masaüstü/UGV/modul_serit`) bu listedeki hiçbir madde için dokunulmadı.

## Gerçek araç kalibrasyonu

1. **Kuş bakışı homografisi dış değerleme (ekstrapolasyon) riski.**
   `serit/kalibrasyon.py` homografiyi `cv2.findHomography` (en küçük kareler, RANSAC yok) ile
   `kalibrasyon.noktalar`'daki 19 zemin noktasından hesaplıyor: x = 1,0–4,0 m (0,5 m adım), y = 0 ve ±0,7 m.
   Kuş bakışı alanı ise x 0,5–6 m, y ±2,5 m. Noktaların dışı dış değerleme.
   ZED fabrika iç parametreleriyle (SN32319221, HD720, fx = 951,5) homografiye oturtulan pinhole pozu
   (solvePnP) 1–4 m'de cm düzeyinde tutarlı (yeniden izdüşüm ort. 2,8 px, en çok 7,5 px), ama
   6 m / 1,5 m yanda pinhole modelinden 25–36 cm sapıyor. Yarışma şeridi 3–6 m olduğundan yan bantlar
   tam bu bölgede. Öneri: noktaları 6 m'ye ve ±2 m'ye genişletmek ya da homografiyi iç parametre +
   ölçülen pozdan (solvePnP) üretmek (sim'de böyle yapılacak).
2. **Alçak / neredeyse yatay montaj.** Homografiden çıkan poz: kamera merkezi ≈ 0,30 m yükseklikte,
   eğim ≈ 1,2°, yaw ≈ −2,5°. 4 mm lensle (VFOV ≈ 41,5°) zemin ancak ~0,75 m'den sonra görünür ve 0,30 m
   yükseklikte uzak çizgiler çok basık görünür (piksel başına metre hızla büyür). Yaw −2,5° 2 m'deki
   doğrulamadaki sol/sağ asimetriyle (53 / 40 cm) uyumlu. Sim'de farklı montajlar
   `kamera_yukseklik / kamera_egim / kamera_yaw` launch argümanlarıyla karşılaştırılacak
   (özellikle 1,5 m iç yarıçaplı köşelerde iki çizginin kadrajda kalması).
3. **Montaj ölçülmedi.** `config/zed_kamera.yaml` montajı geçici (homografiden tahmin); ileri/yan konum
   (0,15 / 0) tamamen varsayım.

## Sim kamera farkları

4. **Görüntü kodlaması:** sim `rgb8`, gerçek zed-ros2-wrapper `bgra8`. gz rgbd kamerası format ayarını
   yok sayıyor (her zaman RGB_INT8). Düğümler görüntüyü cv_bridge ile `bgr8` isteyecek (iki kaynakta da çalışır).
5. **İç parametreler** fabrika kalibrasyonunun *rektifiye edilmemiş* sol kamera değerleri; wrapper rektifiye K
   yayınlar (küçük fark). Araçta `/zed/zed_node/rgb/color/rect/camera_info` ile karşılaştırılmalı.
6. Sim kamera wrapper'ın şunlarını vermiyor: `odom`, `pose` (ZED görsel odometri), IMU, `point_cloud`
   (isteğe bağlı açılabilir), `depth/depth_info`, `confidence`. Gerçek araçta odometri kaynağı ayrıca kararlaştırılmalı.
7. Gerçek wrapper `odom -> zed_camera_link` TF'i de yayınlayabilir (`pos_tracking.publish_tf`); araçta
   base_link ile çakışmaması için kapatılmalı ya da base_frame ayarlanmalı.

## Zaman

8. Sim gerçek zaman oranı ~0,65–0,7 (1 ms fizik adımı, SITL lock_step için gerekli; değiştirilmeyecek).
   Bütün düğümler `use_sim_time:=true` çalışmalı ve zaman hesaplarını mesaj zaman damgalarından yapmalı
   (mevcut düz Python kodu `time.monotonic()` kullanıyor).

## MAVROS / SITL

9. **fcu_url dışında bir fark daha:** gerçek aracın parametre dosyasında `SYSID_THISMAV = 2`, SITL'de 1.
   MAVROS `tgt_system` buna uymalı (ya araçta 1 yapılmalı ya da `tgt_system` profile göre verilmeli).
10. SITL RC kalibrasyonu varsayılan (RC1/RC3 trim 1500, ters değil); gerçek araçta RC3 ters ve trim 1920.
    RC override kullanan kod PWM'i Pixhawk'tan okunan RCn_* parametrelerinden hesaplamalı (eski kod böyle yapıyor).
11. SITL araç parametreleri wildthumper'a göre; iz genişliği ve aks mesafesi verilince sim modeli/parametreleri güncellenecek.
12. **GUIDED setpoint'leri EKF orijini oluşana kadar sessizce atılır** (ArduRover `handle_set_position_target_local_ned`:
    orijin yoksa `return`). GUIDED moda geçiş ve arm kabul edilir ama araç ~10 sn kımıldamaz. Kontrol düğümü
    GUIDED'da komut vermeden önce ev konumu/EKF orijinini (`/mavros/home_position/home`) beklemeli. GPS'siz iç mekânda
    GUIDED hiç çalışmaz; orada MANUAL + RC override.
    **Ek (2026-10-20):** MAVROS `/mavros/home_position/home`'u bağlantıda BİR kez, `transient_local` yayınlıyor; sonradan
    başlayan volatile abone hiç almaz. `arayuz.yaml`'da `qos.mavros_kalici` (transient_local) bu topic için. `/mavros/state`
    de transient_local yayınlanıyor ama bilerek volatile dinleniyor (kalıcı abone açılışta eski durumu taze heartbeat sanardı).
13. **Mod kanalı (MODE_CH = 8):** RC girişi ilk geldiğinde ArduPilot modu anahtarın konumuna çeker. Sim'de RC girişi
    açılıştan birkaç sn sonra başlıyor; daha önce seçilen GUIDED, MANUAL'e döndü. Gerçek araçta kumandadaki mod anahtarı
    hareket ettirilirse otonom modu ezer. Kontrol düğümü modu her adımda `/mavros/state`'ten doğrulamalı.
14. Dönüş hızı işareti doğrulandı: `/mavros/setpoint_raw/local` (FRAME_BODY_NED) `yaw_rate` +0,3 rad/s -> araç SOLA döner
    (ROS FLU kuralı; MAVROS NED'e kendisi çevirir). Eski düz Python kodu pymavlink ile işareti elle çeviriyordu.
15. **Sim odometrisi Gazebo'nun gerçek konumudur** (`/odometry`, kusursuz). Gerçek ZED odometrisindeki kayma, sıçrama ve
    takip kaybı simde yok; şerit takibi ve kayıp bant tutma simde gerçekte olduğundan iyi görünür. Gerçek araçta odometri
    kaynağı (ZED / Pixhawk EKF `/mavros/local_position/odom` / füzyon) ekip toplantısında seçilecek; düğümler TF
    kaynağını parametreyle alır.
16. **Kamera QoS: best_effort'ta kare kaybı.** 1280x720 rgb8 (~2,7 MB) görüntü, sim köprüsünden şerit düğümüne
    best_effort ile 15 Hz'in yalnız 6–8 Hz'i ulaşıyor; reliable ile 15,0 Hz (ölçüm 2026-10-19). `arayuz.yaml`
    `qos.sensor` simde **reliable** tutuluyor. Gecikme (düğüm saati − görüntü zamanı, varışta): reliable ort ~23 ms
    %95 35–40 ms; best_effort ort ~20 ms %95 24–35 ms (sim saati). Olası neden: ana makinede `net.core.rmem_max` =
    `rmem_default` = 1 MB; DDS UDP alım tamponu tek kareden küçük. Bu ayar bu çekirdekte ağ ad alanına özgü değil
    (ayrı container'da `--sysctl` reddedildi), yalnız ana makinede `sudo sysctl` ile değiştirilebilir — denenmedi.
    Jetson'da wrapper bgra8 (~3,7 MB) yayınlar: aynı sorun beklenir; 30 Hz'te gecikme ölçüsü düğüm günlüğündedir.
    Not: simde düğüm saati /clock ile ilerler ve tek iş parçacıklı yürütücüde callback içinde güncellenmez; bu yüzden
    sim'de "yayın" gecikmesi "varış"a eşit görünür (toplam ≈ varış + işlem süresi). Gerçek araçta sistem saati: doğru.
    **Yineleme (2026-10-19, aynı oturumda ikisi):**

    | QoS | Düğüme ulaşan (15 Hz'ten) | Gecikme ort (varış) | %95 | sysctl (ölçüm anında) |
    |---|---|---|---|---|
    | reliable | 15,0 Hz | 16,5–21,0 ms | 25–30 ms | rmem_max 1048576, rmem_default 1048576, ipfrag_time 30, ipfrag_high_thresh 4194304 |
    | best_effort | 6,0–8,6 Hz | 18,1–20,5 ms | 23–35 ms | aynı |

    sysctl değerleri ölçüm anında VARSAYILAN'dı (ana makinede ve container'da `sysctl` / `/proc/sys` ile okundu): büyütme
    etkili değildi. best_effort + büyük alım tamponu deneyi bu yüzden henüz YAPILMADI.
    **Deney (2026-10-20, sysctl kullanıcı tarafından: rmem_max 2147483647, ipfrag_time 3, ipfrag_high_thresh
    134217728; rmem_default 1048576 ve wmem_max 4194304 değişmedi). DDS: Fast DDS 2.6.11 (rmw_fastrtps_cpp, Humble
    varsayılanı). Her satır aynı Gazebo oturumunda, ~30 s, 15 Hz kamera, temizlik1 profili:**

    | Fast DDS profili | QoS | Düğüme ulaşan | Gecikme ort (varış) | %95 |
    |---|---|---|---|---|
    | yok (yalnız sysctl) | reliable | 15,0 Hz | 15,7–15,9 ms | 20,5–22,3 ms |
    | yok (yalnız sysctl) | best_effort | **5,6–9,1 Hz** | 11,0–13,0 ms | 12,0–20,7 ms |
    | `config/fastdds/buyuk_soket.xml` | reliable | 15,0 Hz | 12,5–13,3 ms | 17,5–21,2 ms |
    | `config/fastdds/buyuk_soket.xml` | best_effort | **15,0 Hz** | 13,3–13,7 ms | 19,2–23,0 ms |

    Sonuç: `rmem_max` yalnız üst sınır; Fast DDS varsayılan soket arabelleğini büyük istemediği için kayıp sürüyor.
    En basit çözüm: Fast DDS XML profili (`listenSocketBufferSize` / `sendSocketBufferSize` 64 MB, yerleşik taşıyıcılar
    aynen), yayıncı ve abone süreçlerinde `FASTRTPS_DEFAULT_PROFILES_FILE` ile. Profil + sysctl ile best_effort kayıpsız.
    Profil VARSAYILAN olarak açılmadı; `arayuz.yaml` (`qos.sensor: reliable`) değiştirilmedi — QoS kararı bekliyor.
    Jetson için: aynı sysctl + profil (wrapper sürecine de) gerekir; 30 Hz bgra8'de (~3,7 MB) yeniden ölçülmeli.
17. **Odometri sıçramasında çukur hafızası yanlış yere taşınır ve silinmez.** Eski `serit_takip` çukur hafızasını her
    karede odometri hareketiyle taşır; görüş alanı içinde görülmeyen çukur `kacirma_s` sonra silinir, görüş DIŞINDA
    kalan (ve `arka_sinir_m`'nin önündeki) çukur hafızada kalır. Odometri sıçradığında (simde set_pose ışınlaması;
    gerçek araçta ZED yeniden konumlanma, takip kaybı sonrası dönüş, EKF sıfırlanması) kayıt yanlış yere taşınır ve görüş
    dışına düşerse silinmez. Simde gözlendi: (6,94; +30,44) m'de şerit dışında bir çukur kaydı. Mantık DEĞİŞTİRİLMEDİ;
    planlayıcı bu kaydı şerit içi çukur saymazsa zararsız, ama yol üzerine düşerse sahte kaçınma üretebilir.
18. **APF yol geçerliliği titriyor → kontrolde dur/bekle/gönder kesikliği.** Simde 6 m bölümde (kenar 1, d = 17 m, köşeye
    6 m) araç dururken eski APF saniyede 2–4 kez `R>=1.5 m ile guvenli yol yok (donus yaricapi sinirin altinda)` ile
    geçersiz / geçerli arasında gidip geldi (2026-10-20, temizlik1). Eski kontrol kuralı her geçersizlikte DUR, sonra
    `yeniden_s` (0,5 s) bekliyor: kuru modda `dur → bekle → gonder` döngüsü. Mantık DEĞİŞTİRİLMEDİ.
    **Koşul (yerel_yol.apf):** taraflar seçildikten sonra `yol_uret` DP yolunu `duzgun_tur` (4) tur boyunca güvenli mesafeyi
    şişirerek düzgünleştirir; her turda `guvenlik_hatasi` düzgün yolun eğriliğini `(1 + egrilik_pay) / merkez_min_yaricap_m`
    = 1,1 / 1,5 = 0,733 1/m ile karşılaştırır. Dört turda da aşılırsa yol geçersiz, neden yukarıdaki metin.
    **Teşhis (aynı noktada kayıt + eski apf'in çevrimdışı yeniden koşusu; canlı planlayıcıyla neden birebir aynı):**
    - Şerit düğümü o anda: `iki_bant`, güven 1,00, kaynak olcum/olcum; öğrenilen genişlik geçmişe göre 4,9–6,3 m (gerçek 6).
    - 6 m şeritte bantlar y = ±3 m'de; 0,30 m / 1,2° / HFOV 68° montajla zemin y = ±3 m ancak x ≈ 4,5 m'den sonra kadrajda.
      Bantlar ve merkez hattı yalnız x ≈ 4,5–6 m arasında (≈ 1,5 m'lik parça); x = 1 ve 3 m'de bant yok.
    - `istasyonlar()` merkez araçtan başlamıyorsa merkezi İLK PARÇASININ teğetiyle araca doğru geri uzatır. 1,5 m'lik
      parçanın ilk teğeti kareden kareye −7° ile +13° oynuyor (parçanın baş-uç yönü −0,1° / +2,2°: düz). 4,5 m geri
      uzatmada bu 0,6–1,0 m yanal kayma demek. DP yolu düz bölümde S çiziyor (ör. +0,35 m sola, −0,24 m sağa, sonra
      merkeze) ve düzgün yolun en büyük eğriliği x ≈ 3 m'de 0,48–0,70 1/m. Sınıra (0,733) pay %5–35; teğet gürültüsü
      sınırı aştırınca kare geçersiz. Araç sabitken bile titrer; kontrol bu sırada sınırdaki eğrilikle (kappa 0,67, dönüş
      +0,33 rad/s) S yolunu izlerdi.
    **Olası çözümler (UYGULANMADI, karar bekliyor):**
    (a) Geri uzatmayı ilk parçanın teğeti yerine merkez parçasına uydurulmuş doğrunun yönüyle (ya da aracın x ekseniyle)
        yapmak: en doğrudan çözüm, `istasyonlar()`'da tek satır, eski kodda değişiklik gerektirir.
    (b) Merkez hattı x_min'den çok uzakta başlıyorsa (ör. > 3 m) kısa merkezi geçersiz saymak ya da yakın aralığı
        Aşama 4'ün tutulan/tahmin edilen bantlarıyla doldurmak.
    (c) Kontrolde/planlayıcıda geçersizliği birkaç kare tutmak (son geçerli yolu ~0,2 s sürdürmek): titremeyi gizler,
        nedeni çözmez; güvenlik kuralını gevşettiği için ayrıca onay gerekir.
    (d) Montaj/lens (madde 2): daha yüksek ya da daha eğik montaj veya 2,1 mm lens ile 6 m şeritte bantlar 1–2 m'den
        görünür, merkez uzun olur. Gerçek araçta da aynı geometri geçerli (yarışma şeridi 3–6 m).
    (e) Denetimi Pure Pursuit'in kullandığı ilk L_max_m (3 m) ile sınırlamak ya da egrilik_pay'ı artırmak: yalnız eşiği
        kaydırır, önerilmez.
    Öneri: (a) + (d); (c) yalnız (a) sonrası kalan titreme için.
19. **Sim açık döngü PWM eşlemesi** (`test/rc_olcum.py`, MANUAL, override): tam gaz farkında (290) 0,88 m/s; direksiyon
    ~0,032 rad/s/PWM (0,9 m/s'de fark 10/20/40/80 → 0,36/0,64/1,29/2,55 rad/s). Sim profili: `hiz_tam_pwm_mps` 0,88,
    `direksiyon_max_pwm_fark` 19 (gerçek 0,5 / 220). Eşleme yalnız ~0,9 m/s'de ölçüldü; düşük hızda (sim `hiz_max_mps` 0,5)
    dönüş hızı farklı olabilir. Eski kod açık döngü (hız / dönüş geri beslemesi yok): gerçek araçta da sahada ölçülmeli.
20. **Heartbeat payı:** `/mavros/state` ~1 Hz; `surus.heartbeat_zaman_asimi_s` 1,5 s. Simde ölçülen yaş 0,7–0,8 s (sim saati).
    Tek bir kayıp heartbeat kilit üretmez, iki ardışık kayıp üretir (eski kodla aynı pay).
21. **Direksiyon ölü bölgesi (MANUAL, RC override).** Eski `kanal_pwm` ölü bölgeyi TELAFİ EDİYOR: sıfırdan farklı her
    komut DZ kenarından başlar (PWM = trim ± (DZ + fark·|oran|)), 0 → tam trim. SITL ölçümü (2026-10-20, `test/rc_olcum.py
    olu_bolge`, gaz 1695 ≈ 0,50 m/s): direksiyon trim −0/15/29/30/31 → dönüş 0; −32 → 0,044; −35 → 0,110; −40 → 0,215;
    −49 → 0,417 rad/s. ArduRover tepkiyi DZ + 2'de (32) başlatıyor: DZ + 1 hâlâ 0. Gaz için de aynı (trim +29/30/31 → 0;
    +35 → 0,011, +40 → 0,023 m/s). Sonuçlar:
    - Sim profilinde (fark 19) |oran| < ~0,08, yani |dönüş| < ~0,05 rad/s komutu PWM'de DZ + 1'e yuvarlanır, UYGULANMAZ;
      ardından ~0,044 rad/s'lik bir basamak. Etkisi küçük (en büyük dönüşün ~%8'i), ama çok küçük düzeltmeler kaybolur.
    - 0,5 m/s'de eğim ~0,022 rad/s/PWM (0,9 m/s'de 0,032): fark 19 bu hızda en çok ~0,42 rad/s verir, 0,6 değil. 0,6 rad/s
      için 0,5 m/s'de fark ≈ 27 gerekir. Kaydırmalı direksiyonda dönüş hızı gaza bağlı; açık döngü eşleme tek sayıyla
      tutulamaz. Sim profili 19'da bırakıldı (karar: 19 / 27 / hıza bağlı eşleme gerekiyorsa eski kodda değişiklik).
    - Gerçek araçta DZ 30, fark 220: ölü bölge payı oransal olarak küçük, ama aynı "DZ + 1" etkisi sahada denetlenmeli.
22. **SITL aracı gerçek araçtan farklı (sim profili açık döngü değerleri, GUIDED denetleyicisi ve dinamik bunlara bağlı).**
    Sim aracı wildthumper: 6 tekerlek kaydırmalı, tekerlek yarıçapı 0,062 m, iz genişliği (tekerlek merkezleri) 0,24 m,
    dış genişlik 0,30 m, aks aralığı 0,30 m (x = −0,15 / 0 / +0,15), toplam kütle 3,1 kg (SDF), tekerlek hızı sınırı
    46,3 rad/s (ArduPilotPlugin multiplier) → kuramsal 2,9 m/s, ölçülen tam gaz ~1,4 m/s. Gerçek parametre dosyasıyla
    (`doküman/rover params 2.param`) SITL farkları:
    - **`FRAME_CLASS` gerçek 2 (ArduPilot'ta Boat), SITL 1 (Rover)** — bilinçli mi, doğrulanmalı. Boat sınıfı bazı modlarda
      (LOITER/HOLD, arm denetimleri) farklı davranır; MANUAL kaydırmalı karıştırma aynı.
    - `CRUISE_SPEED` / `CRUISE_THROTTLE`: gerçek 9 m/s / %80 (GUIDED hız ileri beslemesi için gerçekçi değil), SITL 1,0 / 72.
    - `TURN_RADIUS` gerçek 0,2, SITL 0,9; `ATC_STR_RAT_P/I/MAX` gerçek 0,1/0,05/60, SITL 0,2/0,2/120; `ATC_STR_ACC_MAX`
      60/120; `ATC_ACCEL_MAX` 1/2; `ATC_DECEL_MAX` 0/3; `WP_SPEED` 1/3. RC3 gerçekte ters (trim 1920), SITL düz (madde 10).
    Gerçeğe yaklaştırmak için GEREKEN ÖLÇÜLER (kullanıcı verecek): iz genişliği (sol-sağ tekerlek merkezi), aks aralığı
    ve tekerlek sayısı/konumları, tekerlek yarıçapı, toplam kütle (ve ağırlık merkezi), motor en büyük tekerlek hızı
    (ya da tam gazdaki düz hız), gövde dış ölçüleri (kamera montajı ve `arac_genislik_m` için). Bunlarla: SDF tekerlek
    konumları / kütle / multiplier güncellenir; SITL'e gerçek aracın `ATC_*`, `CRUISE_*`, `TURN_RADIUS`, `MOT_*`,
    `FRAME_CLASS` değerleri yüklenir (simde ayrıca denetim); sim profili `hiz_tam_pwm_mps` / `direksiyon_max_pwm_fark`
    yeniden ölçülür (`test/rc_olcum.py`). Tekerlek-zemin sürtünmesi (SDF mu 10 / mu2 5) gerçek zemine göre ayrı bir belirsizlik.
23. **Gerçek araçta `kurulum.temizlik = 7` uzak çizgileri siliyor.** Maske temizleme (morfolojik açma) 7×7 çekirdekle,
    alçak montajda (madde 2) uzakta birkaç piksel inceliğindeki kenar çizgilerini de siliyor; gerçek kalibrasyon
    değerleriyle sim karelerinde şerit çoğu zaman bulunamadı. Simde kamera gürültüsü olmadığı için sim profilinin
    varsayılanı 1 (FARKLAR: fiziksel fark); `temizlik:=7` ile gerçek araçla aynı davranış simde denenebilir. Gerçek
    araç için değer açık karar (montaj ve gerçek gürültüyle birlikte ele alınmalı).
