#!/usr/bin/env python3
"""MAVROS doğrulaması (sim.launch.py çalışırken, container içinde). Ölçüm: Gazebo /odometry.

(a) /mavros/state bağlı
(b) GUIDED + gövde çerçevesinde hız setpoint'i (/mavros/setpoint_raw/local, BODY_NED) -> araç ileri gider
(c) GUIDED + ileri hız ve pozitif dönüş hızı -> araç SOLA döner (ROS FLU işaret kuralı MAVROS'ta korunuyor mu)
(d) MANUAL + /mavros/rc/override (gaz kanalı 3) -> araç ileri gider
Çıkış kodu 0 = GEÇTİ, 1 = KALDI.
"""
import math
import sys
import time

import rclpy
from mavros_msgs.msg import HomePosition, OverrideRCIn, PositionTarget, RCIn, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from rclpy.node import Node

BAGLANTI_BEKLE_S = 90.0
GUIDED_BEKLE_S = 120.0       # EKF GPS ile konum bulana kadar GUIDED reddedilir
SURUS_S = 6.0
HIZ_MPS = 0.5
DONUS_RPS = 0.3
MIN_ILERI_M = 1.5            # SURUS_S * HIZ_MPS = 3 m; ivmelenme payı
MIN_DONUS_DERECE = 30.0      # SURUS_S * DONUS_RPS = 103°
MAV_STATE_STANDBY = 3        # MAVLink MAV_STATE: başlatma bitti, arm'a hazır
RC_OTURMA_S = 2.0            # RC girişi geldikten sonra mod anahtarı okumasının oturması için
RC_GAZ, RC_NOTR = 1700, 1500
GAZ_KANAL, DIREKSIYON_KANAL = 3, 1
# PositionTarget: konum, ivme ve yaw yok sayılır; vx, vy ve yaw_rate kullanılır (vz de yok sayılır).
HIZ_MASKESI = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
               | PositionTarget.IGNORE_VZ | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY
               | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW)


class Test(Node):
    def __init__(self):
        super().__init__("mavros_testi")
        self.durum, self.odom, self.rc_giris = None, None, None
        self.create_subscription(State, "/mavros/state", lambda m: setattr(self, "durum", m), 10)
        self.create_subscription(RCIn, "/mavros/rc/in", lambda m: setattr(self, "rc_giris", m), 10)
        self.ev = None
        self.create_subscription(HomePosition, "/mavros/home_position/home", lambda m: setattr(self, "ev", m), 10)
        self.create_subscription(Odometry, "/odometry", lambda m: setattr(self, "odom", m), 20)
        self.hiz = self.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)
        self.rc = self.create_publisher(OverrideRCIn, "/mavros/rc/override", 10)
        self.mod_srv = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_srv = self.create_client(CommandBool, "/mavros/cmd/arming")

    def don(self, s):
        bitis = time.time() + s
        while time.time() < bitis:
            rclpy.spin_once(self, timeout_sec=0.02)

    def bekle(self, kosul, s):
        bitis = time.time() + s
        while time.time() < bitis and not kosul():
            rclpy.spin_once(self, timeout_sec=0.1)
        return kosul()

    def cagir(self, istemci, istek):
        if not istemci.wait_for_service(timeout_sec=5.0):
            return None
        f = istemci.call_async(istek)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        return f.result()

    def mod(self, ad, s):
        """ad moduna geçene kadar dener (GUIDED, EKF hazır olana kadar reddedilir)."""
        bitis = time.time() + s
        while time.time() < bitis:
            self.cagir(self.mod_srv, SetMode.Request(custom_mode=ad))
            if self.bekle(lambda: self.durum.mode == ad, 2.0):
                return True
        return False

    def arm(self, deger):
        for _ in range(8):
            self.cagir(self.arm_srv, CommandBool.Request(value=deger))
            if self.bekle(lambda: self.durum.armed == deger, 2.0):
                return True
        return False

    def poz(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def guided_sur(self, vx, yaw_rate):
        """SURUS_S boyunca 10 Hz hız setpoint'i, sonra sıfır. Döndürür: (ileri m, yaw değişimi derece)."""
        x0, y0, h0 = self.poz()
        m = PositionTarget(coordinate_frame=PositionTarget.FRAME_BODY_NED, type_mask=HIZ_MASKESI)
        bitis, toplam_yaw, onceki = time.time() + SURUS_S, 0.0, h0
        while time.time() < bitis:
            m.velocity.x, m.yaw_rate = vx, yaw_rate
            self.hiz.publish(m)
            self.don(0.1)
            h = self.poz()[2]
            toplam_yaw += math.atan2(math.sin(h - onceki), math.cos(h - onceki))
            onceki = h
        for _ in range(10):
            m.velocity.x, m.yaw_rate = 0.0, 0.0
            self.hiz.publish(m)
            self.don(0.1)
        x, y, _ = self.poz()
        return (x - x0) * math.cos(h0) + (y - y0) * math.sin(h0), math.degrees(toplam_yaw)

    def rc_sur(self):
        """MANUAL'de SURUS_S boyunca gaz override. Döndürür: ileri m."""
        x0, y0, h0 = self.poz()
        m = OverrideRCIn()
        m.channels = [OverrideRCIn.CHAN_NOCHANGE] * len(m.channels)
        bitis = time.time() + SURUS_S
        while time.time() < bitis:
            m.channels[GAZ_KANAL - 1], m.channels[DIREKSIYON_KANAL - 1] = RC_GAZ, RC_NOTR
            self.rc.publish(m)
            self.don(0.1)
        m.channels[GAZ_KANAL - 1] = RC_NOTR
        for _ in range(5):
            self.rc.publish(m)
            self.don(0.1)
        m.channels[GAZ_KANAL - 1] = m.channels[DIREKSIYON_KANAL - 1] = OverrideRCIn.CHAN_RELEASE
        self.rc.publish(m)
        x, y, _ = self.poz()
        return (x - x0) * math.cos(h0) + (y - y0) * math.sin(h0)


def sonuc(ad, ok, ayrinti):
    print(f"{ad}: {ayrinti} -> {'GEÇTİ' if ok else 'KALDI'}", flush=True)
    return ok


def main():
    n = Test()
    a = n.bekle(lambda: n.durum is not None and n.durum.connected and n.odom is not None, BAGLANTI_BEKLE_S)
    if not sonuc("(a) /mavros/state bağlı", a, f"connected={n.durum.connected if n.durum else None}"):
        return 1
    # ArduPilot başlatmayı bitirmeden ("ArduPilot Ready") seçilen mod, açılışta INITIAL_MODE'a (MANUAL) geri döner.
    # RC girişi başlayınca mod kanalının (MODE_CH) ilk okuması da modu anahtarın konumuna (MANUAL) çeker:
    # bu yüzden mod ancak RC girişi geldikten sonra seçilir (gerçek araçta kumanda anahtarı aynı şekilde davranır).
    # GUIDED setpoint'leri EKF orijini oluşana kadar SESSİZCE atılır (ArduRover handle_set_position_target_local_ned:
    # "need ekf origin"): orijin GPS ile birkaç saniye sonra gelir; ev konumu (home) bunun işaretidir.
    hazir = n.bekle(lambda: n.durum.system_status >= MAV_STATE_STANDBY and n.rc_giris is not None
                    and len(n.rc_giris.channels) > 0 and n.ev is not None, GUIDED_BEKLE_S)
    if not sonuc("    FCU hazır (STANDBY + RC girişi + EKF orijini/home)", hazir,
                 f"system_status={n.durum.system_status} home={n.ev is not None}"):
        return 1
    n.don(RC_OTURMA_S)
    print(f"   mod={n.durum.mode} armed={n.durum.armed}; GUIDED bekleniyor (EKF) ...", flush=True)
    if not sonuc("    GUIDED moda geçiş", n.mod("GUIDED", GUIDED_BEKLE_S), f"mod={n.durum.mode}"):
        return 1
    if not sonuc("    arm", n.arm(True), f"armed={n.durum.armed}"):
        return 1
    n.don(1.0)
    if not sonuc("    arm sonrası hâlâ GUIDED", n.durum.mode == "GUIDED", f"mod={n.durum.mode}"):
        return 1
    ileri, _ = n.guided_sur(HIZ_MPS, 0.0)
    b = sonuc("(b) GUIDED hız setpoint'i", ileri >= MIN_ILERI_M, f"{ileri:.2f} m ileri (sınır >= {MIN_ILERI_M})")
    ileri_c, yaw = n.guided_sur(HIZ_MPS, DONUS_RPS)
    c = sonuc("(c) GUIDED + dönüş hızı (+ = sol)", yaw >= MIN_DONUS_DERECE,
              f"yaw {yaw:+.1f}° (sınır >= +{MIN_DONUS_DERECE}), {ileri_c:.2f} m")
    n.mod("MANUAL", 10.0)
    ileri_d = n.rc_sur()
    d = sonuc("(d) MANUAL + /mavros/rc/override", ileri_d >= MIN_ILERI_M, f"{ileri_d:.2f} m ileri (sınır >= {MIN_ILERI_M})")
    n.arm(False)
    ok = b and c and d
    print("SONUÇ:", "GEÇTİ" if ok else "KALDI")
    return 0 if ok else 1


if __name__ == "__main__":
    rclpy.init()
    try:
        kod = main()
    finally:
        rclpy.shutdown()
    sys.exit(kod)
