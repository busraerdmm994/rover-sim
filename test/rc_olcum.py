#!/usr/bin/env python3
"""SITL RC ölçümü (sim.launch.py çalışırken, container içinde): sim profilinin pixhawk.* değerleri için.

MANUAL + /mavros/rc/override, gerçek aracın ayarlarıyla aynı PWM farkları (ayarlar_ornek.json):
  (a) gaz = RC3_TRIM + RC3_DZ + gaz_max_pwm_fark, direksiyon trim  -> kararlı hız = hiz_tam_pwm_mps
  (b) aynı gaz + direksiyon = RC1_TRIM - (RC1_DZ + direksiyon_max_pwm_fark) -> dönüş yönü (+ = sol) = direksiyon_isaret
  (c) aynı gaz + küçük direksiyon farkları -> dönüş hızı (açık döngü PWM -> rad/s eşlemesi)
  "olu_bolge" argümanıyla yalnız (d): sim hız sınırındaki gazla (sim profili: 0,5 m/s) direksiyon PWM'i trim'den
  0..DZ+19 arası ham farklarla -> ölü bölge içinde/kenarında dönüş hızı; gaz için de trim'den küçük farklar -> hız.
Ölçüm Gazebo /odometry'den, SİM saatiyle (mesaj zaman damgası). Sonunda override bırakılır ve araç DISARM edilir.
Bu betik yalnız SİM içindir (arm/disarm eder); gerçek araçta çalıştırılmaz.
"""
import math
import sys

import rclpy
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool
from nav_msgs.msg import Odometry
from rclpy.node import Node

GAZ_KANAL, DIREKSIYON_KANAL = 3, 1
TRIM, DZ = 1500, 30                      # SITL RC1/RC3 (MAVROS'tan okundu)
GAZ_FARK, DIREKSIYON_FARK = 290, 220     # ayarlar_ornek.json pixhawk.gaz_max_pwm_fark / direksiyon_max_pwm_fark
EK_DIREKSIYON_FARKLARI = (10, 20, 40, 80)  # (c): DZ kenarından küçük farklar
OLU_BOLGE_DIREKSIYON = (0, 15, 29, 30, 31, 32, 35, 40, 49)   # (d): trim'den HAM fark (DZ dahil)
OLU_BOLGE_GAZ = (0, 29, 30, 31, 35, 40)                        # (d): trim'den HAM fark, direksiyon trim
SIM_GAZ_FARK = 165                       # sim profili 0,5 m/s: eski pwm_hesapla -> trim + DZ + 290 * 0,5/0,88 (= 1695)
SURUS_S, OLCUM_S = 8.0, 4.0              # sim saniyesi; hız son OLCUM_S'de ölçülür (ivmelenme dışarıda)


def sn(st):
    return st.sec + st.nanosec * 1e-9


class Olcum(Node):
    def __init__(self):
        super().__init__("rc_olcum")
        self.durum, self.odom = None, []
        self.create_subscription(State, "/mavros/state", lambda m: setattr(self, "durum", m), 10)
        self.create_subscription(Odometry, "/odometry", lambda m: self.odom.append(m), 50)
        self.rc = self.create_publisher(OverrideRCIn, "/mavros/rc/override", 10)
        self.arm_srv = self.create_client(CommandBool, "/mavros/cmd/arming")

    def bekle(self, kosul, s=60.0):
        n = int(s / 0.05)
        for _ in range(n):
            if kosul():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return kosul()

    def arm(self, deger):
        self.arm_srv.wait_for_service(timeout_sec=10.0)
        for _ in range(8):
            f = self.arm_srv.call_async(CommandBool.Request(value=deger))
            rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
            if self.bekle(lambda: self.durum.armed == deger, 3.0):
                return True
        return False

    def sur(self, gaz, direksiyon):
        """SURUS_S sim saniyesi override; son OLCUM_S'deki odometri -> (hız m/s, dönüş hızı rad/s, + = sol)."""
        m = OverrideRCIn()
        m.channels = [OverrideRCIn.CHAN_NOCHANGE] * len(m.channels)
        self.odom.clear()
        self.bekle(lambda: self.odom, 5.0)
        t0 = sn(self.odom[-1].header.stamp)
        while sn(self.odom[-1].header.stamp) - t0 < SURUS_S:
            m.channels[GAZ_KANAL - 1], m.channels[DIREKSIYON_KANAL - 1] = gaz, direksiyon
            self.rc.publish(m)
            for _ in range(2):
                rclpy.spin_once(self, timeout_sec=0.05)
        son = [o for o in self.odom if sn(o.header.stamp) >= sn(self.odom[-1].header.stamp) - OLCUM_S]
        a, b = son[0], son[-1]
        dt = sn(b.header.stamp) - sn(a.header.stamp)
        yaw = [2 * math.atan2(o.pose.pose.orientation.z, o.pose.pose.orientation.w) for o in son]
        donus = sum(math.atan2(math.sin(q - p), math.cos(q - p)) for p, q in zip(yaw, yaw[1:]))
        yol = sum(math.hypot(q.pose.pose.position.x - p.pose.pose.position.x,
                             q.pose.pose.position.y - p.pose.pose.position.y) for p, q in zip(son, son[1:]))
        return yol / dt, donus / dt

    def birak(self):
        m = OverrideRCIn()
        m.channels = [OverrideRCIn.CHAN_NOCHANGE] * len(m.channels)
        m.channels[GAZ_KANAL - 1], m.channels[DIREKSIYON_KANAL - 1] = TRIM, TRIM
        for _ in range(20):
            self.rc.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)
        m.channels[GAZ_KANAL - 1] = m.channels[DIREKSIYON_KANAL - 1] = OverrideRCIn.CHAN_RELEASE
        for _ in range(3):
            self.rc.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = Olcum()
    try:
        if not n.bekle(lambda: n.durum is not None and n.durum.connected and n.durum.mode == "MANUAL", 120.0):
            print("MAVROS bağlı / MANUAL değil", n.durum)
            return 1
        if not n.arm(True):
            print("arm edilemedi")
            return 1
        if sys.argv[1:] == ["olu_bolge"]:
            gaz = TRIM + DZ + SIM_GAZ_FARK
            for f in OLU_BOLGE_DIREKSIYON:
                v, w = n.sur(gaz, TRIM - f)
                print(f"(d) gaz {gaz}, direksiyon trim-{f} ({TRIM - f}): hiz {v:.3f} m/s, donus {w:+.3f} rad/s")
            for f in OLU_BOLGE_GAZ:
                v, w = n.sur(TRIM + f, TRIM)
                print(f"(d) gaz trim+{f} ({TRIM + f}), direksiyon trim: hiz {v:.3f} m/s")
            return 0
        gaz = TRIM + DZ + GAZ_FARK
        v, w = n.sur(gaz, TRIM)
        print(f"(a) gaz {gaz}, direksiyon {TRIM}: hiz {v:.3f} m/s, donus {w:+.3f} rad/s")
        dr = TRIM - (DZ + DIREKSIYON_FARK)
        v2, w2 = n.sur(gaz, dr)
        print(f"(b) gaz {gaz}, direksiyon {dr} (trim - fark): hiz {v2:.3f} m/s, donus {w2:+.3f} rad/s "
              f"-> {'SOL' if w2 > 0 else 'SAG'} (direksiyon_isaret {-1 if w2 > 0 else 1})")
        for fark in EK_DIREKSIYON_FARKLARI:      # (c) açık döngü eşlemesi: küçük farklarda dönüş hızı
            v3, w3 = n.sur(gaz, TRIM - (DZ + fark))
            print(f"(c) direksiyon fark {fark}: hiz {v3:.3f} m/s, donus {w3:+.3f} rad/s")
        return 0
    finally:
        n.birak()
        n.arm(False)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
