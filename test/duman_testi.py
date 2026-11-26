#!/usr/bin/env python3
"""Duman testi: simülasyon (SITL + Gazebo) çalışırken rover'ın temel olarak sürülebildiğini doğrular.

Kontroller
  1. Arm edilmeden 5 sn boyunca araç yerinde kalır (kayma < 5 cm)
  2. MANUAL modda RC override ile 10 sn gaz verilince en az 1 m ilerler
  3. Bu süre boyunca devrilmez (|roll| < 20°)
Ölçüm Gazebo /odometry'den, komut MAVLink (MAVProxy 14551 çıkışı) üzerinden.
Çıkış kodu: 0 = GEÇTİ, 1 = KALDI.
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from rclpy.node import Node

MAVLINK = "udpin:0.0.0.0:14551"
BEKLE_S, SUR_S = 5.0, 10.0
KAYMA_SINIR_M, ILERI_SINIR_M, ROLL_SINIR_DERECE = 0.05, 1.0, 20.0
GAZ_PWM, NOTR_PWM = 1700, 1500


class Olcer(Node):
    def __init__(self):
        super().__init__("duman_testi")
        self.poz = None          # (x, y, roll_derece)
        self.create_subscription(Odometry, "/odometry", self._odom, 20)

    def _odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.poz = (p.x, p.y, math.degrees(roll))

    def bekle(self, sure_s, her_adim=None):
        bitis = time.monotonic() + sure_s
        while time.monotonic() < bitis:
            rclpy.spin_once(self, timeout_sec=0.02)
            if her_adim:
                her_adim()


def rc(mav, direksiyon, gaz):
    mav.mav.rc_channels_override_send(mav.target_system, mav.target_component, direksiyon, 0, gaz, 0, 0, 0, 0, 0)


def main():
    rclpy.init()
    n = Olcer()
    try:
        print("Odometri bekleniyor ...", flush=True)
        bitis = time.monotonic() + 120
        while n.poz is None and time.monotonic() < bitis:
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.poz is None:
            print("KALDI: /odometry gelmedi")
            return 1

        x0, y0, _ = n.poz
        kayma = [0.0]
        roll = [abs(n.poz[2])]

        def izle_roll():
            roll[0] = max(roll[0], abs(n.poz[2]))

        def izle_kayma():
            kayma[0] = max(kayma[0], math.hypot(n.poz[0] - x0, n.poz[1] - y0))
            izle_roll()
        n.bekle(BEKLE_S, izle_kayma)

        mav = mavutil.mavlink_connection(MAVLINK)
        if mav.wait_heartbeat(timeout=90) is None:
            print("KALDI: MAVLink heartbeat yok")
            return 1
        mav.set_mode_apm("MANUAL")
        for _ in range(10):
            mav.arducopter_arm()
            n.bekle(1.0)
            mav.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if mav.motors_armed():
                break
        if not mav.motors_armed():
            print("KALDI: arm edilemedi")
            return 1

        xs, ys, _ = n.poz
        son = [0.0]

        def sur():
            izle_roll()
            if time.monotonic() - son[0] > 0.1:
                rc(mav, NOTR_PWM, GAZ_PWM)
                son[0] = time.monotonic()
        n.bekle(SUR_S, sur)
        ileri = n.poz[0] - xs
        for _ in range(5):
            rc(mav, NOTR_PWM, NOTR_PWM)
            n.bekle(0.1)
        mav.arducopter_disarm()

        sonuclar = [
            ("arm öncesi kayma", f"{kayma[0]:.4f} m", kayma[0] < KAYMA_SINIR_M),
            ("ileri gidiş", f"{ileri:.2f} m", ileri >= ILERI_SINIR_M),
            ("en büyük |roll|", f"{roll[0]:.1f}°", roll[0] < ROLL_SINIR_DERECE),
        ]
        for ad, deger, ok in sonuclar:
            print(f"{ad:18s}: {deger:10s} {'GEÇTİ' if ok else 'KALDI'}")
        tamam = all(ok for *_, ok in sonuclar)
        print("SONUÇ:", "GEÇTİ" if tamam else "KALDI")
        return 0 if tamam else 1
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
