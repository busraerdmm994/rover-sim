#!/usr/bin/env python3
"""cv_bridge testi: sim ZED görüntüsü (rgb8) cv_bridge ile bgr8'e doğru çevriliyor mu?

Gazebo (zed:=true) çalışırken container içinde: python3 ~/test/cv_bridge_testi.py [kayit.png]
Kontrol: görüntünün üst bandı gökyüzü (mavi): bgr8'de kanal 0 (B) > kanal 2 (R). Kanallar ters çevrilmişse KALDI.
Çıkış kodu 0 = GEÇTİ, 1 = KALDI.
"""
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

TOPIC = "/zed/zed_node/rgb/color/rect/image"
GOKYUZU_BANDI = 0.15          # görüntünün üst %15'i (eğim küçükken gökyüzü)


def main():
    rclpy.init()
    n = rclpy.create_node("cv_bridge_testi")
    kare = {}
    n.create_subscription(Image, TOPIC, lambda m: kare.setdefault("m", m), 10)
    while "m" not in kare:
        rclpy.spin_once(n, timeout_sec=1.0)
    m = kare["m"]
    g = CvBridge().imgmsg_to_cv2(m, desired_encoding="bgr8")
    ust = g[: int(g.shape[0] * GOKYUZU_BANDI)].reshape(-1, 3).mean(0)
    ok = g.shape == (m.height, m.width, 3) and g.dtype == np.uint8 and ust[0] > ust[2]
    print(f"kaynak kodlama={m.encoding} -> bgr8 {g.shape} {g.dtype}; gokyuzu ort. B={ust[0]:.0f} G={ust[1]:.0f} "
          f"R={ust[2]:.0f} -> {'GEÇTİ' if ok else 'KALDI'}")
    if len(sys.argv) > 1:
        cv2.imwrite(sys.argv[1], g)
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
