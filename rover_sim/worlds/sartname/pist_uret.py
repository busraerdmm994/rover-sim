#!/usr/bin/env python3
"""UGVC-10 şartnamesine göre şerit test pisti üretir (dünya adı rover_pist).

Kaynak: ~/Masaüstü/UGV/sartname_parkur.md (ICMTC 2026 UGVC-10 Rules 3, 4.2, 4.3 + SSS).
Dünyada yalnızca asfalt zemin, beyaz kenar çizgileri, beyaz daire çukurlar, güneş ve araç var.

Çıktı : sartname.sdf (bu klasörde; ÜRETİLMİŞ dosya, elle DÜZENLEMEYİN)
Kullanım (sadece standart kütüphane; host'ta ya da container'da):
    python3 pist_uret.py [--ayarlar YOL] [--arac-genislik M]
  Araç genişliği (çukur geçiş kontrolü) varsayılan olarak UGV ayarlar.json'daki arac.arac_genislik_m'dir.

Geometri: merkez hattı köşeleri yuvarlatılmış bir dikdörtgen; araç saat yönünün tersine (sola dönerek) gider.
Kenar k (0: +x, 1: +y, 2: -x, 3: -y) bir doğru parçası + sonundaki 90° sola köşe. Genişlik sadece doğrularda
değişir; köşelerde sabittir (kontrol edilir). Köşe yarıçapı İÇ çizginin yarıçapıdır; merkez hattı yarıçapı
ic_yaricap + genislik / 2. Çizgiler genişliğin iki ucunda, çizgi ekseni ±genislik/2'de.
Araç (0, 0)'da +x yönünde başlar; kenar 0'ın doğrusu x = -GERI_PAY_M'de başlar.
"""
import argparse
import json
import math
from pathlib import Path

KLASOR = Path(__file__).resolve().parent
UGV_AYARLAR = Path.home() / "Masaüstü" / "UGV" / "modul_serit" / "config" / "ayarlar.json"

# =====================================================================
# PARAMETRELER (tek yer). [ŞARTNAME] / [SSS] değiştirme; [VARSAYIM] simülasyon seçimi.
# =====================================================================
CIZGI_KALINLIK_M = 0.08          # [ŞARTNAME 4.2] ~8 cm düz beyaz çizgi
CUKUR_CAP_M = 0.60               # [ŞARTNAME 4.2] 60 cm çaplı dolu beyaz daire
GENISLIK_MIN_M, GENISLIK_MAX_M = 3.0, 6.0   # [ŞARTNAME 4.2] şerit genişliği 3–6 m
DONUS_MIN_M = 1.5                # [ŞARTNAME 4.2] dönüş yarıçapı >= 1,5 m
ILK_DUZ_M = 15.0                 # [ŞARTNAME 4.2] başlangıçtan ilk 15 m düz
TUR_HEDEF_M = 160.0              # [ŞARTNAME 4.2, SSS] tur uzunluğu (çevre) ~160 m
TUR_TOLERANS_M = 5.0             # [VARSAYIM] üretilen turun hedeften izinli farkı

KENAR_X_M, KENAR_Y_M = 52.0, 31.0   # [VARSAYIM] merkez hattı dikdörtgeninin dış ölçüleri (tur ~160 m çıkacak şekilde)
IC_YARICAP_M = 1.5               # [VARSAYIM] köşede iç çizginin yarıçapı (en zor durum = DONUS_MIN_M)
GERI_PAY_M = 2.0                 # [VARSAYIM] aracın arkasında kalan doğru (araç kenar 0'da 2. metrede)
# Genişlik profili [VARSAYIM]: her kenar için doğru başından (d, genişlik) noktaları; arası doğrusal,
# ilk noktadan önce / son noktadan sonra sabit. Kenar sonu genişliği = sonraki kenarın başı olmalı (köşe sabit).
GENISLIK_PROFILI = [
    [(0.0, 4.0)],                         # kenar 0 (başlangıç, +x): sabit 4 m
    [(0.0, 4.0), (6.0, 4.0), (16.0, 6.0)],  # kenar 1 (+y): 4 -> 6 m genişler
    [(0.0, 6.0), (16.0, 6.0), (28.0, 3.0)],  # kenar 2 (-x): 6 -> 3 m daralır (sonu dar bölüm)
    [(0.0, 3.0), (10.0, 3.0), (20.0, 4.0)],  # kenar 3 (-y): 3 -> 4 m
]
# Çukurlar [VARSAYIM]: (kenar, doğru başından d (m), merkez hattından yanal y (m, sol +), senaryo)
CUKURLAR = [
    (0, 24.0, 0.0, "serit ortasinda"),
    (0, 36.0, 1.2, "sol cizgiye yakin"),
    (1, 19.0, -2.1, "sag cizgiye yakin (6 m bolum)"),
    (2, 6.0, 1.2, "art arda iki: 1"),
    (2, 10.0, -1.2, "art arda iki: 2"),
    (2, 35.0, 0.55, "dar (3 m) bolumde"),
    (2, 42.0, 0.0, "kose girisinde"),
    (3, 16.0, -0.4, "genisleme bolgesinde"),
]
GECIS_PAY_M = 0.30               # [VARSAYIM] çukur yanındaki boşluk >= araç genişliği + bu pay
CIZGISIZ_ARALIKLAR = []          # [VARSAYIM] çizgisiz bölüm: [(kenar, d_bas, d_son), ...]; varsayılan yok (tüm tur çizgili)

ORNEK_ARALIK_M = 0.10            # [VARSAYIM] çizgi örnekleme adımı (köşelerde kutu parçası ~10 cm)
BOYA_KALINLIK_M = 0.002          # [VARSAYIM] çizgi / çukur kutusunun yüksekliği (zeminin hemen üstünde)
ZEMIN_BOYUT_M = 200.0            # [VARSAYIM] asfalt zemin kenarı
# Renkler gz'de DOĞRUSAL uzayda; görüntüde sRGB'ye çevrilir (doğrusal 0.09 -> ölçülen piksel ~76, çizgi ~217).
ASFALT_RGB = (0.09, 0.09, 0.095)  # [VARSAYIM] koyu gri, mat (doğrusal 0.22 ekranda orta gri ~115 çıktı)
BOYA_RGB = (0.90, 0.90, 0.90)    # [VARSAYIM] beyaz, mat
GUNES_YON = (0.15, 0.10, -1.0)   # [VARSAYIM] öğle güneşi, neredeyse dikey
GUNES_DIFFUSE = 0.85             # [VARSAYIM] beyaz çizgi doygunluğa girmesin
ORTAM_ISIK = 0.35                # [VARSAYIM] sahne ambient


# =====================================================================
# Geometri
# =====================================================================
def genislik(kenar, d):
    """Kenar k'nın doğru başından d metredeki şerit genişliği (profil, doğrusal ara değer)."""
    p = GENISLIK_PROFILI[kenar]
    if d <= p[0][0]:
        return p[0][1]
    for (d0, w0), (d1, w1) in zip(p, p[1:]):
        if d <= d1:
            return w0 + (w1 - w0) * (d - d0) / (d1 - d0)
    return p[-1][1]


def kose_yaricaplari():
    """Kenar k'nın sonundaki köşenin merkez hattı yarıçapı (iç çizgi IC_YARICAP_M)."""
    return [IC_YARICAP_M + GENISLIK_PROFILI[k][-1][1] / 2 for k in range(4)]


def kenarlar():
    """Her kenar: {bas (x, y), yon (rad), uzunluk (doğru), r (sondaki köşe yarıçapı)}."""
    r = kose_yaricaplari()
    olcu = [KENAR_X_M, KENAR_Y_M, KENAR_X_M, KENAR_Y_M]
    x, y, sonuc = -GERI_PAY_M, 0.0, []
    for k in range(4):
        yon = k * math.pi / 2
        uzunluk = olcu[k] - r[k - 1] - r[k]
        sonuc.append({"bas": (x, y), "yon": yon, "uzunluk": uzunluk, "r": r[k]})
        x += math.cos(yon) * uzunluk - math.sin(yon) * r[k] + math.cos(yon) * r[k]
        y += math.sin(yon) * uzunluk + math.cos(yon) * r[k] + math.sin(yon) * r[k]
    return sonuc


def kenar_noktasi(kn, d, yanal):
    """Kenar doğrusunda d metre ve yanal (sol +) kaymadaki dünya noktası."""
    c, s = math.cos(kn["yon"]), math.sin(kn["yon"])
    return kn["bas"][0] + c * d - s * yanal, kn["bas"][1] + s * d + c * yanal


def merkez_hatti():
    """Merkez hattı örnekleri [(x, y, yön, genişlik, çizgili_mi), ...] ve toplam uzunluk."""
    ornek, toplam = [], 0.0
    for k, kn in enumerate(kenarlar()):
        n = max(int(math.ceil(kn["uzunluk"] / ORNEK_ARALIK_M)), 1)
        for i in range(n):
            d = kn["uzunluk"] * i / n
            ornek.append((*kenar_noktasi(kn, d, 0.0), kn["yon"], genislik(k, d), cizgili(k, d)))
        son = kenar_noktasi(kn, kn["uzunluk"], 0.0)
        merkez = (son[0] - math.sin(kn["yon"]) * kn["r"], son[1] + math.cos(kn["yon"]) * kn["r"])
        m = max(int(math.ceil(kn["r"] * math.pi / 2 / ORNEK_ARALIK_M)), 1)
        for j in range(m):
            a = kn["yon"] + math.pi / 2 * j / m
            ornek.append((merkez[0] + kn["r"] * math.sin(a), merkez[1] - kn["r"] * math.cos(a), a,
                          GENISLIK_PROFILI[k][-1][1], cizgili(k, kn["uzunluk"])))
        toplam += kn["uzunluk"] + kn["r"] * math.pi / 2
    return ornek, toplam


def cizgili(kenar, d):
    """Bu nokta çizgisiz aralıkta değilse True."""
    return not any(k == kenar and a <= d <= b for k, a, b in CIZGISIZ_ARALIKLAR)


def cizgi_parcalari(ornek, taraf):
    """Bir kenar çizgisinin (taraf +1 sol/iç, -1 sağ/dış) kutu parçaları [(x, y, yön, boy), ...].
    Ardışık aynı doğrultudaki parçalar birleştirilir (doğrularda tek kutu)."""
    p = [(x - math.sin(a) * taraf * w / 2, y + math.cos(a) * taraf * w / 2, c) for x, y, a, w, c in ornek]
    p.append(p[0])
    parcalar = []
    for (x0, y0, c0), (x1, y1, _) in zip(p, p[1:]):
        if not c0:
            continue
        yon = math.atan2(y1 - y0, x1 - x0)
        ayni_yon = parcalar and math.cos(yon - parcalar[-1][2]) > 1 - 1e-9     # ±pi sarmasına dayanıklı
        if ayni_yon and parcalar[-1][3] == (x0, y0):
            parcalar[-1] = (parcalar[-1][0], parcalar[-1][1], yon, (x1, y1))
        else:
            parcalar.append((x0, y0, yon, (x1, y1)))
    return [((x0 + x1) / 2, (y0 + y1) / 2, yon, math.hypot(x1 - x0, y1 - y0)) for x0, y0, yon, (x1, y1) in parcalar]


# =====================================================================
# Kontroller (ihlalde hata)
# =====================================================================
def kontrol_et(toplam, arac_genislik):
    """Şartname ve çukur kısıtları. Hataların hepsini toplayıp SystemExit verir."""
    hatalar = []
    ks = kenarlar()
    for k in range(4):
        if GENISLIK_PROFILI[k][-1][1] != GENISLIK_PROFILI[(k + 1) % 4][0][1]:
            hatalar.append(f"kenar {k} sonu genisligi kenar {(k + 1) % 4} basi ile ayni olmali (kose sabit)")
        for _, w in GENISLIK_PROFILI[k]:
            if not GENISLIK_MIN_M <= w <= GENISLIK_MAX_M:
                hatalar.append(f"kenar {k}: genislik {w} m, {GENISLIK_MIN_M}-{GENISLIK_MAX_M} disinda")
        if ks[k]["uzunluk"] <= GENISLIK_PROFILI[k][-1][0]:
            hatalar.append(f"kenar {k}: dogru {ks[k]['uzunluk']:.1f} m, profil noktalari sigmiyor")
    if IC_YARICAP_M < DONUS_MIN_M:
        hatalar.append(f"IC_YARICAP_M {IC_YARICAP_M} < {DONUS_MIN_M}")
    if ks[0]["uzunluk"] - GERI_PAY_M < ILK_DUZ_M:
        hatalar.append(f"ilk duz {ks[0]['uzunluk'] - GERI_PAY_M:.1f} m < {ILK_DUZ_M} m")
    if abs(toplam - TUR_HEDEF_M) > TUR_TOLERANS_M:
        hatalar.append(f"tur {toplam:.1f} m, hedef {TUR_HEDEF_M} +/- {TUR_TOLERANS_M}")
    hatalar += [h for c in CUKURLAR for h in cukur_hatalari(c, ks, arac_genislik)]
    if hatalar:
        raise SystemExit("Pist kontrolu KALDI:\n  " + "\n  ".join(hatalar))


def cukur_hatalari(cukur, ks, arac_genislik):
    """Tek çukur: doğru içinde, ilk 15 m'de değil, çizgilere değmiyor, bir yanında araç + pay boşluk var."""
    k, d, y, ad = cukur
    r, hatalar = CUKUR_CAP_M / 2, []
    if not (0 <= d - r and d + r <= ks[k]["uzunluk"]):
        hatalar.append(f"cukur '{ad}': kenar {k} dogrusu disinda (d={d})")
    if k == 0 and d - r < GERI_PAY_M + ILK_DUZ_M:
        hatalar.append(f"cukur '{ad}': ilk {ILK_DUZ_M} m icinde")
    ic = genislik(k, d) / 2 - CIZGI_KALINLIK_M / 2          # çizgi iç kenarı
    sol, sag = ic - (y + r), (y - r) + ic
    if min(sol, sag) < 0:
        hatalar.append(f"cukur '{ad}': cizgiye degiyor")
    if max(sol, sag) < arac_genislik + GECIS_PAY_M:
        hatalar.append(f"cukur '{ad}': gecis {max(sol, sag):.2f} m < arac {arac_genislik} + pay {GECIS_PAY_M}")
    return hatalar


# =====================================================================
# SDF
# =====================================================================
def renk(rgb):
    return " ".join(f"{v:g}" for v in rgb) + " 1"


def boya_malzeme():
    return (f"<material><ambient>{renk(BOYA_RGB)}</ambient><diffuse>{renk(BOYA_RGB)}</diffuse>"
            "<specular>0.05 0.05 0.05 1</specular></material>")


def cizgi_sdf(parcalar):
    """Çizgi kutuları tek statik modelde, ayrı görseller (çarpışma yok)."""
    g = []
    for i, (x, y, yon, boy) in enumerate(parcalar):
        g.append(f"""        <visual name="c{i}">
          <pose>{x:.4f} {y:.4f} {BOYA_KALINLIK_M / 2:g} 0 0 {yon:.6f}</pose>
          <geometry><box><size>{boy + 0.01:.4f} {CIZGI_KALINLIK_M:g} {BOYA_KALINLIK_M:g}</size></box></geometry>
          {boya_malzeme()}
        </visual>""")
    return "\n".join(g)


def cukur_sdf(ks):
    g = []
    for i, (k, d, y, ad) in enumerate(CUKURLAR):
        x, yy = kenar_noktasi(ks[k], d, y)
        g.append(f"""        <visual name="cukur{i}"><!-- {ad} -->
          <pose>{x:.4f} {yy:.4f} {BOYA_KALINLIK_M / 2:g} 0 0 0</pose>
          <geometry><cylinder><radius>{CUKUR_CAP_M / 2:g}</radius><length>{BOYA_KALINLIK_M:g}</length></cylinder></geometry>
          {boya_malzeme()}
        </visual>""")
    return "\n".join(g)


def varsayim_blogu(toplam, arac_genislik):
    """Çıktının başındaki yorum: [VARSAYIM] değerleri ve özet."""
    s = [f"  Tur (merkez hatti): {toplam:.1f} m | kose merkez yaricaplari: "
         + ", ".join(f"{r:.2f}" for r in kose_yaricaplari()) + " m",
         f"  [VARSAYIM] KENAR_X_M x KENAR_Y_M = {KENAR_X_M} x {KENAR_Y_M} (merkez hatti dikdortgeni)",
         f"  [VARSAYIM] IC_YARICAP_M = {IC_YARICAP_M} (kosede ic cizgi yaricapi), GERI_PAY_M = {GERI_PAY_M}",
         f"  [VARSAYIM] GENISLIK_PROFILI = {GENISLIK_PROFILI}",
         "  [VARSAYIM] genislik cizgi eksenleri arasi olculur",
         f"  [VARSAYIM] CUKURLAR = {[(k, d, y) for k, d, y, _ in CUKURLAR]}",
         f"  [VARSAYIM] GECIS_PAY_M = {GECIS_PAY_M} (arac genisligi {arac_genislik} m, UGV ayarlar.json)",
         f"  [VARSAYIM] CIZGISIZ_ARALIKLAR = {CIZGISIZ_ARALIKLAR}",
         f"  [VARSAYIM] ASFALT_RGB = {ASFALT_RGB}, BOYA_RGB = {BOYA_RGB}, BOYA_KALINLIK_M = {BOYA_KALINLIK_M}",
         f"  [VARSAYIM] GUNES_YON = {GUNES_YON}, GUNES_DIFFUSE = {GUNES_DIFFUSE}, ORTAM_ISIK = {ORTAM_ISIK}",
         f"  [SARTNAME] cizgi {CIZGI_KALINLIK_M} m, cukur capi {CUKUR_CAP_M} m, genislik {GENISLIK_MIN_M}-{GENISLIK_MAX_M} m,"
         f" donus >= {DONUS_MIN_M} m, ilk {ILK_DUZ_M} m duz, tur ~{TUR_HEDEF_M} m"]
    return "\n".join(s)


def dunya_sdf(arac_genislik):
    ornek, toplam = merkez_hatti()
    kontrol_et(toplam, arac_genislik)
    ks = kenarlar()
    parcalar = cizgi_parcalari(ornek, +1) + cizgi_parcalari(ornek, -1)
    sablon = (KLASOR / "dunya_sablon.sdf").read_text(encoding="utf-8")
    return sablon.format(
        varsayimlar=varsayim_blogu(toplam, arac_genislik),
        ortam=renk((ORTAM_ISIK,) * 3), gunes=renk((GUNES_DIFFUSE,) * 3),
        gunes_yon=" ".join(f"{v:g}" for v in GUNES_YON),
        zemin=f"{ZEMIN_BOYUT_M:g} {ZEMIN_BOYUT_M:g} 0.1", asfalt=renk(ASFALT_RGB),
        cizgiler=cizgi_sdf(parcalar), cukurlar=cukur_sdf(ks)), toplam, len(parcalar)


def arac_genisligi(arg):
    """--arac-genislik verilmişse o, yoksa UGV ayarlar.json'daki arac.arac_genislik_m."""
    if arg.arac_genislik is not None:
        return arg.arac_genislik
    yol = Path(arg.ayarlar).expanduser()
    if not yol.exists():
        raise SystemExit(f"{yol} yok: --ayarlar YOL ya da --arac-genislik M verin")
    return float(json.loads(yol.read_text(encoding="utf-8"))["arac"]["arac_genislik_m"])


def main():
    ap = argparse.ArgumentParser(description="UGVC-10 sartname pistini uretir (sartname.sdf)")
    ap.add_argument("--ayarlar", default=str(UGV_AYARLAR), help="UGV ayarlar.json (arac.arac_genislik_m)")
    ap.add_argument("--arac-genislik", type=float, help="arac genisligi (m); verilirse ayarlar okunmaz")
    arg = ap.parse_args()
    sdf, toplam, n = dunya_sdf(arac_genisligi(arg))
    (KLASOR / "sartname.sdf").write_text(sdf, encoding="utf-8")
    print(f"sartname.sdf yazildi: tur {toplam:.1f} m, {n} cizgi parcasi, {len(CUKURLAR)} cukur")


if __name__ == "__main__":
    main()
