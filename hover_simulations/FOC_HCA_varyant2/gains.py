"""FOC_HCA_varyant2 HCA kazanç tasarımı (kullanıcı yöntemi) + model tanı değerleri.

    python3 gains.py [hca_kapali.csv]

Kullanıcı yöntemi (birincil, model/drive.hvr'deki 11/13/17/19 kazançları):
    ΔV    = Vdc·td·fsw = 310 V · 2 µs · 15 kHz = 9.3 V
    V_k   = (4/π)·ΔV/k                 ölü zaman gerilim harmoniği (faz-nötr = α)
    I_k   = HCA kapalı koşusunda faz-A akımının k. harmoniği (ham, 0.6–0.7 s)
    |X_k| = I_k / V_k                  ampirik tesis genliği
    |Ki_k| = 1/(τ·|X_k|), τ = 40 ms;   |Kp_k| = 0.1/|X_k|
    açı   = 28.91° (7. harmoniğin tasarım açısı, "orantılama"); faz bilgisi
            genliklerden çıkmaz, bu açı varyantın VARSAYIMIDIR.
5. ve 7. harmonik kazançları FOC_HCA ile birebir aynıdır (değiştirilmedi).

Tanı (kazançlarda kullanılmaz): FOC_HCA'daki tesis modeli, yani 1.2 kHz akım
döngüsü kapalı, yarım tik (16.7 µs) gecikme, dq modelinden harmonik dengesi
ile α→α tesis X_k. Model açısı ile kullanılan açı farkı (faz hatası) ±90°'nin
içindeyse HCA fazörü yine sönümlenir (hız ∝ cos(faz hatası)).

CSV verilirse I_k o koşudan hesaplanır; verilmezse aşağıdaki tablodaki
değerler kullanılır (FOC_HCA/metrics.txt ve FOC_HCA kapalı CSV'si).
"""
import sys

import numpy as np

# ── sistem ───────────────────────────────────────────────────────────────────
VDC, TD, FSW = 310.0, 2e-6, 15e3
DV = VDC * TD * FSW                       # 9.3 V
TAU = 0.040
FE = 100.0
T_CTRL = 1 / 30000
RS, LD, LQ, PSI, P = 3.1, 15.7e-3, 19.7e-3, 99e-3, 4
ORDERS = (5, 7, 11, 13, 17, 19)
ANG_USER_DEG = 28.91                      # 7. harmoniğin Ki/Kp açısı

# HCA kapalı faz-A harmonikleri [A], ham, 0.6–0.7 s. 5..13: FOC_HCA/metrics.txt;
# 17, 19: FOC_HCA kapalı CSV'sinden aynı FFT ile (metrics.txt'de yok).
I_OFF = {5: 18.252e-3, 7: 13.718e-3, 11: 6.963e-3, 13: 5.740e-3, 17: 3.606e-3, 19: 3.109e-3}

# FOC_HCA tasarımı (model/drive.hvr), değiştirilmeden kullanılır
FOC_HCA_GAINS = {5: (14.02, 3505.1, 0.3429), 7: (14.77, 3691.6, 0.5046)}


def harmonics_from_csv(path):
    import pandas as pd
    d = pd.read_csv(path, usecols=["Time", "main.drv.motor_pmsm.m.i_a"])
    t = d["Time"].values
    tg = np.arange(0.58, 0.7, 1e-6)
    x = np.interp(tg, t, d["main.drv.motor_pmsm.m.i_a"].values)[tg >= 0.6 - 1e-12]
    y = 2 * np.abs(np.fft.rfft(x)) / len(x)
    f = np.arange(len(y)) * 1e6 / len(x)
    return {k: y[np.argmin(np.abs(f - k * FE))] for k in ORDERS}


def plant_model(order, rpm=1500.0, tc=T_CTRL, td=T_CTRL / 2):
    """α→α tesis (A/V) k·fe'de: dq akım PI'ları kapalı, gecikme td (FOC_HCA ile aynı)."""
    bw = (1 / tc) / 25 * 2 * np.pi
    kpd, kid, kpq, kiq = LD * bw, RS * bw, LQ * bw, RS * bw
    we = rpm / 60 * 2 * np.pi * P
    w = order * we

    def H(nu):
        s = 1j * nu
        D = np.exp(-s * td)
        Z = np.array([[RS + LD * s, -we * LQ], [we * LD, RS + LQ * s]])
        C = np.diag([kpd + kid / s, kpq + kiq / s])
        return np.linalg.solve(Z + D * C, D * np.eye(2))

    U1 = np.array([0.5, -0.5j])
    U2 = np.array([0.5, 0.5j])
    I1 = H(w - we) @ U1
    I2 = H(w + we) @ U2
    return 0.5 * (I1[0] + 1j * I1[1]) + 0.5 * (I2[0] - 1j * I2[1])


def design(i_off):
    rows = []
    for k in ORDERS:
        vk = 4 / np.pi * DV / k
        x_emp = i_off[k] / vk
        xm = plant_model(k)
        ang_model = -np.degrees(np.angle(xm))        # Ki = 1/(τ·X) → açı = −∠X
        if k in FOC_HCA_GAINS:
            kp, ki, ang = FOC_HCA_GAINS[k]
            src = "FOC_HCA (model)"
            ang_deg = np.degrees(ang)
        else:
            ki = 1 / (TAU * x_emp)
            kp = 0.1 / x_emp
            ang_deg = ANG_USER_DEG
            src = "kullanıcı"
        err = ang_deg - ang_model                     # kullanılan − model-ideal
        # öngörülen sönüm: U̇ = −Ki·X·U → hız = |Ki||X|cos(hata) (Kp yolu hariç)
        rate = ki * abs(xm) * np.cos(np.radians(err))
        rows.append(dict(k=k, f=k * FE, vk=vk, ik=i_off[k], x_emp=x_emp, xm=abs(xm),
                         xm_ang=np.degrees(np.angle(xm)), ang_model=ang_model,
                         kp=kp, ki=ki, ang=ang_deg, err=err, src=src,
                         tau_pred=1 / rate if rate > 0 else float("inf"),
                         ki_model=1 / (TAU * abs(xm)), kp_model=0.1 / abs(xm)))
    return rows


if __name__ == "__main__":
    i_off = harmonics_from_csv(sys.argv[1]) if len(sys.argv) > 1 else I_OFF
    rows = design(i_off)
    print(f"ΔV = {DV:.2f} V, τ = {1e3 * TAU:.0f} ms, kullanıcı açısı = {ANG_USER_DEG}°")
    print(" k   f[Hz]  V_k[V]   I_k[mA]  |X|amp     |X|model  ∠X model  amp/model | "
          "kaynak           |Kp|    |Ki|     açı°   | model |Ki| ∠Ki°   faz hatası°  ±90°?  τ_öng[ms]")
    for r in rows:
        print(f"{r['k']:2d} {r['f']:6.0f} {r['vk']:7.4f} {1e3 * r['ik']:8.3f}  {r['x_emp']:.5f}  "
              f"{r['xm']:.5f}  {r['xm_ang']:8.2f}  {r['x_emp'] / r['xm']:6.3f}    | "
              f"{r['src']:15s} {r['kp']:6.2f} {r['ki']:8.1f} {r['ang']:7.2f}  | "
              f"{r['ki_model']:8.1f} {r['ang_model']:6.2f}   {r['err']:+8.2f}     "
              f"{'evet' if abs(r['err']) < 90 else 'HAYIR'}   {1e3 * r['tau_pred']:6.1f}")
    print("\nmodel/drive.hvr parametreleri (kp, kp_rad, ki, ki_rad):")
    for r in rows:
        a = np.radians(r["ang"])
        print(f"  {r['k']:2d}: {r['kp']:.2f}, {a:.4f}, {r['ki']:.1f}, {a:.4f}")
