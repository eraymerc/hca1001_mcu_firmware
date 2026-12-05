"""Bizim IGBT inverter + firmware V/f modeli: metrikler ve grafikler.

    python3 plot.py --a A/simulation_output.csv [--a-td0 A_td0/simulation_output.csv] \\
        --ss0 ss_0Nm/simulation_output.csv --ss1 ss_1Nm/... --ss3 ss_3Nm/... \\
        --rampa ss_rampa/simulation_output.csv \\
        [--foc-off foc_hca_run/off/simulation_output.csv --foc-on foc_hca_run/on/...] \\
        [--v2-metrics ../../FOC_HCA_varyant2/metrics.txt] [--out çıktı_klasörü]

Çıktı klasörü verilmezse metrics.txt ve PNG'ler bu betiğin yanına yazılır.

  fw_vf_baslatma.png  : deck A (openloop_fw.hvr), duruştan kalkış
  fw_vf_hiz_tork.png  : deck B (openloop_fw_ss_*.hvr): hız, tork, δ (kaymaya kadar)
  fw_vf_avlanma.png   : 0 N·m uzun koşu ve yavaş yük rampası: hız salınımı, δ
  fw_vf_faz_akimi.png : faz akımları, son 3 periyot: V/f (0 N·m, rampada ~1 N·m), FOC
  fw_vf_fft.png       : faz-A akımı FFT'si 0..2.5 kHz, 6k±1 işaretli
  fw_vf_kayip.png     : bakır kaybı dökümü (temel / harmonik 2..40 / PWM bandı)
  fw_vf_genel.png     : yavaş yük rampası koşusunun genel görünümü

Tanımlar FOC_HCA/plot.py ve FOC_HCA_varyant2/plot.py ile aynıdır: 1 MHz düzgün
ızgara, pencere tam sayıda temel periyot, genlik 2|Y|/N,
THD(3..13) = √Σ(h=3,5,..,13)²/A1, THD(2..40) = √Σ_{2..40}A_h²/A1,
THD(≤2 kHz) = √Σ_{2..20}A_h²/A1 (fe = 100 Hz). Ek: "tüm kutular ≤2 kHz" = temel
dışındaki bütün FFT kutuları (avlanma yan bantları dahil). Bakır kaybı
P_cu = 1.5·Rs·ΣÂ_h²; zaman alanından Rs·ort(ia²+ib²+ic²) ile karşılaştırılır,
aradaki fark 40. harmonik üstü (PWM bandı) kısımdır.

V/f sürücüsü bu motorda avlanır (düşük frekanslı hız/δ salınımı), yük altında
da kayar. Bu yüzden yüklü noktalar "periyot periyot" (10 ms = bir temel periyot)
fazörlerle verilir; tek bir FFT yalnızca salınımın doymuş olduğu boşta koşuda
ve tam sayıda salınım periyodu içeren pencerede kullanılır.
"""
import argparse
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

# ── Model / firmware sabitleri ───────────────────────────────────────────────
RS, PP, BV = 3.1, 4, 5e-5
VDC, TD, FSW = 310.0, 2e-6, 15e3
DV_LEG = VDC * TD * FSW                 # 9.3 V
DV1 = 4 / np.pi * DV_LEG                # 11.84 V
V_ALIGN = 10.0
RPM_REF = 1500.0
FE = RPM_REF / 60 * PP                  # 100 Hz
TP = 1 / FE
W_FINAL = RPM_REF * np.pi / 30
FS = 1e6
T_CTRL = 1 / 30000
RPM = 60 / (2 * np.pi)
T_REL = 0.70
HARM = [3, 5, 7, 9, 11, 13]
KEY_H = [5, 7, 11, 13, 17, 19, 23, 25]
SUB = "bizim IGBT inverter + firmware V/f: 310 V, 15 kHz, 2 µs ölü zaman, 30 kHz kontrol"

ap = argparse.ArgumentParser()
for k in ("a", "ss0", "ss1", "ss3", "rampa"):
    ap.add_argument("--" + k, required=True)
ap.add_argument("--a-td0")
ap.add_argument("--foc-off")
ap.add_argument("--foc-on")
ap.add_argument("--v2-metrics")
ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__)))
args = ap.parse_args()
OUT = args.out
os.makedirs(OUT, exist_ok=True)
lines = []
pr = lines.append
P = "main.drv."


def load(path):
    hdr = pd.read_csv(path, nrows=0).columns
    d = pd.read_csv(path, usecols=[c for c in hdr if c == "Time" or c.startswith(P)])
    r = {"t": d["Time"].values}
    for c in d.columns:
        if c != "Time":
            r[c[len(P):]] = d[c].values
    if "theta_cmd" in r:
        r["theta_cmd"] = np.unwrap(r["theta_cmd"])
    if "motor_pmsm.m.i_a" in r:
        r["ia"], r["ib"], r["ic"] = r["motor_pmsm.m.i_a"], r["motor_pmsm.m.i_b"], r["motor_pmsm.m.i_c"]
    return r


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def deg(z):
    return np.degrees(np.angle(z))


def gridded(r, keys, t0, t1):
    tg = t0 + np.arange(int(round((t1 - t0) * FS))) / FS
    return tg, {k: np.interp(tg, r["t"], r[k]) for k in keys}


def spec(x):
    n = len(x)
    c = 2 * np.fft.rfft(x) / n
    return np.arange(len(c)) * FS / n, c


def harm_table(x):
    f, c = spec(x)
    a = np.abs(c)
    df = f[1]
    A = {h: a[int(round(h * FE / df))] for h in range(1, 41)}
    a1 = A[1]
    m2k = (f > 0) & (f <= 2000) & (np.arange(len(f)) != int(round(FE / df)))
    return {"f": f, "a": a, "A": A, "a1": a1, "c1": c[int(round(FE / df))],
            "thd": 100 * np.sqrt(sum(A[h] ** 2 for h in HARM)) / a1,
            "thd40": 100 * np.sqrt(sum(A[h] ** 2 for h in range(2, 41))) / a1,
            "thd2k": 100 * np.sqrt(sum(A[h] ** 2 for h in range(2, 21))) / a1,
            "tdd2k": 100 * np.sqrt(np.sum(a[m2k] ** 2)) / a1}


def tone(x, dt, fr):
    n = len(x)
    y = 2 * np.abs(np.fft.rfft(x - x.mean())) / n
    ff = np.arange(len(y)) / (n * dt)
    return y[np.argmin(np.abs(ff - fr))]


def window_metrics(r, t0, t1, ol=True):
    """FFT ve kayıp metrikleri, [t0, t1) tam sayıda temel periyot."""
    keys = ["ia", "ib", "ic", "torque_em", "omega", "t_load"] + (
        ["van", "vbn", "m_a", "theta_cmd", "v_amp", "delta_deg"] if ol else [])
    tg, g = gridded(r, keys, t0, t1)
    res = {"tg": tg, **g}
    res["h"] = harm_table(g["ia"])
    A = res["h"]["A"]
    res["pcu_f"] = 1.5 * RS * A[1] ** 2
    res["pcu_h"] = 1.5 * RS * sum(A[h] ** 2 for h in range(2, 41))
    res["pcu_td"] = RS * np.mean(g["ia"] ** 2 + g["ib"] ** 2 + g["ic"] ** 2)
    res["pcu_thd"] = res["pcu_f"] * (1 + (res["h"]["thd40"] / 100) ** 2)
    # üç faz Parseval dökümü: temel / harmonik 2..40 / ara harmonik + DC (≤ 40.5·fe;
    # avlanma yan bantları) / PWM bandı (> 40.5·fe). Toplamı = Rs·ort(ia²+ib²+ic²).
    n = len(tg)
    fb = np.arange(n // 2 + 1) * FS / n
    hb = np.zeros(len(fb), bool)
    hb[[int(round(h * FE * (t1 - t0))) for h in range(2, 41)]] = True
    b1 = int(round(FE * (t1 - t0)))
    parts = {"f3": 0.0, "h3": 0.0, "sb": 0.0, "pwm": 0.0}
    for ph in ("ia", "ib", "ic"):
        X = np.fft.rfft(g[ph]) / n
        pw = 2 * np.abs(X) ** 2
        pw[0] = np.abs(X[0]) ** 2
        parts["f3"] += RS * pw[b1]
        parts["h3"] += RS * pw[hb].sum()
        low = (fb <= 40.5 * FE) & ~hb
        low[b1] = False
        parts["sb"] += RS * pw[low].sum()
        parts["pwm"] += RS * pw[fb > 40.5 * FE].sum()
    for k_, v_ in parts.items():
        res["pcu_" + k_] = v_
    res["tl_mean"] = g["t_load"].mean()
    tk = np.arange(np.ceil(t0 / T_CTRL), np.floor(t1 / T_CTRL)) * T_CTRL
    tek = np.interp(tk, r["t"], r["torque_em"])
    res["te_mean"] = g["torque_em"].mean()
    res["te_tt"], res["te_std"] = np.ptp(tek), tek.std()
    res["te6"], res["te12"] = tone(tek, T_CTRL, 6 * FE), tone(tek, T_CTRL, 12 * FE)
    wd = np.interp(tg, r["t"], r["w_dev"]) * RPM
    res["rpm_mean"] = g["omega"].mean() * RPM
    res["rpm_tt"], res["rpm_std"] = np.ptp(wd), wd.std()
    # baskın alt-temel hız salınımı (avlanma), 30 kHz örnekler, 10 s'ye sıfır dolgulu FFT
    wk_ = np.interp(tk, r["t"], r["omega"]) * RPM
    nz = int(10.0 / T_CTRL)
    yh = np.abs(np.fft.rfft((wk_ - wk_.mean()) * np.hanning(len(wk_)), nz))
    fh = np.arange(len(yh)) / (nz * T_CTRL)
    mh = (fh > 1.0) & (fh < 50.0)
    res["hunt_f"] = fh[mh][np.argmax(yh[mh])]
    res["p_em"] = np.mean(g["torque_em"] * g["omega"])
    res["p_b"] = BV * np.mean(g["omega"] ** 2)
    if ol:
        m = (r["t"] >= t0) & (r["t"] <= t1)
        res["p_bus"] = np.trapezoid(VDC * r["i_bus"][m], r["t"][m]) / (r["t"][m][-1] - r["t"][m][0])
        vcn = -g["van"] - g["vbn"]
        res["p_motor"] = np.mean(g["van"] * g["ia"] + g["vbn"] * g["ib"] + vcn * g["ic"])
        res["V_app"] = spec(g["van"])[1][int(round(FE * (t1 - t0)))]
        res["V_ccr"] = spec(g["m_a"] * VDC / 2)[1][int(round(FE * (t1 - t0)))]
        res["V_ctl"] = spec(-g["v_amp"] * np.sin(g["theta_cmd"]))[1][int(round(FE * (t1 - t0)))]
        res["I1"] = res["h"]["c1"]
        res["dl_mean"], res["dl_tt"] = g["delta_deg"].mean(), np.ptp(g["delta_deg"])
    return res


def per_period(r, t0, t1):
    """Her temel periyot (10 ms) için fazörler ve kayıplar."""
    n = int(np.floor((t1 - t0) / TP + 1e-9))
    tg, g = gridded(r, ["ia", "ib", "ic", "van", "m_a", "torque_em", "t_load", "omega", "delta_deg"],
                    t0, t0 + n * TP)
    N = int(round(TP * FS))
    out = {k: [] for k in ("t", "tl", "te", "rpm", "dl", "I1", "I5", "I7", "thd40", "phi", "dV", "dVang",
                           "Vapp", "Vccr", "pcu_f", "pcu_h", "pcu_td")}
    for k in range(n):
        s = slice(k * N, (k + 1) * N)
        c = 2 * np.fft.rfft(g["ia"][s]) / N
        va = (2 * np.fft.rfft(g["van"][s]) / N)[1]
        vc = (2 * np.fft.rfft(g["m_a"][s] * VDC / 2) / N)[1]
        A = np.abs(c[:41])
        out["t"].append(tg[s][0] + TP / 2)
        out["tl"].append(g["t_load"][s].mean())
        out["te"].append(g["torque_em"][s].mean())
        out["rpm"].append(g["omega"][s].mean() * RPM)
        out["dl"].append(g["delta_deg"][s].mean())
        out["I1"].append(A[1])
        out["I5"].append(A[5])
        out["I7"].append(A[7])
        out["thd40"].append(100 * np.sqrt(np.sum(A[2:41] ** 2)) / A[1])
        out["phi"].append(deg(c[1] / va))
        out["dV"].append(abs(va - vc))
        out["dVang"].append(deg((va - vc) / c[1]))
        out["Vapp"].append(abs(va))
        out["Vccr"].append(abs(vc))
        out["pcu_f"].append(1.5 * RS * A[1] ** 2)
        out["pcu_h"].append(1.5 * RS * np.sum(A[2:41] ** 2))
        out["pcu_td"].append(RS * np.mean(g["ia"][s] ** 2 + g["ib"][s] ** 2 + g["ic"][s] ** 2))
    return {k: np.array(v) for k, v in out.items()}


def slip_time(r, t_from=T_REL):
    """İlk kayma: δ'nın 180°'yi geçtiği an (hız hatası değil: avlanma da büyük hız hatası verir)."""
    m = r["t"] >= t_from
    dl = r["delta_deg"][m]
    if not (dl > 180.0).any():
        return None
    j = np.argmax(dl > 180.0)
    return r["t"][m][j], r["t_load"][m][j]


def rng(x):
    return f"{np.min(x):.3f}..{np.median(x):.3f}..{np.max(x):.3f}"


# ═════════════════════════════════════════════════════════════════════════════
#  Deck A: duruştan kalkış
# ═════════════════════════════════════════════════════════════════════════════
RA = load(args.a)
RA0 = load(args.a_td0) if args.a_td0 else None
pr("=" * 110)
pr(f"Bizim IGBT inverter + firmware V/f (CONTROL_TYPE_OPENLOOP) — {SUB}")
pr(f"Ölü zaman: ΔV_bacak = Vdc·td·fsw = {DV_LEG:.2f} V; faz temel bileşeninde (4/π)·ΔV = {DV1:.2f} V; "
   f"DC hizalama vektöründe (+V, −V/2, −V/2) faz A'da (4/3)·ΔV = {4 / 3 * DV_LEG:.2f} V > V_ALIGN = {V_ALIGN:g} V")
pr("Format: aralıklar min..medyan..maks")
pr("=" * 110)
pr("[A] openloop_fw.hvr — duruştan kalkış (hizalama 0.1 + 0.2 s, rampa 400 rpm/s), 2 µs ölü zaman")
pr(f"    {len(RA['t'])} satır, t_son = {RA['t'][-1]:.3f} s")
iab = np.maximum.reduce([np.abs(RA["ia"]), np.abs(RA["ib"]), np.abs(RA["ic"])])
for name, (t0, t1) in (("hizalama 1 (θ=−90°)", (0.0, 0.1)), ("hizalama 2 (θ=0)", (0.1, 0.3)),
                       ("rampa 0.3–0.85 s", (0.3, 0.85)), ("rampa 0.85–1.6 s", (0.85, 1.61))):
    m = (RA["t"] >= t0) & (RA["t"] < t1)
    pr(f"    {name:20s}: max|i| {iab[m].max() * 1e3:8.2f} mA, ort i_d {RA['motor_i_d'][m].mean():+.4f} A, rotor "
       f"{RA['omega'][m].min() * RPM:+7.2f}..{RA['omega'][m].max() * RPM:+7.2f} rpm, ort T_em "
       f"{RA['torque_em'][m].mean():+.5f} N·m")
ion = np.argmax(iab > 0.1)
pr(f"    akım ilk kez 0.1 A'i geçiyor: t = {RA['t'][ion]:.4f} s, hız referansı {RA['speed_applied'][ion]:.1f} rpm, "
   f"V komutu {RA['v_amp'][ion]:.2f} V, rotor {RA['omega'][ion] * RPM:+.2f} rpm")
m = RA["t"] > RA["t"][-1] - 0.1
pr(f"    son 0.1 s: hız ref {RA['speed_applied'][m].mean():.0f} rpm, rotor {RA['omega'][m].min() * RPM:+.1f}.."
   f"{RA['omega'][m].max() * RPM:+.1f} rpm (ort {RA['omega'][m].mean() * RPM:+.2f}), ort T_em "
   f"{RA['torque_em'][m].mean():+.4f} N·m, max|i| {iab[m].max():.2f} A → kalkış yok")
if RA0 is not None:
    m = (RA0["t"] > 0.25) & (RA0["t"] < 0.3)
    m2 = RA0["t"] > RA0["t"][-1] - 0.1
    pr(f"[A, ölü zamansız ikiz (yalnız tanı)] hizalama sonu i_d = {RA0['motor_i_d'][m].mean():.3f} A "
       f"(V_ALIGN/Rs = {V_ALIGN / RS:.3f} A); son 0.1 s: ref {RA0['speed_applied'][-1]:.0f} rpm, rotor "
       f"{RA0['omega'][m2].mean() * RPM:.1f} rpm, δ {RA0['delta_deg'][m2].min():.1f}..{RA0['delta_deg'][m2].max():.1f}° → kalkıyor")

# ═════════════════════════════════════════════════════════════════════════════
#  Deck B
# ═════════════════════════════════════════════════════════════════════════════
RB = {"0": load(args.ss0), "1": load(args.ss1), "3": load(args.ss3), "r": load(args.rampa)}
NAMES = {"0": "0 N·m", "1": "1 N·m (50 ms rampa)", "3": "3 N·m (50 ms rampa)", "r": "0 → 2 N·m / 2 s rampa"}
pr("")
pr("[B] openloop_fw_ss_*.hvr — dyno 0.70 s'de bırakılıyor; yük 0.75 s'de başlıyor")
SLIP = {}
for k, r in RB.items():
    s = slip_time(r)
    SLIP[k] = s
    if s:
        pr(f"  {NAMES[k]:24s}: KAYMA — δ 180°'yi t = {s[0]:.4f} s'de geçiyor, o an T_yük = {s[1]:.3f} N·m")
    else:
        m = r["t"] >= T_REL
        pr(f"  {NAMES[k]:24s}: senkron (t ≤ {r['t'][-1]:.2f} s); δ {r['delta_deg'][m].min():.1f}..{r['delta_deg'][m].max():.1f}°")
    env = []
    tend = s[0] if s else r["t"][-1]
    for t0 in np.arange(T_REL, tend - 1e-9, 0.1):
        mm = (r["t"] >= t0) & (r["t"] < min(t0 + 0.1, tend))
        env.append(f"{np.ptp(r['omega'][mm]) * RPM:.0f}")
    pr(f"      hız tepe-tepe [rpm], 0.1 s dilimler 0.7 s → {'kayma' if s else 'son'}: {' '.join(env)}")

# avlanma (0 N·m): salınım büyüyor ve ~2.9 s'de boşta bile kayıyor; frekansı ve
# metrik pencereleri kaymadan önceki görece küçük salınım aralığından alınır
r0 = RB["0"]
H_END = 1.9
tk = np.arange(np.ceil(0.9 / T_CTRL), np.floor(H_END / T_CTRL)) * T_CTRL
wk = np.interp(tk, r0["t"], r0["omega"]) * RPM
yw = 2 * np.abs(np.fft.rfft(wk - wk.mean())) / len(wk)
fw = np.arange(len(yw)) / (len(wk) * T_CTRL)
lo = (fw > 0.4) & (fw < 50)
F_HUNT = fw[lo][np.argmax(yw[lo])]
pr(f"  0 N·m avlanma: 0.9–{H_END} s'de hız salınımının baskın frekansı {F_HUNT:.2f} Hz, genliği {yw[lo].max():.1f} rpm")
seg = []
t_end0 = SLIP["0"][0] if SLIP["0"] else r0["t"][-1]
for t0 in np.arange(0.75, t_end0 - 1e-9, 0.25):
    mm = (r0["t"] >= t0) & (r0["t"] < min(t0 + 0.25, t_end0))
    seg.append(f"{t0:.2f}: {np.ptp(r0['omega'][mm]) * RPM:.0f}")
pr("  0 N·m hız tepe-tepe [rpm], 0.25 s dilimler (başlangıç anı: değer): " + "; ".join(seg))
tt_, pp_ = [], []
for t0 in np.arange(0.8, min(2.8, t_end0 - 0.1), 0.1):
    mm = (r0["t"] >= t0) & (r0["t"] < t0 + 0.1)
    tt_.append(t0 + 0.05)
    pp_.append(np.ptp(r0["omega"][mm]) * RPM)
GROW = np.polyfit(tt_, np.log(pp_), 1)[0]
pr(f"  0 N·m salınım büyüme hızı: ln(hız tepe-tepe) eğimi 0.8–2.8 s = {GROW:.2f} 1/s "
   f"(doğrusal ortalama model: ölü zamansız +1.32, ölü zamanlı +5.2 1/s)")
# iki ardışık pencere, her biri tam sayıda avlanma periyoduna en yakın 10 ms katı
n_h = max(1, int(np.floor(0.5 * F_HUNT)))
T_W0 = round(n_h / F_HUNT / TP) * TP
W0 = (round((H_END - T_W0) / TP) * TP, H_END)
W0b = (W0[0] - T_W0, W0[0])
pr(f"  0 N·m metrik penceresi {W0[0]:.2f}–{W0[1]:.2f} s ({T_W0 / TP:.0f} temel periyot ≈ {n_h} avlanma periyodu, 5 Hz'de); "
   f"karşılaştırma penceresi {W0b[0]:.2f}–{W0b[1]:.2f} s. Salınım büyüdüğü için iki pencere farklıdır: "
   f"durağan değil, yarı-durağan.")

M0 = window_metrics(r0, *W0)
M0b = window_metrics(r0, *W0b)
PP0 = per_period(r0, *W0)

# yavaş rampa: kaymaya kadar periyot periyot
rr = RB["r"]
t_end_r = SLIP["r"][0] - 2 * TP if SLIP["r"] else rr["t"][-1]
PPR = per_period(rr, 0.75, t_end_r)
# 1 N·m: kaymadan önceki sürekli akım aralığı
P1 = per_period(RB["1"], 0.82, min(0.95, SLIP["1"][0] - TP) if SLIP["1"] else 0.95)

FOC = {}
for k, p in (("off", args.foc_off), ("on", args.foc_on)):
    if p:
        FOC[k] = window_metrics(load(p), 0.6, 0.7, ol=False)

V2 = None
if args.v2_metrics and os.path.exists(args.v2_metrics):
    txt = open(args.v2_metrics, encoding="utf-8").read().split("Faz-A akımı, 2 kHz LPF")[0]
    V2 = {"h": {}}
    for h in KEY_H:
        mm = re.search(rf"^\s*{h}\. harmonik\s+([\d.]+) mA\s+([\d.]+) mA\s+([\d.]+) mA", txt, re.M)
        if mm:
            V2["h"][h] = float(mm.group(3)) * 1e-3
    V2["a1"] = float(re.search(r"temel\s+([\d.]+) A\s+([\d.]+) A\s+([\d.]+) A", txt).group(3))
    for key, lab in (("thd", r"THD\(3\.\.13\)"), ("thd40", r"THD\(2\.\.40\)"), ("thd2k", r"THD\(≤2 kHz\)")):
        V2[key] = float(re.search(lab + r"\s+([\d.]+) %\s+([\d.]+) %\s+([\d.]+) %", txt).group(3))
    V2["pcu_f"] = 1.5 * RS * V2["a1"] ** 2
    V2["pcu_h"] = V2["pcu_f"] * (V2["thd40"] / 100) ** 2
    full = open(args.v2_metrics, encoding="utf-8").read()

    def _v2(pat):
        mm = re.search(pat, full)
        return float(mm.group(1)) if mm else None
    V2["te6"] = _v2(r"Tork\s+6·fe.*?6h\s+([\d.]+) mN·m")
    V2["te12"] = _v2(r"Tork 12·fe.*?6h\s+([\d.]+) mN·m")
    V2["te_tt"] = _v2(r"Tork, 30 kHz örnek.*?tepe-tepe [\d.]+ / [\d.]+ / ([\d.]+)")
    V2["te_std"] = _v2(r"Tork, 30 kHz örnek.*?std [\d.]+ / [\d.]+ / ([\d.]+)")
    V2["rpm_tt"] = _v2(r"Hız, ham.*?tepe-tepe [\d.]+ / [\d.]+ / ([\d.]+)")
    V2["rpm_std"] = _v2(r"Hız, ham.*?std [\d.]+ / [\d.]+ / ([\d.]+)")


def pcu_lines(b, ind="  "):
    tot = b["pcu_td"]
    pr(f"{ind}bakır, faz A formülü 1.5·Rs·ΣÎ_h²: temel {b['pcu_f']:.4f} W, harmonik 2..40 {1e3 * b['pcu_h']:.3f} mW; "
       f"I1²(1+THD²) yolu {b['pcu_thd']:.4f} W")
    pr(f"{ind}bakır, üç faz Parseval: toplam Rs·ort(ia²+ib²+ic²) = {tot:.4f} W = temel {b['pcu_f3']:.4f} "
       f"({100 * b['pcu_f3'] / tot:.1f} %) + harmonik 2..40 {b['pcu_h3']:.4f} ({100 * b['pcu_h3'] / tot:.2f} %) + "
       f"ara harmonik/yan bant/DC ≤4.05 kHz {b['pcu_sb']:.4f} ({100 * b['pcu_sb'] / tot:.1f} %) + PWM bandı "
       f"{b['pcu_pwm']:.4f} W ({100 * b['pcu_pwm'] / tot:.2f} %)")


def power_lines(b, ind="  "):
    pr(f"{ind}güç: bara {b['p_bus']:.2f} W, motor girişi {b['p_motor']:.2f} W, inverter (bara − motor) "
       f"{b['p_bus'] - b['p_motor']:.2f} W, P_cu {b['pcu_td']:.2f} W, P_em = T·ω {b['p_em']:.2f} W "
       f"(B·ω² {b['p_b']:.2f} W, yük T_yük·ω {b['tl_mean'] * b['rpm_mean'] / RPM:.2f} W); motor dengesi "
       f"giriş − P_cu − P_em = {b['p_motor'] - b['pcu_td'] - b['p_em']:+.3f} W")


def volt_lines(b, ind="  "):
    Va, Vc, Vk, I1 = b["V_app"], b["V_ccr"], b["V_ctl"], b["I1"]
    dV = Va - Vc
    pr(f"{ind}gerilim temeli: kontrolcü {abs(Vk):.2f} V, CCR'ye yüklenen {abs(Vc):.2f} V (1 tik gecikme "
       f"{deg(Vc / Vk):+.2f}°, beklenen {-360 * FE * T_CTRL:+.2f}°), uygulanan {abs(Va):.2f} V "
       f"(oran {abs(Va) / abs(Vc):.3f}); ΔV1 = uygulanan − CCR = {abs(dV):.2f} V ∠{deg(dV / I1):+.1f}° (akıma göre)")
    pr(f"{ind}akım fazı: uygulanan gerilime göre {deg(I1 / Va):+.1f}° (cos φ {np.cos(np.angle(I1 / Va)):.3f}), "
       f"komut gerilimine göre {deg(I1 / Vc):+.1f}°")


# ── 0 N·m ────────────────────────────────────────────────────────────────────
b, a = M0, M0b
pr("")
pr(f"── 0 N·m, pencere {W0[0]:.2f}–{W0[1]:.2f} s (önceki pencere {W0b[0]:.2f}–{W0b[1]:.2f} s parantez içinde) ──")
pr("   Boşta akım ölü zaman bandının içinde/kenarında; avlanma akımı periyottan periyoda değişiyor; salınım")
pr("   büyüyor ve 0 N·m'de bile kayma var (yukarıda). Değerler yarı-durağan.")
pr(f"  temel Î1 {b['h']['a1']:.4f} A ({a['h']['a1']:.4f}); periyot periyot Î1 {rng(PP0['I1'])} A")
for h in [2, 3, 4] + KEY_H:
    pr(f"   {h:2d}. harmonik {1e3 * b['h']['A'][h]:9.3f} mA ({1e3 * a['h']['A'][h]:9.3f})")
for key, nm in (("thd", "THD(3..13)"), ("thd40", "THD(2..40)"), ("thd2k", "THD(≤2 kHz)"), ("tdd2k", "tüm kutular ≤2 kHz")):
    pr(f"  {nm:20s} {b['h'][key]:9.2f} % ({a['h'][key]:.2f} %)")
pr(f"  tork ort {b['te_mean']:+.4f} N·m; 30 kHz örnek tepe-tepe {b['te_tt']:.4f}, std {b['te_std']:.4f} N·m; "
   f"6·fe {1e3 * b['te6']:.2f} mN·m, 12·fe {1e3 * b['te12']:.2f} mN·m")
pr(f"  hız ort {b['rpm_mean']:.3f} rpm; tepe-tepe {b['rpm_tt']:.2f}, std {b['rpm_std']:.3f} rpm "
   f"({a['rpm_tt']:.2f} / {a['rpm_std']:.3f}); avlanma ≈ {b['hunt_f']:.1f} Hz ({a['hunt_f']:.1f} Hz)")
pcu_lines(b)
power_lines(b)
volt_lines(b)

# ── yavaş rampa: bir avlanma periyodu (200 ms = 20 temel periyot) pencereleri ──
pr("")
pr("── Yavaş yük rampası (0 → 2 N·m, 0.75–2.75 s), yarı-durağan noktalar: her biri 200 ms pencere "
   "(20 temel periyot; avlanma frekansı her pencerede ayrıca verilir), merkezi T_yük hedefine ulaşılan an ──")
QS = {}
for tl_ in (0.25, 0.5, 0.75, 1.0):
    k = np.argmax(rr["t_load"] >= tl_)
    tc = round(rr["t"][k] / TP) * TP
    if not rr["t_load"][k] >= tl_ or (SLIP["r"] and tc + 0.1 > SLIP["r"][0] - 0.02):
        pr(f"  T_yük {tl_:.2f} N·m: pencere kaymaya çok yakın, atlandı")
        continue
    b = window_metrics(rr, tc - 0.1, tc + 0.1)
    QS[tl_] = b
    pr(f"  T_yük {tl_:.2f} N·m (pencere {tc - 0.1:.2f}–{tc + 0.1:.2f} s, pencere ort. T_yük {b['tl_mean']:.3f}):")
    pr(f"    T_em ort {b['te_mean']:.3f} N·m, hız ort {b['rpm_mean']:.1f} rpm (tepe-tepe {b['rpm_tt']:.0f}), "
       f"δ ort {b['dl_mean']:.1f}° (tepe-tepe {b['dl_tt']:.0f}°); avlanma ≈ {b['hunt_f']:.1f} Hz "
       f"(pencerede ≈ {0.2 * b['hunt_f']:.1f} periyot)")
    pr(f"    Î1 {b['h']['a1']:.3f} A; Î5 {1e3 * b['h']['A'][5]:.1f}, Î7 {1e3 * b['h']['A'][7]:.1f}, Î11 "
       f"{1e3 * b['h']['A'][11]:.1f}, Î13 {1e3 * b['h']['A'][13]:.1f} mA; THD(3..13) {b['h']['thd']:.2f} %, "
       f"THD(2..40) {b['h']['thd40']:.2f} %, tüm kutular ≤2 kHz {b['h']['tdd2k']:.1f} %")
    pr(f"    tork 30 kHz tepe-tepe {b['te_tt']:.3f} N·m, std {b['te_std']:.3f}; 6·fe {1e3 * b['te6']:.2f}, "
       f"12·fe {1e3 * b['te12']:.2f} mN·m")
    pcu_lines(b, "    ")
    power_lines(b, "    ")
    volt_lines(b, "    ")
if SLIP["r"]:
    pr(f"  kayma: t = {SLIP['r'][0]:.3f} s, T_yük = {SLIP['r'][1]:.3f} N·m (temel bileşen statik sınırı: ölü zamanlı "
       f"≈ 1.74 N·m, ölü zamansız 2.42 N·m; avlanma salınımı kaymayı öne çekiyor)")

# ── 1 N·m, kaymadan önce ─────────────────────────────────────────────────────
pr("")
pr("── 1 N·m (50 ms rampa), kaymadan önce 0.82–0.95 s, periyot periyot (min..medyan..maks) ──")
for k, nm, u in (("I1", "Î1", "A"), ("thd40", "THD(2..40)", "%"), ("phi", "φ(I/V_uyg)", "°"), ("Vccr", "|V_kom|", "V"),
                 ("Vapp", "|V_uyg|", "V"), ("dV", "ΔV1", "V"), ("dVang", "∠ΔV1/I1", "°"), ("te", "T_em", "N·m"),
                 ("rpm", "hız", "rpm"), ("dl", "δ", "°")):
    pr(f"   {nm:12s} {rng(P1[k])} {u}")
pr(f"   ölü zaman teorisi: ΔV1 = (4/π)·{DV_LEG:.1f} = {DV1:.2f} V, akıma ters (∠180°)")

# ── karşılaştırma tablosu ────────────────────────────────────────────────────
pr("")
pr("── Karşılaştırma: firmware V/f ve FOC_HCA, 1500 rpm ──")
pr("   V/f'te 3 N·m (ve 1 N·m) için kararlı hal YOK: kayma. V/f sütunları yarı-durağan: 0 N·m penceresi ve yavaş "
   "rampadaki 200 ms pencereler (avlanma var).")
cols = [("V/f 0 N·m", M0)] + [(f"V/f ≈{k:.2f} N·m", v) for k, v in QS.items()]
for k, nm in (("off", "FOC HCA kapalı"), ("on", "FOC HCA 5/7")):
    if k in FOC:
        cols.append((nm, FOC[k]))
W_ = 15
pr("  " + f"{'':30s}" + "".join(f"{c[0]:>{W_}s}" for c in cols) + (f"{'FOC varyant2':>{W_}s}" if V2 else ""))


def row(name, f, fmt, v2=None):
    s = f"  {name:30s}"
    for _, c in cols:
        v = f(c)
        s += fmt.format(v) if v is not None else f"{'—':>{W_}s}"
    if V2 is not None:
        s += fmt.format(v2) if v2 is not None else f"{'—':>{W_}s}"
    pr(s)


def per_t(c, x):
    return x / c["te_mean"] if c["te_mean"] > 0.1 else None


F = "{:" + str(W_) + "."
row("T_em ort [N·m]", lambda c: c["te_mean"], F + "3f}", 3.008 if V2 else None)
row("Î1 [A]", lambda c: c["h"]["a1"], F + "4f}", V2["a1"] if V2 else None)
row("Î1 / T [A/(N·m)]", lambda c: per_t(c, c["h"]["a1"]), F + "3f}", V2["a1"] / 3.008 if V2 else None)
for h in KEY_H:
    row(f"{h}. harmonik [mA]", lambda c, h=h: 1e3 * c["h"]["A"][h], F + "3f}",
        1e3 * V2["h"][h] if V2 and h in V2["h"] else None)
row("THD(3..13) [%]", lambda c: c["h"]["thd"], F + "3f}", V2["thd"] if V2 else None)
row("THD(2..40) [%]", lambda c: c["h"]["thd40"], F + "3f}", V2["thd40"] if V2 else None)
row("THD(≤2 kHz) [%]", lambda c: c["h"]["thd2k"], F + "3f}", V2["thd2k"] if V2 else None)
row("tüm kutular ≤2 kHz [%]", lambda c: c["h"]["tdd2k"], F + "2f}")
row("P_cu temel, 1.5Rs·Î1² [W]", lambda c: c["pcu_f"], F + "3f}", V2["pcu_f"] if V2 else None)
row("P_cu harm. 2..40 [mW]", lambda c: 1e3 * c["pcu_h"], F + "3f}", 1e3 * V2["pcu_h"] if V2 else None)
row("  harm. / temel [%] (=THD²)", lambda c: 100 * c["pcu_h"] / c["pcu_f"], F + "4f}",
    100 * V2["pcu_h"] / V2["pcu_f"] if V2 else None)
row("P_cu toplam, zaman alanı [W]", lambda c: c["pcu_td"], F + "3f}")
row("  temel payı [%]", lambda c: 100 * c["pcu_f3"] / c["pcu_td"], F + "2f}")
row("  harmonik 2..40 payı [%]", lambda c: 100 * c["pcu_h3"] / c["pcu_td"], F + "4f}")
row("  ara harm./yan bant payı [%]", lambda c: 100 * c["pcu_sb"] / c["pcu_td"], F + "3f}")
row("  PWM bandı payı [%]", lambda c: 100 * c["pcu_pwm"] / c["pcu_td"], F + "3f}")
row("P_cu PWM bandı [mW]", lambda c: 1e3 * c["pcu_pwm"], F + "2f}")
row("P_cu / T [W/(N·m)]", lambda c: per_t(c, c["pcu_td"]), F + "2f}")
KI_FOC = FOC["off"]["h"]["a1"] / FOC["off"]["te_mean"] if "off" in FOC else 1.652
row("FOC aynı torkta P_cu [W]", lambda c: 1.5 * RS * (KI_FOC * c["te_mean"]) ** 2 if c["te_mean"] > 0.1 else None,
    F + "2f}")
row("P_cu / FOC aynı torkta [×]", lambda c: c["pcu_td"] / (1.5 * RS * (KI_FOC * c["te_mean"]) ** 2)
    if c["te_mean"] > 0.1 else None, F + "2f}")
row("avlanma frekansı [Hz]", lambda c: c["hunt_f"] if c["rpm_tt"] > 1 else None, F + "1f}")
row("P_em = T·ω [W]", lambda c: c["p_em"], F + "2f}")
row("bara gücü [W]", lambda c: c.get("p_bus"), F + "2f}")
row("inverter kaybı [W]", lambda c: c["p_bus"] - c["p_motor"] if "p_bus" in c else None, F + "2f}")
def _v(k, scale=1.0):
    return V2[k] * scale if V2 and V2.get(k) is not None else None


row("tork tt 30 kHz [mN·m]", lambda c: 1e3 * c["te_tt"], F + "2f}", _v("te_tt", 1e3))
row("tork std 30 kHz [mN·m]", lambda c: 1e3 * c["te_std"], F + "3f}", _v("te_std", 1e3))
row("tork 6·fe [mN·m]", lambda c: 1e3 * c["te6"], F + "3f}", _v("te6"))
row("tork 12·fe [mN·m]", lambda c: 1e3 * c["te12"], F + "3f}", _v("te12"))
row("hız tt [rpm]", lambda c: c["rpm_tt"], F + "4f}", _v("rpm_tt"))
row("hız std [rpm]", lambda c: c["rpm_std"], F + "5f}", _v("rpm_std"))
pr("  FOC sütunları FOC_HCA koşularının CSV'lerinden aynı kodla (pencere 0.6–0.7 s). Varyant2'nin CSV'si yok: "
   "değerler FOC_HCA_varyant2/metrics.txt'ten, P_cu harmonik = P_cu temel·THD(2..40)². FOC CSV'lerinde bara akımı "
   "kayıtlı değil.")
pr(f"  'FOC aynı torkta P_cu' = 1.5·Rs·(k·T)², k = Î1/T = {KI_FOC:.3f} A/(N·m) (FOC MTPA, 1500 rpm; P_cu ∝ T²).")

print("\n".join(lines))
with open(os.path.join(OUT, "metrics.txt"), "w", encoding="utf-8") as fh:
    fh.write("\n".join(lines) + "\n")


# ═════════════════════════════════════════════════════════════════════════════
#  Grafikler
# ═════════════════════════════════════════════════════════════════════════════
def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name), dpi=130)
    plt.close(fig)


def thin(t, *ys, n=150000, tmax=None):
    m = np.ones_like(t, bool) if tmax is None else t <= tmax
    s = max(1, int(m.sum()) // n)
    return (t[m][::s],) + tuple(y[m][::s] for y in ys)


CL = {"0": "tab:green", "1": "tab:blue", "3": "tab:red", "r": "tab:orange"}

# 1) Deck A
fig, ax = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
t, w, sr, va, dl = thin(RA["t"], RA["omega"] * RPM, RA["speed_applied"], RA["v_amp"], RA["delta_deg"])
ax[0].plot(t, sr, "k--", lw=1.0, label="hız referansı (speed_applied_rpm)")
ax[0].plot(t, w, lw=1.0, color="tab:red", label="rotor, 2 µs ölü zaman")
if RA0 is not None:
    ax[0].plot(*thin(RA0["t"], RA0["omega"] * RPM), lw=1.0, color="tab:blue", alpha=0.7,
               label="rotor, ölü zamansız ikiz (yalnız tanı)")
ax[0].set_ylabel("Hız [rpm]")
for k, c in (("ia", "tab:red"), ("ib", "tab:green"), ("ic", "tab:blue")):
    ax[1].plot(*thin(RA["t"], RA[k]), lw=0.4, color=c, label=f"{k}, 2 µs")
if RA0 is not None:
    ax[1].plot(*thin(RA0["t"], RA0["ia"]), lw=0.4, color="0.5", alpha=0.5, label="ia, ölü zamansız ikiz")
ax[1].set_ylabel("Faz akımı [A]")
ax[2].plot(t, va, lw=1.2, color="k", label="komut genliği (V_ALIGN, sonra K_VF·|ωe| + V_BOOST)")
ax[2].axhline(DV1, color="tab:red", ls="--", lw=1, label=f"ölü zaman, temel bileşen (4/π)·{DV_LEG:.1f} = {DV1:.1f} V")
ax[2].axhline(4 / 3 * DV_LEG, color="tab:orange", ls=":", lw=1,
              label=f"DC hizalama, faz A: (4/3)·{DV_LEG:.1f} = {4 / 3 * DV_LEG:.1f} V")
ax[2].set_ylabel("Faz gerilimi genliği [V]")
ax[3].plot(t, wrap180(dl), lw=0.6, color="tab:purple", label="δ = θ_cmd − θ_e (±180°'ye sarılmış)")
ax[3].set_ylabel("δ [°el]")
ax[3].set_xlabel("Zaman [s]")
for a_ in ax:
    a_.axvspan(0, 0.3, color="0.92", zorder=0)
    finish(a_, "upper left")
ax[0].set_title(f"Deck A: duruştan kalkış (gri: iki adımlı hizalama) — {SUB}", fontsize=10)
save(fig, "fw_vf_baslatma.png")

# 2) Deck B: hız, tork, δ (kaymadan kısa süre sonrasına kadar)
fig, ax = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
for k in ("0", "1", "3", "r"):
    r = RB[k]
    tmax = SLIP[k][0] + 0.03 if SLIP[k] else None
    t, w, te, dl, tl = thin(r["t"], r["omega"] * RPM, r["torque_em"], r["delta_deg"], r["t_load"], tmax=tmax)
    lab = NAMES[k] + (f" — kayma {SLIP[k][0]:.3f} s, T_yük {SLIP[k][1]:.2f} N·m" if SLIP[k] else "")
    ax[0].plot(t, w, lw=0.8, color=CL[k], label=lab)
    ax[1].plot(t, te, lw=0.3, color=CL[k], alpha=0.7)
    ax[1].plot(t, tl, "--", lw=1.2, color=CL[k], label=f"T_yük, {NAMES[k]}")
    ax[2].plot(t, dl, lw=0.8, color=CL[k], label=NAMES[k])
    if SLIP[k]:
        for a_ in ax:
            a_.axvline(SLIP[k][0], color=CL[k], lw=0.8, ls=":")
ax[0].set_ylabel("Hız [rpm]")
ax[0].set_ylim(1200, 1800)
ax[1].set_ylabel("T_em (ince), T_yük (kesikli) [N·m]")
ax[1].set_ylim(-1, 4)
ax[2].set_ylabel("δ = θ_cmd − θ_e [°el]")
ax[2].set_ylim(-60, 200)
ax[2].axhline(180, color="k", lw=0.6)
ax[2].set_xlabel("Zaman [s] (kaymadan 30 ms sonrasına kadar; sonrası aktif yükün mili geri çevirmesi)")
ax[2].set_xlim(0.6, 3.0)
for a_ in ax:
    a_.axvline(T_REL, color="k", lw=0.8, ls=":")
    finish(a_, "lower left")
ax[0].set_title(f"Deck B: dyno ile 1500 rpm, 0.70 s'de bırakma, 0.75 s'den itibaren yük — {SUB}", fontsize=9)
save(fig, "fw_vf_hiz_tork.png")

# 3) avlanma: 0 N·m uzun koşu ve yavaş rampa
fig, ax = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
t, w, dl = thin(r0["t"], r0["omega"] * RPM, r0["delta_deg"], tmax=(SLIP["0"][0] + 0.03) if SLIP["0"] else None)
ax[0].plot(t, w, lw=0.6, color=CL["0"], label=f"0 N·m (baskın salınım {F_HUNT:.2f} Hz)")
tmax = SLIP["r"][0] + 0.03 if SLIP["r"] else None
t2, w2, dl2, tl2 = thin(rr["t"], rr["omega"] * RPM, rr["delta_deg"], rr["t_load"], tmax=tmax)
ax[0].plot(t2, w2, lw=0.6, color=CL["r"], label="0 → 2 N·m / 2 s rampa")
ax[0].set_ylabel("Hız [rpm]")
ax[0].set_ylim(1300, 1700)
ax[1].plot(t, dl, lw=0.6, color=CL["0"], label="δ, 0 N·m")
ax[1].plot(t2, dl2, lw=0.6, color=CL["r"], label="δ, rampa")
ax[1].set_ylim(-60, 200)
ax[1].set_ylabel("δ [°el]")
ax[2].plot(PP0["t"], PP0["I1"], ".", ms=2, color=CL["0"], label="Î1 periyot periyot, 0 N·m (pencere)")
ax[2].plot(PPR["t"], PPR["I1"], lw=0.8, color=CL["r"], label="Î1 periyot periyot, rampa")
ax2b = ax[2].twinx()
ax2b.plot(t2, tl2, "k--", lw=1)
ax2b.set_ylabel("T_yük [N·m] (kesikli)")
ax[2].set_ylabel("Î1 [A]")
ax[2].set_xlabel("Zaman [s]")
for a_ in ax:
    a_.axvspan(*W0, color="0.9", zorder=0)
    finish(a_, "upper left")
ax[0].set_title("Açık çevrim V/f avlanması: boşta uzun koşu ve yavaş yük rampası (gri: 0 N·m metrik penceresi)",
                fontsize=10)
save(fig, "fw_vf_avlanma.png")

# 4) faz akımları, son 3 periyot
KQ = max(QS)
panels = [(f"V/f, 0 N·m (pencere sonu {W0[1]:.2f} s)", r0, W0[1]),
          (f"V/f, yavaş rampa, T_yük ≈ {QS[KQ]['tl_mean']:.2f} N·m (pencere sonu)", rr, QS[KQ]["tg"][-1] + 1 / FS)]
FOCR = {}
if args.foc_off:
    FOCR["off"] = load(args.foc_off)
    panels.append(("FOC (FOC_HCA), HCA kapalı, 3 N·m", FOCR["off"], 0.7))
fig, ax = plt.subplots(len(panels), 1, figsize=(11, 3.4 * len(panels)))
for a_, (ttl, r, te_) in zip(ax, panels):
    tg, g = gridded(r, ["ia", "ib", "ic"], te_ - 3 * TP, te_)
    for k, c in (("ia", "tab:red"), ("ib", "tab:green"), ("ic", "tab:blue")):
        a_.plot((tg - te_) * 1e3, g[k], lw=0.6, color=c, label=k)
    a_.set_title(ttl, fontsize=10)
    a_.set_ylabel("Akım [A]")
    finish(a_)
ax[-1].set_xlabel("Zaman, panelin son anına göre [ms]")
fig.suptitle(f"Faz akımları, 3 temel periyot (1500 rpm) — {SUB}", fontsize=10)
save(fig, "fw_vf_faz_akimi.png")

# 5) FFT
fig, ax = plt.subplots(1, 1, figsize=(12, 6.5))
series = [("V/f 0 N·m", M0["h"], CL["0"]), (f"V/f rampa ≈{QS[KQ]['tl_mean']:.2f} N·m (200 ms)", QS[KQ]["h"], CL["r"])]
if "off" in FOC:
    series.append(("FOC HCA kapalı, 3 N·m", FOC["off"]["h"], "0.3"))
if "on" in FOC:
    series.append(("FOC HCA 5/7, 3 N·m", FOC["on"]["h"], "tab:purple"))
nS = len(series)
for i, (lab, h, c) in enumerate(series):
    m = h["f"] <= 2500
    ax.plot(h["f"][m], np.maximum(h["a"][m], 1e-7), lw=0.5, color=c, alpha=0.4)
    hh = np.arange(1, 26)
    ax.bar(hh * FE + (i - (nS - 1) / 2) * 7, [h["A"][k] for k in hh], width=7, color=c,
           label=f"{lab}: THD(2..40) {h['thd40']:.2f} %, ≤2 kHz tüm kutular {h['tdd2k']:.2f} %")
for k in range(1, 5):
    for s_ in (-1, 1):
        ax.axvline((6 * k + s_) * FE, color="k", ls="--", lw=0.6)
        ax.text((6 * k + s_) * FE, 3.0, f"{6 * k + s_}.", ha="center", fontsize=8)
ax.set_yscale("log")
ax.set_ylim(1e-5, 10)
ax.set_xlim(0, 2500)
ax.set_xlabel("Frekans [Hz]")
ax.set_ylabel("Genlik [A]")
ax.set_title(f"Faz-A akımı FFT'si (çubuk: h·fe, ince çizgi: tüm kutular); kesikli: 6k±1 — {SUB}", fontsize=9)
ax.grid(alpha=0.3)
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, fontsize=8)
save(fig, "fw_vf_fft.png")

# 6) kayıp dökümü (üç faz Parseval)
items = [("V/f\n0 N·m", M0)] + [(f"V/f\n≈{v['tl_mean']:.2f} N·m\n(rampa)", v) for v in QS.values()]
for k, nm in (("off", "FOC\nHCA kapalı\n3 N·m"), ("on", "FOC\nHCA 5/7\n3 N·m")):
    if k in FOC:
        items.append((nm, FOC[k]))
names = [i[0] for i in items]
pf, ph, ps, pp = (np.array([i[1][k] for i in items]) for k in ("pcu_f3", "pcu_h3", "pcu_sb", "pcu_pwm"))
x = np.arange(len(items))
fig, ax = plt.subplots(1, 2, figsize=(13, 5.4))
bot = np.zeros(len(x))
for v, c, lab in ((pf, "tab:blue", "temel"), (ps, "tab:green", "ara harmonik / avlanma yan bantları"),
                  (ph, "tab:red", "harmonik 2..40"), (pp, "tab:orange", "PWM bandı (> 4.05 kHz)")):
    ax[0].bar(x, v, bottom=bot, color=c, label=lab)
    bot += v
for xi, it in zip(x, items):
    if "p_bus" in it[1]:
        ax[0].plot(xi + 0.35, it[1]["p_bus"] - it[1]["p_motor"], "kD", ms=5)
ax[0].plot([], [], "kD", ms=5, label="inverter kaybı (bara − motor girişi)")
ax[0].set_xticks(x)
ax[0].set_xticklabels(names, fontsize=8)
ax[0].set_ylabel("Bakır kaybı [W]")
ax[0].set_title("Bakır kaybı dökümü (V/f 3 N·m'yi taşıyamıyor)", fontsize=10)
finish(ax[0], "upper left")
for off, v, c, lab in ((-0.27, ps, "tab:green", "ara harmonik / yan bant"), (0.0, ph, "tab:red", "harmonik 2..40"),
                       (0.27, pp, "tab:orange", "PWM bandı")):
    ax[1].bar(x + off, 1e3 * v, width=0.27, color=c, label=lab)
ax[1].set_yscale("log")
ax[1].set_xticks(x)
ax[1].set_xticklabels(names, fontsize=8)
ax[1].set_ylabel("[mW]")
ax[1].set_title("Temel dışı bakır kaybı (log)", fontsize=10)
finish(ax[1], "upper left")
fig.suptitle(f"Bakır kaybı, üç faz Parseval: Rs·ort(ia²+ib²+ic²) bantlara ayrılmış — {SUB}", fontsize=10)
save(fig, "fw_vf_kayip.png")

# 7) genel: yavaş rampa
fig, ax = plt.subplots(5, 1, figsize=(11, 15), sharex=True)
tmax = SLIP["r"][0] + 0.03 if SLIP["r"] else None
t, w, dl, idd, iqq, te, tl, ib_ = thin(rr["t"], rr["omega"] * RPM, rr["delta_deg"], rr["motor_i_d"], rr["motor_i_q"],
                                       rr["torque_em"], rr["t_load"], rr["i_bus"], tmax=tmax)
ax[0].plot(t, w, lw=0.6, label="rotor")
ax[0].plot(*thin(rr["t"], rr["speed_applied"], tmax=tmax), "k--", lw=1, label="firmware hız referansı")
ax[0].set_ylabel("Hız [rpm]")
ax[1].plot(t, dl, lw=0.6, color="tab:purple", label="δ = θ_cmd − θ_e")
ax[1].set_ylabel("δ [°el]")
ax[1].set_ylim(-60, 200)
ax[2].plot(t, idd, lw=0.3, label="i_d")
ax[2].plot(t, iqq, lw=0.3, label="i_q")
ax[2].set_ylabel("dq akım [A]")
ax[3].plot(t, te, lw=0.3, label="T_em")
ax[3].plot(t, tl, "k--", lw=1, label="T_yük")
ax[3].set_ylabel("Tork [N·m]")
k_ = max(1, int(1e-3 / np.median(np.diff(t))))
ax[4].plot(t, np.convolve(VDC * ib_, np.ones(k_) / k_, mode="same"), lw=0.6, label="bara gücü (~1 ms ort.)")
ax[4].set_ylabel("P_bara [W]")
ax[4].set_xlabel("Zaman [s]")
for a_ in ax:
    a_.axvline(T_REL, color="k", lw=0.8, ls=":")
    finish(a_, "upper left")
fig.suptitle(f"Genel görünüm: 1500 rpm, yük 0 → 2 N·m / 2 s, kaymaya kadar — {SUB}", fontsize=10)
save(fig, "fw_vf_genel.png")

print("kaydedildi: metrics.txt, fw_vf_baslatma.png, fw_vf_hiz_tork.png, fw_vf_avlanma.png, fw_vf_faz_akimi.png, "
      "fw_vf_fft.png, fw_vf_kayip.png, fw_vf_genel.png ->", OUT)
