"""FOC_HCA_enkodersiz: enkodersiz FOC (aktif akı gözlemcisi + PLL) + 6 harmonikli HCA,
2 µs ölü zaman, CCR önyükleme gecikmesi. Metrikler, karşılaştırma ve grafikler:

    python3 plot.py --on ON.csv --off OFF.csv
                    [--enc-off A.csv --enc-on B.csv]      FOC_HCA_varyant2 (enkoder, gecikmesiz)
                    [--encd-off C.csv --encd-on D.csv]    enkoder_gecikme/ (enkoder + CCR gecikmesi)
                    [--dtk-off G.csv --dtk-on H.csv]      enkodersiz + gözlemci ölü zaman düzeltmesi (obs_dt_comp = 1)
                    [--nodelay E.csv]                     tarama: enkodersiz, HCA açık, ccr_preload_delay = 0
                    [--lpf F.csv]                         tarama: enkodersiz, HCA açık, ω̂m → kontrolcü 50 Hz alçak geçiren
                    [--out KLASÖR]

Çıktı klasörü verilmezse PNG'ler ve metrics.txt bu betiğin yanına yazılır.

Pencereler: enkodersiz koşular 2.05–2.15 s (HCA rampası 1.70–1.75 s'den 0.30 s sonra),
HCA öncesi karşılaştırma penceresi 1.60–1.70 s; enkoder koşuları 0.60–0.70 s (varyant 2).
Harmonik tanımları FOC_HCA_varyant2/plot.py ile aynıdır: 1 MHz ızgara, 2·|Y|/N,
THD(3..13) = √Σ(h=3,5,7,9,11,13)² / temel, THD(2..40), THD(≤2 kHz) = h = 2..20;
tork 6/12/18·fe: 30 kHz kontrol anlarındaki tork örneklerinin FFT'si; τ_k: ln(2|E_k|)
doğrusal uydurması (rampa bitişinden +0.02 … +0.15 s).

Zaman: CSV 7 anlamlı basamak yazar (t > 1 s'de 1 µs çözünürlük). Enkodersiz decklerde
main.drv.tw = (adımın başlangıç zamanı) − 2.0 kaydedilir; bir satırın tw'si bir ÖNCEKİ
satırın zamanıdır, buradan kesin satır zamanları geri kurulur (tam_zaman()).
"""
import argparse
import os

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
FE = 100.0
FS = 1e6
TS = 1 / 30000.0
P = 4
RPM = 60 / (2 * np.pi)
DV = 310 * 2e-6 * 15e3                  # 9.3 V
ORD = [5, 7, 11, 13, 17, 19]
HARM = [3, 5, 7, 9, 11, 13]
HARM_X = [3, 5, 7, 9, 11, 13, 17, 19, 23, 25]
F_LPF = 2000.0
INC_LIM = 2.0 ** -9 / TS                # 58.6, hca_lib.h artış kırpması
KI = {5: 3505.1, 7: 3691.6, 11: 3865.0, 13: 3967.1, 17: 4829.0, 19: 5011.4}
W_FINAL = 157.07963267948966
PRE = "main.drv."

# senaryo pencereleri
SL = dict(win=(2.05, 2.15), fit=(1.77, 1.90), ramp=(1.70, 1.77), pre=(1.60, 1.70))
ENC = dict(win=(0.60, 0.70), fit=(0.37, 0.50), ramp=(0.30, 0.37), pre=None)
T_AL1, T_AL2, T_H, T_RAMP_END, T_LOAD0 = 0.15, 0.30, 0.50, 1.30, 1.35

ap = argparse.ArgumentParser()
for a in ("on", "off", "enc-off", "enc-on", "encd-off", "encd-on", "dtk-off", "dtk-on", "nodelay", "lpf"):
    ap.add_argument("--" + a)
ap.add_argument("--out", default=HERE)
args = ap.parse_args()
out = args.out
os.makedirs(out, exist_ok=True)

BASE = ["omega", "omega_ref", "w_dev", "motor_i_d", "motor_i_q", "id_ref", "iq_ref", "torque_em",
        "t_load", "motor_pmsm.m.i_a", "hca_alpha", "hca_beta", "hca_ctl", "hca_n_calls", "hca_n_repeats"] + \
       [f"u{k}_mag" for k in ORD] + [f"e{k}_mag" for k in ORD]
SLX = ["tw", "theta_e_w", "omega_m_hat", "w_err", "err_obs", "err_pll", "mode", "psi_a_hat", "flux_ratio",
       "pll_err", "obs_fault", "dv_step", "v_limited"]


def load(path, sensorless, cols=None):
    head = pd.read_csv(path, nrows=0).columns
    want = cols if cols is not None else BASE + (SLX if sensorless else [])
    use = ["Time"] + [PRE + c for c in want if PRE + c in head]
    d = pd.read_csv(path, usecols=use)
    r = {c[len(PRE):]: d[c].values for c in use if c != "Time"}
    t = d["Time"].values
    if "tw" in r:                                    # kesin satır zamanları
        tp = r["tw"][1:] + 2.0
        r = {k: v[:-1] for k, v in r.items()}
        r["t_csv"] = t[:-1]
        t = tp
    r["t"] = t
    return r


def tick_idx(r, t0, t1):
    tk = np.arange(int(np.ceil(t0 / TS - 1e-9)), int(np.floor(t1 / TS + 1e-9))) * TS
    i = np.minimum(np.searchsorted(r["t"], tk + 0.5 * TS), len(r["t"]) - 1)
    return tk, i


def lpf1(x, fc, fs):
    a = np.exp(-2 * np.pi * fc / fs)
    try:
        from scipy.signal import lfilter
        y, _ = lfilter([1 - a], [1, -a], x, zi=np.array([a * x[0]]))
        return y
    except ImportError:
        y = np.empty_like(x)
        acc = x[0]
        for i, v in enumerate(x):
            acc = a * acc + (1 - a) * v
            y[i] = acc
        return y


def spectrum(x):
    n = len(x)
    y = 2 * np.abs(np.fft.rfft(x)) / n
    return np.arange(len(y)) * FS / n, y


def harmonics(f, a):
    def at(h):
        return a[np.argmin(np.abs(f - h * FE))]
    a1 = at(1)
    allh = {h: at(h) for h in range(2, 41)}
    thd = 100 * np.sqrt(sum(allh[h] ** 2 for h in HARM)) / a1
    thd40 = 100 * np.sqrt(sum(allh[h] ** 2 for h in range(2, 41))) / a1
    thd2k = 100 * np.sqrt(sum(allh[h] ** 2 for h in range(2, 21))) / a1
    return {"a1": a1, "h": allh, "thd": thd, "thd40": thd40, "thd2k": thd2k}


def ripple(x):
    return {"ort": x.mean(), "tt": np.ptp(x), "std": x.std()}


def comp(x, tt, f):
    return 2 * np.abs(np.mean(x * np.exp(-2j * np.pi * f * tt)))


def analyse(r, sc):
    """Varyant 2 ile aynı tanımlar: faz-A akımı, tork, hız, HCA."""
    t = r["t"]
    w0, w1 = sc["win"]
    res = {}
    tg = np.arange(w0 - 0.02, w1, 1 / FS)
    ia = np.interp(tg, t, r["motor_pmsm.m.i_a"])
    ia_f = lpf1(ia, F_LPF, FS)
    m = tg >= w0 - 1e-12
    res["tg"], res["ia"], res["ia_f"] = tg[m], ia[m], ia_f[m]
    for key, x in (("raw", ia[m]), ("lpf", ia_f[m])):
        f, a = spectrum(x)
        res[key] = {"f": f, "a": a, **harmonics(f, a)}
    tk = np.arange(round(w0 / TS), round(w1 / TS)) * TS
    res["tk"] = tk
    for k in ("torque_em", "omega", "w_dev", "motor_i_d", "motor_i_q"):
        res[k + "_k"] = np.interp(tk, t, r[k])
    res["te_rip_k"] = ripple(res["torque_em_k"])
    res["rpm_rip_k"] = ripple(res["w_dev_k"] * RPM)
    res["id_rip_k"] = ripple(res["motor_i_d_k"])
    res["iq_rip_k"] = ripple(res["motor_i_q_k"])
    te = res["torque_em_k"] - res["torque_em_k"].mean()
    n = len(te)
    yt = 2 * np.abs(np.fft.rfft(te)) / n
    ft = np.arange(len(yt)) / (n * TS)
    res["te_h"] = {m_: yt[np.argmin(np.abs(ft - m_ * FE))] for m_ in (6, 12, 18)}
    res["te_spec"] = (ft, yt)
    xs = np.interp(tk, t, r["motor_pmsm.m.i_a"])
    ys = 2 * np.abs(np.fft.rfft(xs)) / len(xs)
    fs_ = np.arange(len(ys)) / (len(xs) * TS)
    res["ia_s"] = {h: ys[np.argmin(np.abs(fs_ - h * FE))] for h in ORD}
    mw = (t >= w0) & (t <= w1)
    res["fe"] = P * np.mean(r["omega"][mw]) / (2 * np.pi)
    res["id_mean"], res["iq_mean"] = r["motor_i_d"][mw].mean(), r["motor_i_q"][mw].mean()
    res["te_mean"] = r["torque_em"][mw].mean()
    # HCA
    h = {"u": {}, "e": {}, "tau": {}, "r2": {}, "e0": {}, "e1": {}, "kie": {}}
    fit = (t >= sc["fit"][0]) & (t <= sc["fit"][1])
    ramp = (t >= sc["ramp"][0]) & (t <= sc["ramp"][1])
    for k in ORD:
        u, e = r[f"u{k}_mag"], r[f"e{k}_mag"]
        h["u"][k], h["e"][k] = u[mw].mean(), e[mw].mean()
        x, y = t[fit], np.log(np.maximum(e[fit], 1e-12))
        A = np.vstack([x, np.ones_like(x)]).T
        coef, *_ = np.linalg.lstsq(A, y, rcond=None)
        h["tau"][k] = -1 / coef[0] if coef[0] < 0 else np.inf
        h["r2"][k] = 1 - np.sum((y - A @ coef) ** 2) / np.sum((y - y.mean()) ** 2)
        h["e0"][k], h["e1"][k] = np.interp(w0, t, e), np.interp(w1, t, e)
        h["kie"][k] = KI[k] * e[ramp].max() / 2
    h["ua_max"], h["ub_max"] = np.abs(r["hca_alpha"]).max(), np.abs(r["hca_beta"]).max()
    h["ua_win"], h["ub_win"] = np.abs(r["hca_alpha"][mw]).max(), np.abs(r["hca_beta"][mw]).max()
    satm = np.maximum(np.abs(r["hca_alpha"]), np.abs(r["hca_beta"])) >= 8.0 - 1e-6
    h["n_sat"] = int(np.count_nonzero(satm))
    h["t_sat"] = t[np.flatnonzero(satm)[0]] if satm.any() else np.nan
    tkw, iw = tick_idx(r, w0, w1)
    sw = np.maximum(np.abs(r["hca_alpha"][iw]), np.abs(r["hca_beta"][iw])) >= 8.0 - 1e-6
    h["sat_share_win"] = 100 * sw.mean()
    h["calls"], h["reps"] = int(r["hca_n_calls"][-1]), int(r["hca_n_repeats"][-1])
    h["ctl_end"] = r["hca_ctl"][-1]
    res["hca"] = h
    return res


def obs_window(r, w):
    """Gözlemci açı hatası (θ̂ ve θ_obs) ve hız kestirim hatası, tick örnekleri."""
    tk, i = tick_idx(r, *w)
    eo, ep = np.degrees(r["err_obs"][i]), np.degrees(r["err_pll"][i])
    we = r["w_err"][i]
    fe = P * np.mean(r["omega"][i]) / (2 * np.pi)
    o = {"fe": fe}
    for nm, x in (("obs", eo), ("pll", ep)):
        o[nm] = {"mean": x.mean(), "pp": np.ptp(x), "std": x.std(),
                 "h6": comp(x, tk, 6 * fe), "h12": comp(x, tk, 12 * fe), "h1": comp(x, tk, fe)}
    o["w"] = {"mean": we.mean(), "pp": np.ptp(we), "std": we.std(), "h6": comp(we, tk, 6 * fe)}
    o["fr"] = r["flux_ratio"][i].mean()
    return o


def handover(r):
    tk, i = tick_idx(r, 0.0, 1.0)
    mode = r["mode"][i]
    kh = np.flatnonzero(mode >= 2.5)[0]
    th = tk[kh]
    ep = np.degrees(r["err_pll"][i])
    eo = np.degrees(r["err_obs"][i])
    w = r["omega"][i]
    wr = r["omega_ref"][i]
    dv = r["dv_step"][i]
    idr, iqr = r["id_ref"][i], r["iq_ref"][i]
    is_ = np.hypot(r["motor_i_d"], r["motor_i_q"])
    t = r["t"]
    pre = (tk >= th - 0.05) & (tk < th)
    post = (tk >= th) & (tk < th + 0.2)
    r0, r1 = (t >= th - 0.05) & (t < th), (t >= th) & (t < th + 0.1)
    ew = w - wr
    o = dict(t=th, dth=np.degrees(np.arctan2(-idr[kh], iqr[kh])), ep=ep[kh], eo=eo[kh],
             dv=dv[kh], dv_pre_max=dv[pre].max(), dv_pre_mean=dv[pre].mean(),
             is_pre=(is_[r0].min(), is_[r0].max()), is_post=is_[r1].max(),
             ew_pre=(ew[pre].min(), ew[pre].max()), ew_post=(ew[post].min(), ew[post].max()),
             ep_pre=(ep[pre].min(), ep[pre].max()), ep_post=(ep[post].min(), ep[post].max()),
             ep_max_02=np.abs(ep[(tk >= th) & (tk < th + 0.3)]).max())
    return o


def conv(r, thr, t_to=np.inf, key="err_pll"):
    tk, i = tick_idx(r, 0.0, r["t"][-1])
    e = np.abs(np.degrees(r[key][i]))
    bad = np.flatnonzero((e >= thr) & (tk < t_to))
    if bad.size == 0:
        return 0.0
    return tk[bad[-1] + 1] if bad[-1] + 1 < len(tk) and tk[bad[-1] + 1] < t_to else np.nan


lines = []


def say(s=""):
    lines.append(s)
    print(s)


def red(a, b):
    return 100 * (1 - b / a) if a else float("nan")


# ═════════════════════════ YÜKLE ═════════════════════════════════════════════
R, A = {}, {}
for key, path, sl in (("off", args.off, True), ("on", args.on, True), ("enc_off", args.enc_off, False),
                      ("enc_on", args.enc_on, False), ("encd_off", args.encd_off, False),
                      ("encd_on", args.encd_on, False), ("dtk_off", args.dtk_off, True),
                      ("dtk_on", args.dtk_on, True), ("lpf", args.lpf, True)):
    if path:
        R[key] = load(path, sl)
        A[key] = analyse(R[key], SL if sl else ENC)
V = {}
VCOLS = ["tw", "omega", "omega_ref", "err_obs", "err_pll", "w_err", "flux_ratio", "mode", "motor_i_d",
         "motor_i_q", "motor_pmsm.m.i_a", "hca_ctl"]
for key, path in (("nodelay", args.nodelay),):
    if path:
        V[key] = load(path, True, VCOLS)

LBL = {"enc_off": "enkoder, HCA kapalı", "enc_on": "enkoder, HCA açık",
       "encd_off": "enkoder+gecikme, HCA kapalı", "encd_on": "enkoder+gecikme, HCA açık",
       "off": "enkodersiz, HCA kapalı", "on": "enkodersiz, HCA açık",
       "dtk_off": "enkodersiz+ÖZD, HCA kapalı", "dtk_on": "enkodersiz+ÖZD, HCA açık",
       "lpf": "tarama: enkodersiz, ω̂m 50 Hz AGF, HCA açık"}

# ═════════════════════════ METRİKLER ═════════════════════════════════════════
say("FOC_HCA_enkodersiz — enkodersiz FOC (aktif akı Ortega gözlemcisi + PLL) + 6 harmonikli HCA, "
    "2 µs ölü zaman, CCR önyükleme gecikmesi")
for k in R:
    r = R[k]
    sc = ENC if k.startswith("enc") else SL
    exp_ticks = int(np.count_nonzero(np.arange(int(r["t"][-1] / TS) + 3) * TS <= r["t"][-1] + 1e-12))
    extra = ""
    if "t_csv" in r:
        extra = f", |t_kesin − t_csv| maks {1e6 * np.abs(r['t'] - r['t_csv']).max():.3f} µs"
    say(f"[{k}] {len(r['t'])} satır, t_son = {r['t'][-1]:.4f} s, pencere {sc['win'][0]:.2f}–{sc['win'][1]:.2f} s, "
        f"fe(pencere) = {A[k]['fe']:.4f} Hz, HCA_Process {A[k]['hca']['calls']} "
        f"(tekrar {A[k]['hca']['reps']}, tekil {A[k]['hca']['calls'] - A[k]['hca']['reps']}, beklenen ≈ {exp_ticks}), "
        f"hca_ctl sonu {A[k]['hca']['ctl_end']:.2f}{extra}")

# ── 1) gözlemci, kararlı hal ──
say()
say("[1] Gözlemci, kararlı hal (1500 rpm, 3 N·m), tick örnekleri; açı hatası = kestirim − gerçek θe")
OBS = {}
rows = [("off", SL["win"], "HCA kapalı"), ("on", SL["win"], "HCA açık"),
        ("dtk_off", SL["win"], "ÖZD, HCA kapalı"), ("dtk_on", SL["win"], "ÖZD, HCA açık"),
        ("lpf", SL["win"], "tarama: ω̂m AGF, HCA açık")]
for k, w, lbl in rows:
    if k not in R:
        continue
    o = obs_window(R[k], w)
    OBS[(k, w)] = o
    for nm, tag in (("pll", "θ̂ (PLL)"), ("obs", "θ_obs   ")):
        x = o[nm]
        say(f"  {lbl:36s} {tag}: ort {x['mean']:7.3f}°  tt {x['pp']:6.3f}°  std {x['std']:6.3f}°  "
            f"6·fe {x['h6']:6.4f}°  12·fe {x['h12']:6.4f}°")
    say(f"  {lbl:36s} ω̂m − ω : ort {o['w']['mean']:8.4f} rad/s  tt {o['w']['pp']:7.4f}  std {o['w']['std']:7.4f}  "
        f"6·fe {o['w']['h6']:7.4f} rad/s;  |η̂|/ψa_ref = {o['fr']:.4f}")
for k, lbl in (("nodelay", "tarama: HCA açık, CCR gecikmesi YOK"),):
    if k in V:
        o = obs_window(V[k], SL["win"])
        OBS[(k, SL["win"])] = o
        for nm, tag in (("pll", "θ̂ (PLL)"), ("obs", "θ_obs   ")):
            x = o[nm]
            say(f"  {lbl:36s} {tag}: ort {x['mean']:7.3f}°  tt {x['pp']:6.3f}°  std {x['std']:6.3f}°  "
                f"6·fe {x['h6']:6.4f}°  12·fe {x['h12']:6.4f}°")
        say(f"  {lbl:36s} ω̂m − ω : ort {o['w']['mean']:8.4f} rad/s  tt {o['w']['pp']:7.4f};  |η̂|/ψa_ref = {o['fr']:.4f}")

# ── 2) etkileşim ──
if ("on", SL["win"]) in OBS and ("off", SL["win"]) in OBS:
    say()
    say("[2] Etkileşim: HCA, gözlemcinin açı hatasını değiştiriyor mu? Aynı pencere (2.05–2.15 s), HCA kapalı → açık")
    for pre_, lb in (("", "doğrudan (gözlemciye ham v)"), ("dtk_", "ÖZD (gözlemciye ölü zaman düzeltmeli v)")):
        if (pre_ + "off", SL["win"]) not in OBS or (pre_ + "on", SL["win"]) not in OBS:
            continue
        a_, b_ = OBS[(pre_ + "off", SL["win"])], OBS[(pre_ + "on", SL["win"])]
        say(f"  {lb}:")
        for nm, tag in (("obs", "θ_obs"), ("pll", "θ̂")):
            say(f"    {tag:5s}: ortalama {a_[nm]['mean']:.3f}° → {b_[nm]['mean']:.3f}° "
                f"(fark {b_[nm]['mean'] - a_[nm]['mean']:+.3f}°); 6·fe {a_[nm]['h6']:.4f} → {b_[nm]['h6']:.4f}°; "
                f"12·fe {a_[nm]['h12']:.4f} → {b_[nm]['h12']:.4f}°; tt {a_[nm]['pp']:.3f} → {b_[nm]['pp']:.3f}°")
        say(f"    ω̂m − ω 6·fe {a_['w']['h6']:.4f} → {b_['w']['h6']:.4f} rad/s; |η̂|/ψa_ref {a_['fr']:.4f} → {b_['fr']:.4f}")
    say("  Zincir (tick örnekleri, 600 Hz bileşeni, pencere): ω̂m → hız PI'ı (Kp_s = 0.14206) → iq_ref → akım PI'ı ↔ HCA")
    for k in ("off", "on", "dtk_off", "dtk_on", "lpf"):
        if k not in R:
            continue
        r = R[k]
        tk, i = tick_idx(r, *SL["win"])
        f6 = 6 * OBS[(k, SL["win"])]["fe"]
        c = {c_: comp(r[c_][i] - r[c_][i].mean(), tk, f6) for c_ in ("omega_m_hat", "iq_ref", "motor_i_q")}
        say(f"    {LBL[k]:42s}: ω̂m {c['omega_m_hat']:.4f} rad/s, Kp_s·ω̂m {1e3 * 0.14206 * c['omega_m_hat']:6.2f} mA, "
            f"iq_ref {1e3 * c['iq_ref']:6.2f} mA, gerçek iq {1e3 * c['motor_i_q']:6.2f} mA")

# ── 3) devir teslim, yakınsama, izleyici ──
for k in ("off", "on", "dtk_off", "dtk_on"):
    if k not in R:
        continue
    r = R[k]
    say()
    say(f"[3] {LBL[k]}: devir teslim, yakınsama, izleyici")
    tk_, i_ = tick_idx(r, 0, T_AL2)
    th_ = np.degrees(r["theta_e_w"][i_])
    for lb, tgt, a, b in (("hizalama 1 (−90°)", -90.0, T_AL1 - 0.05, T_AL1), ("hizalama 2 (0°)", 0.0, T_AL2 - 0.05, T_AL2)):
        m = (tk_ >= a) & (tk_ < b)
        e = (th_[m] - tgt + 180) % 360 - 180
        say(f"  {lb}, son 50 ms: rotor − hedef {e.min():.1f} … {e.max():.1f}°")
    hv = handover(r)
    say(f"  devir teslim tick'i {hv['t'] * 1e3:.3f} ms: Δ = θ_f − θ̂ = {hv['dth']:.2f}°, θ̂ hatası {hv['ep']:.2f}°, "
        f"θ_obs hatası {hv['eo']:.2f}°")
    say(f"  θ̂ hatası: önceki 50 ms {hv['ep_pre'][0]:.1f} … {hv['ep_pre'][1]:.1f}°, sonraki 200 ms {hv['ep_post'][0]:.1f} … "
        f"{hv['ep_post'][1]:.1f}°, sonraki 300 ms |maks| {hv['ep_max_02']:.1f}°")
    say(f"  v_αβ adımı {hv['dv']:.3f} V (önceki 50 ms maks {hv['dv_pre_max']:.3f}, ort {hv['dv_pre_mean']:.3f} V); "
        f"|i_s| önceki 50 ms {hv['is_pre'][0]:.3f}–{hv['is_pre'][1]:.3f} A, sonraki 100 ms maks {hv['is_post']:.3f} A")
    say(f"  ω − ω_ref: önceki 50 ms {hv['ew_pre'][0]:+.2f} … {hv['ew_pre'][1]:+.2f}, sonraki 200 ms "
        f"{hv['ew_post'][0]:+.2f} … {hv['ew_post'][1]:+.2f} rad/s")
    tk, i = tick_idx(r, 0, r["t"][-1])
    ep = np.degrees(r["err_pll"][i])
    for lb, a, b in (("hizalama 1 sonu", T_AL1 - 0.01, T_AL1), ("hizalama 2 sonu", T_AL2 - 0.01, T_AL2),
                     ("I/f 0.40–0.50 s", 0.40, T_H), ("CL 0.55–0.60 s (~430 rpm)", 0.55, 0.60),
                     ("CL 0.90–1.00 s (~900 rpm)", 0.90, 1.00), ("CL 1.20–1.30 s (~1400 rpm)", 1.20, 1.30)):
        m = (tk >= a) & (tk < b)
        say(f"  {lb:28s}: θ̂ hatası ort {ep[m].mean():7.2f}°, aralık {ep[m].min():7.2f} … {ep[m].max():7.2f}°")
    for thr in (30.0, 10.0, 5.0):
        c1, c2 = conv(r, thr, T_LOAD0), conv(r, thr)
        say(f"  |θ̂ hatası| < {thr:4.1f}° kalıcı: yükten önce (t < {T_LOAD0} s) {c1 * 1e3 if np.isfinite(c1) else np.nan:7.1f} ms, "
            f"koşu sonuna dek {c2 * 1e3 if np.isfinite(c2) else np.nan:7.1f} ms")
    cl = tk >= hv["t"]
    fr = r["flux_ratio"][i][cl]
    pe = np.abs(r["pll_err"][i][cl])
    say(f"  kapalı çevrim: |η̂|/ψa_ref {fr.min():.3f} … {fr.max():.3f} (eşik 0.5–1.5), |ε| maks {pe.max():.3f} "
        f"(eşik 0.5), gözlemci kayıp bayrağı {'KALKTI' if r['obs_fault'].max() > 0.5 else 'hiç kalkmadı'}")
    # firmware ek kontrolleri
    whe = np.abs(r["omega_m_hat"][i]) * P
    eta = r["psi_a_hat"][i]
    dw = np.abs(r["omega_ref"][i] - r["omega_m_hat"][i]) * RPM
    long_ = 0.0
    run = 0.0
    for v in (dw[cl] > 400):
        run = run + TS if v else 0.0
        long_ = max(long_, run)
    say(f"  firmware kontrolleri: |ω̂e| maks {whe.max():.0f} rad/s (kıskaç 2π·1 kHz = 6283); |η̂| min (t > 10 ms) "
        f"{1e3 * eta[tk > 0.01].min():.2f} mWb (PLL güncelleme eşiği 1 mWb); kapalı çevrimde ω_ref min "
        f"{r['omega_ref'][i][cl].min() * RPM:.1f} rpm (taban 240 rpm); |ω_ref − ω̂m| maks {dw[cl].max():.1f} rpm, "
        f"> 400 rpm en uzun {1e3 * long_:.1f} ms (açma: 100 ms)")
    wtrue = r["omega"]
    t = r["t"]
    m = (t >= T_RAMP_END) & (t < T_LOAD0)
    m2 = (t >= T_LOAD0) & (t < SL["pre"][0])
    say(f"  hız: rampa sonu tepe {wtrue[m].max():.3f} rad/s; yük düşümü min {wtrue[m2].min():.3f} rad/s "
        f"({(wtrue[m2].min() - W_FINAL) * RPM:+.1f} rpm)")
    tl, il = tick_idx(r, 0.0, r["t"][-1])
    lim = r["v_limited"][il]
    say(f"  gerilim vektörü sınırında tick: {int(lim.sum())} (hizalama {int(lim[tl < T_AL2].sum())}, I/f "
        f"{int(lim[(tl >= T_AL2) & (tl < T_H)].sum())}, kapalı çevrim {int(lim[tl >= T_H].sum())})")

# ── 4) HCA ve faz akımı ──
say()
COLS = [k for k in ("enc_off", "enc_on", "encd_off", "encd_on", "off", "on", "dtk_off", "dtk_on", "lpf") if k in A]
SHORT = {"enc_off": "enk kapalı", "enc_on": "enk açık", "encd_off": "enk+gck kpl", "encd_on": "enk+gck açık",
         "off": "enks kapalı", "on": "enks açık", "dtk_off": "ÖZD kapalı", "dtk_on": "ÖZD açık", "lpf": "AGF açık"}
say("[4] Faz-A akımı ve HCA — karşılaştırma tablosu (aynı çalışma noktası: 1500 rpm, 3 N·m, fe = 100 Hz)")
say("    enk = enkoder FOC_HCA_varyant2 (CCR gecikmesi YOK); enk+gck = enkoder + CCR gecikmesi (enkoder_gecikme/);")
say("    enks = enkodersiz (bu klasör, CCR gecikmesi VAR); ÖZD = enkodersiz + gözlemci girişinde ölü zaman düzeltmesi.")
say("    Enkoder koşularında hız PI'ı FOC_HCA'nın SO kazançları")
say("    (Kp 2.109, Ki 794), enkodersizde aşama 1'in kazançları (Kp 0.142, Ki 2.143).")
hdr = "  " + f"{'':26s}" + "".join(f"{SHORT[k]:>14s}" for k in COLS)
say(hdr)


def row(name, f, fmt="{:14.3f}"):
    say("  " + f"{name:26s}" + "".join(fmt.format(f(k)) for k in COLS))


row("temel [A]", lambda k: A[k]["raw"]["a1"], "{:14.4f}")
for h in HARM_X:
    row(f"{h}. harmonik ham [mA]", lambda k, h=h: 1e3 * A[k]["raw"]["h"][h])
row("THD(3..13) ham [%]", lambda k: A[k]["raw"]["thd"])
row("THD(2..40) ham [%]", lambda k: A[k]["raw"]["thd40"])
row("THD(≤2 kHz) ham [%]", lambda k: A[k]["raw"]["thd2k"])
row("THD(3..13) 2kHz LPF [%]", lambda k: A[k]["lpf"]["thd"])
row("THD(2..40) 2kHz LPF [%]", lambda k: A[k]["lpf"]["thd40"])
row("THD(≤2 kHz) 2kHz LPF [%]", lambda k: A[k]["lpf"]["thd2k"])
for h in ORD:
    row(f"{h}. harm., tick örn. [mA]", lambda k, h=h: 1e3 * A[k]["ia_s"][h])
for m_ in (6, 12, 18):
    row(f"tork {m_}·fe [mN·m]", lambda k, m_=m_: 1e3 * A[k]["te_h"][m_])
row("tork tt, tick [mN·m]", lambda k: 1e3 * A[k]["te_rip_k"]["tt"])
row("tork std, tick [mN·m]", lambda k: 1e3 * A[k]["te_rip_k"]["std"])
row("hız tt, tick [rpm]", lambda k: A[k]["rpm_rip_k"]["tt"], "{:14.4f}")
row("i_d tt, tick [mA]", lambda k: 1e3 * A[k]["id_rip_k"]["tt"])
row("i_q tt, tick [mA]", lambda k: 1e3 * A[k]["iq_rip_k"]["tt"])
row("ort. gerçek i_d [A]", lambda k: A[k]["id_mean"], "{:14.4f}")
row("ort. gerçek i_q [A]", lambda k: A[k]["iq_mean"], "{:14.4f}")
row("ort. T_em [N·m]", lambda k: A[k]["te_mean"], "{:14.4f}")
row("fe (pencere) [Hz]", lambda k: A[k]["fe"], "{:14.4f}")
ON_COLS = [k for k in ("enc_on", "encd_on", "on", "dtk_on", "lpf") if k in A]
say()
say("  HCA enjeksiyonu 2|U_k| (α, pencere ort.) ve ölü zaman teorisi (4/π)·9.3 V/k; τ_k (R²); 2|E_k| pencere başı → sonu")
say("   k  teori [V]" + "".join(f"   2|U| {SHORT[k]:>11s}" for k in ON_COLS) + "".join(f"   τ {SHORT[k]:>11s}" for k in ON_COLS)
    + "   2|E| enks açık [µA]   maks|Ki||E| rampa (enks)")
for kk in ORD:
    th = 4 / np.pi * DV / kk
    s1 = "".join(f"   {A[k]['hca']['u'][kk]:17.3f}" for k in ON_COLS)
    s2 = "".join(f"   {1e3 * A[k]['hca']['tau'][kk]:8.1f} ({A[k]['hca']['r2'][kk]:.3f})" for k in ON_COLS)
    h = A["on"]["hca"] if "on" in A else None
    s3 = f"   {1e6 * h['e0'][kk]:8.2f} → {1e6 * h['e1'][kk]:7.2f}   {h['kie'][kk]:7.1f} {'>58.6' if h['kie'][kk] > INC_LIM else ''}" if h else ""
    say(f"  {kk:2d}  {th:8.3f}" + s1 + s2 + s3)
say("  2|E_k| (α) pencere başı → sonu [µA]:")
for kk in ORD:
    say(f"  {kk:2d}" + "".join(f"   {SHORT[k]:>11s} {1e6 * A[k]['hca']['e0'][kk]:7.2f} → {1e6 * A[k]['hca']['e1'][kk]:7.2f}" for k in ON_COLS))
for k in ON_COLS:
    h = A[k]["hca"]
    sat = (f"ilk ±8 V örneği {h['t_sat']:.4f} s, pencerede sınırdaki tick oranı {h['sat_share_win']:.1f} % — "
           f"τ uydurması ve pencere değerleri KARARLI HAL DEĞİL (doymuş)") if np.isfinite(h["t_sat"]) else "±8 V sınırına hiç ulaşılmadı"
    say(f"  HCA toplam çıkış tepe, {LBL[k]}: tüm koşu |u_α| {h['ua_max']:.3f} V, |u_β| {h['ub_max']:.3f} V; pencere "
        f"{h['ua_win']:.3f} / {h['ub_win']:.3f} V; {sat}")

say()
say("[5] Etkileşim — azalmalar (HCA kapalı → açık), aynı sürücüde:")
for a, b, lbl in (("enc_off", "enc_on", "enkoder"), ("encd_off", "encd_on", "enkoder+gecikme"), ("off", "on", "enkodersiz"),
                  ("dtk_off", "dtk_on", "enkodersiz+ÖZD")):
    if a in A and b in A:
        say(f"  {lbl:16s}: THD(3..13) {A[a]['raw']['thd']:.3f} → {A[b]['raw']['thd']:.3f} % ({red(A[a]['raw']['thd'], A[b]['raw']['thd']):.1f} %), "
            f"THD(≤2 kHz) {A[a]['raw']['thd2k']:.3f} → {A[b]['raw']['thd2k']:.3f} %, tork 6·fe "
            f"{1e3 * A[a]['te_h'][6]:.3f} → {1e3 * A[b]['te_h'][6]:.3f} mN·m, 12·fe {1e3 * A[a]['te_h'][12]:.3f} → "
            f"{1e3 * A[b]['te_h'][12]:.3f}")

print()
with open(os.path.join(out, "metrics.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")

# ═════════════════════════ GRAFİKLER ════════════════════════════════════════
COL = {"off": "tab:blue", "on": "tab:red", "enc_on": "tab:olive", "enc_off": "tab:gray",
       "encd_on": "tab:purple", "encd_off": "tab:pink", "dtk_off": "tab:cyan", "dtk_on": "tab:green",
       "lpf": "tab:brown"}
KCOL = dict(zip(ORD, ("tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple", "tab:brown")))
SUB = "310 V, 15 kHz SVPWM, 2 µs ölü zaman, CCR gecikmesi, 30 kHz kontrolcü, enkodersiz (aktif akı + PLL)"


def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


def save(fig, name):
    fig.tight_layout(rect=(0, 0, 1, 0.985))
    fig.savefig(os.path.join(out, name), dpi=130)
    plt.close(fig)


def ticks(r, t0, t1, key):
    tk, i = tick_idx(r, t0, t1)
    return tk, r[key][i]


def shade(ax):
    for a, b, c in ((0, T_AL2, "#f2e6d9"), (T_AL2, T_H, "#eaf2e6")):
        ax.axvspan(a, b, color=c, zorder=0, lw=0)
    ax.axvspan(*SL["ramp"][:1], SL["ramp"][0] + 0.05, color="#f0e6f2", zorder=0, lw=0)
    ax.axvspan(*SL["win"], color="0.88", zorder=0, lw=0)


# 1) açı
fig, ax = plt.subplots(4, 1, figsize=(12, 14))
for k in ("off", "on"):
    tk, e = ticks(R[k], 0, R[k]["t"][-1], "err_pll")
    ax[0].plot(tk, np.degrees(e), lw=0.6, color=COL[k], label=f"θ̂ − θe, {LBL[k]}")
shade(ax[0])
ax[0].set_ylim(-180, 180)
ax[0].set_yticks(np.arange(-180, 181, 45))
ax[0].set_xlim(0, R["on"]["t"][-1])
ax[0].set_ylabel("Açı hatası [°]")
ax[0].set_title("θ̂ hatası, tüm koşu (bej: hizalama, yeşil: I/f, mor: HCA rampası, gri: metrik penceresi)", fontsize=10)
for k in ("off", "on"):
    tk, e = ticks(R[k], 0, 1.0, "err_pll")
    ax[1].plot(tk, np.degrees(e), lw=0.8, color=COL[k], label=f"θ̂ − θe, {LBL[k]}")
    tk, e = ticks(R[k], 0, 1.0, "err_obs")
    ax[1].plot(tk, np.degrees(e), lw=0.6, ls="--", color=COL[k], alpha=0.7, label=f"θ_obs − θe, {LBL[k]}")
if "dtk_on" in R:
    tk, e = ticks(R["dtk_on"], 0, 1.0, "err_pll")
    ax[1].plot(tk, np.degrees(e), lw=0.9, color="tab:green", label="θ̂ − θe, ÖZD (gözlemciye ölü zaman düzeltmesi)")
ax[1].axvline(T_H, color="k", ls=":", lw=0.8)
ax[1].set_xlim(0.25, 1.0)
ax[1].set_ylim(-40, 70)
ax[1].set_ylabel("Açı hatası [°]")
ax[1].set_title("Yakınlaştırma: I/f, devir teslim (0.50 s, 300 rpm) ve hız rampası", fontsize=10)
for k in [k_ for k_ in ("off", "on", "dtk_on") if k_ in R]:
    tk, e = ticks(R[k], 1.2, R[k]["t"][-1], "err_pll")
    ax[2].plot(tk, np.degrees(e), lw=0.8, color=COL[k], label=f"θ̂ − θe, {LBL[k]}")
    tk, e = ticks(R[k], 1.2, R[k]["t"][-1], "err_obs")
    ax[2].plot(tk, np.degrees(e), lw=0.5, color=COL[k], alpha=0.5, label=f"θ_obs − θe, {LBL[k]}")
ax[2].axvspan(*SL["win"], color="0.88", zorder=0, lw=0)
ax[2].axvspan(SL["ramp"][0], SL["ramp"][0] + 0.05, color="#f0e6f2", zorder=0, lw=0, label="hca_ctl rampası")
ax[2].set_xlim(1.2, R["on"]["t"][-1])
ax[2].set_ylabel("Açı hatası [°]")
ax[2].set_title("Yük (1.35–1.40 s), HCA devreye girişi ve kararlı hal: ölü zamanın gözlemciye etkisi", fontsize=10)
for k in [k_ for k_ in ("off", "on", "dtk_on") if k_ in R]:
    tk, e = ticks(R[k], *SL["win"], "err_obs")
    x = np.degrees(e) - np.degrees(e).mean()
    y = 2 * np.abs(np.fft.rfft(x)) / len(x)
    f = np.arange(len(y)) / (len(x) * TS)
    mm = f <= 2500
    ax[3].semilogy(f[mm], np.maximum(y[mm], 1e-6), marker="o", ms=3, lw=0, color=COL[k],
                   label=f"θ_obs hatası spektrumu, {LBL[k]}")
for m_ in (6, 12, 18):
    ax[3].axvline(m_ * FE, color="k", ls="--", lw=0.7)
    ax[3].text(m_ * FE + 10, 2e-6, f"{m_}·fe", fontsize=8)
ax[3].set_xlim(0, 2500)
ax[3].set_ylim(1e-6, 1)
ax[3].set_xlabel("Frekans [Hz]")
ax[3].set_ylabel("Genlik [°]")
ax[3].set_title("θ_obs hatasının spektrumu, 2.05–2.15 s (ortalama çıkarılmış)", fontsize=10)
for a_ in ax[:3]:
    a_.set_xlabel("Zaman [s]")
for a_, loc in zip(ax, ("lower right", "upper right", "upper right", "upper right")):
    finish(a_, loc)
fig.suptitle(f"Rotor açısı kestirim hatası — {SUB}", fontsize=10)
save(fig, "foc_hca_enk_aci.png")

# 2) hız
fig, ax = plt.subplots(2, 1, figsize=(12, 8))
r = R["on"]
ax[0].plot(r["t"], r["omega"] * RPM, lw=0.8, label="ω (gerçek), HCA açık")
tk, wh = ticks(r, 0, r["t"][-1], "omega_m_hat")
ax[0].plot(tk, wh * RPM, lw=0.8, ls="--", color="tab:red", label="ω̂m (PLL), HCA açık")
ax[0].plot(r["t"], r["omega_ref"] * RPM, "k:", lw=1.2, label="ω_ref")
ax[0].plot(R["off"]["t"], R["off"]["omega"] * RPM, lw=0.6, color="tab:cyan", alpha=0.8, label="ω (gerçek), HCA kapalı")
shade(ax[0])
ax[0].set_ylabel("Hız [rpm]")
ax[0].set_xlim(0, r["t"][-1])
for k in ("off", "on"):
    tk, we = ticks(R[k], 0, R[k]["t"][-1], "w_err")
    ax[1].plot(tk, we, lw=0.5, color=COL[k], label=f"ω̂m − ω, {LBL[k]}")
shade(ax[1])
ax[1].set_ylim(-8, 8)
ax[1].set_xlim(0, r["t"][-1])
ax[1].set_ylabel("Hız kestirim hatası [rad/s]")
for a_ in ax:
    a_.set_xlabel("Zaman [s]")
    finish(a_, "lower right")
fig.suptitle(f"Hız ve hız kestirimi — {SUB}", fontsize=10)
save(fig, "foc_hca_enk_hiz.png")

# 3) FFT
fig, ax = plt.subplots(2, 1, figsize=(13, 9))
show = [k for k in ("off", "on", "dtk_on", "enc_on") if k in A]
offs = dict(zip(show, (-18, -6, 6, 18)))
for k in show:
    s = A[k]["raw"]
    idx = np.array([np.argmin(np.abs(s["f"] - h * FE)) for h in range(1, 26)])
    ax[0].bar(s["f"][idx] + offs[k], s["a"][idx], width=11, color=COL[k],
              label=f"{LBL[k]}: THD(2..40) = {s['thd40']:.3f} %, THD(≤2 kHz) = {s['thd2k']:.3f} %")
for h in ORD:
    ax[0].axvline(h * FE, color="k", ls="--", lw=0.7)
ax[0].set_yscale("log")
ax[0].set_ylim(1e-6, 10)
ax[0].set_xlim(0, 2550)
ax[0].set_xlabel("Frekans [Hz]")
ax[0].set_ylabel("Genlik [A]")
ax[0].set_title("Faz-A akımı FFT, ham (enkodersiz: 2.05–2.15 s; enkoder: 0.6–0.7 s)", fontsize=10)
finish(ax[0])
xb = np.arange(len(ORD))
nb = len(COLS)
for j, k in enumerate(COLS):
    v = [1e3 * A[k]["raw"]["h"][h] for h in ORD]
    bars = ax[1].bar(xb + (j - (nb - 1) / 2) * 0.11, v, width=0.10, color=COL[k], label=LBL[k])
ax[1].set_yscale("log")
ax[1].set_ylim(1e-3, 60)
ax[1].set_xticks(xb)
ax[1].set_xticklabels([f"{h}. ({h * FE:.0f} Hz)" for h in ORD])
ax[1].set_ylabel("Genlik [mA]")
ax[1].set_title("Hedef harmonikler, faz-A akımı (ham)", fontsize=10)
finish(ax[1])
fig.suptitle(f"Faz akımı harmonikleri — {SUB}", fontsize=10)
save(fig, "foc_hca_enk_fft.png")

# 4) HCA çıkışları
for kk_, fname_ in (("on", "foc_hca_enk_cikis.png"), ("dtk_on", "foc_hca_enk_dtk_cikis.png")):
    if kk_ not in R:
        continue
    r = R[kk_]
    fig, ax = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
    ax[0].plot(r["t"], r["hca_alpha"], lw=0.4, label="u_α (HCA α toplam çıkışı)")
    ax[0].plot(r["t"], r["hca_beta"], lw=0.4, label="u_β (HCA β toplam çıkışı)")
    ax[0].axhline(8, color="k", ls=":", lw=0.8)
    ax[0].axhline(-8, color="k", ls=":", lw=0.8, label="±8 V sınırı")
    ax[0].set_ylim(-9, 9)
    ax[0].set_ylabel("HCA gerilimi [V]")
    for k in ORD:
        th = 4 / np.pi * DV / k
        ax[1].plot(r["t"], r[f"u{k}_mag"], lw=1.0, color=KCOL[k], label=f"2|U$_{{{k}}}$| (teori {th:.2f} V)")
        ax[1].axhline(th, color=KCOL[k], ls=":", lw=0.8)
    ax[1].plot(r["t"], r["hca_ctl"], "k--", lw=1.0, label="hca_ctl")
    ax[1].set_ylabel("Enjeksiyon genliği [V] / [-]")
    for k in ORD:
        ax[2].semilogy(r["t"], np.maximum(r[f"e{k}_mag"], 1e-7) * 1e3, lw=1.0, color=KCOL[k],
                       label=f"2|E$_{{{k}}}$|, τ = {1e3 * A[kk_]['hca']['tau'][k]:.0f} ms")
    ax[2].axvspan(*SL["fit"], color="0.7", alpha=0.3, zorder=0, label="τ uydurma aralığı")
    ax[2].set_ylim(1e-4, 50)
    ax[2].set_ylabel("Hata harmoniği 2|E_k| [mA]")
    if "enc_on" in R:
        re_ = R["enc_on"]
        for k in ORD:
            ax[3].semilogy(re_["t"] + (SL["ramp"][0] - ENC["ramp"][0]), np.maximum(re_[f"e{k}_mag"], 1e-7) * 1e3,
                           lw=0.8, ls="--", color=KCOL[k])
        for k in ORD:
            ax[3].semilogy(r["t"], np.maximum(r[f"e{k}_mag"], 1e-7) * 1e3, lw=1.0, color=KCOL[k], label=f"{k}.")
        ax[3].plot([], [], "k--", lw=0.8, label="kesikli: enkoder varyant 2 (zaman kaydırılmış)")
    ax[3].set_ylim(1e-4, 50)
    ax[3].set_ylabel("2|E_k| [mA]")
    ax[3].set_xlabel("Zaman [s]")
    ax[3].set_xlim(1.6, r["t"][-1])
    for a_ in ax:
        a_.axvspan(*SL["win"], color="0.88", zorder=0)
    for a_, loc in zip(ax, ("upper right", "center right", "upper right", "upper right")):
        finish(a_, loc)
    ax[0].set_title(f"HCA çıkışları, {LBL[kk_]} (gri: metrik penceresi; noktalı: (4/π)·9.3 V/k)", fontsize=10)
    save(fig, fname_)

# 5) tork ve hız dalgalanması
fig, ax = plt.subplots(3, 1, figsize=(11, 10))
for k in [k_ for k_ in ("off", "on", "dtk_on") if k_ in A]:
    a = A[k]
    ax[0].plot(a["tk"] * 1e3, a["torque_em_k"], lw=1.0, color=COL[k],
               label=f"{LBL[k]}: tt {a['te_rip_k']['tt'] * 1e3:.1f} mN·m, std {a['te_rip_k']['std'] * 1e3:.2f}")
    ax[1].plot(a["tk"] * 1e3, a["w_dev_k"] * RPM, lw=0.9, color=COL[k],
               label=f"{LBL[k]}: tt {a['rpm_rip_k']['tt']:.4f} rpm")
for k in COLS:
    ft, yt = A[k]["te_spec"]
    mm = ft <= 2500
    ax[2].semilogy(ft[mm], np.maximum(yt[mm], 1e-7) * 1e3, lw=0, marker="o", ms=3, color=COL[k],
                   label=f"{LBL[k]}: 6/12/18·fe = {1e3 * A[k]['te_h'][6]:.2f} / {1e3 * A[k]['te_h'][12]:.2f} / "
                         f"{1e3 * A[k]['te_h'][18]:.2f} mN·m")
for m_ in (6, 12, 18):
    ax[2].axvline(m_ * FE, color="k", ls="--", lw=0.7)
ax[0].set_ylabel("T_em, 30 kHz örnek [N·m]")
ax[0].set_xlabel("Zaman [ms]")
ax[1].set_ylabel("Hız − 1500 [rpm]")
ax[1].set_xlabel("Zaman [ms]")
ax[2].set_ylabel("Tork genliği [mN·m]")
ax[2].set_xlabel("Frekans [Hz]")
ax[2].set_ylim(1e-4, 50)
for a_ in ax:
    finish(a_)
fig.suptitle(f"Tork ve hız dalgalanması, kararlı hal — {SUB}", fontsize=10)
save(fig, "foc_hca_enk_tork_hiz.png")

# 6) genel
fig, ax = plt.subplots(6, 1, figsize=(11, 18), sharex=True)
for k in [k_ for k_ in ("off", "on", "dtk_on") if k_ in R]:
    r = R[k]
    ax[0].plot(r["t"], r["omega"] * RPM, lw=0.8, color=COL[k], label=f"ω, {LBL[k]}")
    tk, e = ticks(r, 0, r["t"][-1], "err_pll")
    ax[1].plot(tk, np.degrees(e), lw=0.6, color=COL[k], label=f"θ̂ − θe, {LBL[k]}")
    ax[2].plot(r["t"], r["motor_i_q"], lw=0.3, color=COL[k], label=f"i_q (gerçek), {LBL[k]}")
    ax[2].plot(r["t"], r["motor_i_d"], lw=0.3, color=COL[k], alpha=0.5)
    ax[3].plot(r["t"], r["torque_em"], lw=0.3, color=COL[k], label=LBL[k])
    tk, fr = ticks(r, 0, r["t"][-1], "flux_ratio")
    ax[4].plot(tk, fr, lw=0.6, color=COL[k], label=f"|η̂|/ψa_ref, {LBL[k]}")
ax[0].plot(R["on"]["t"], R["on"]["omega_ref"] * RPM, "k--", lw=1.0, label="ω_ref")
ax[3].plot(R["on"]["t"], R["on"]["t_load"], "k--", lw=1.0, label="T_yük")
ax[4].axhline(1.5, color="k", ls=":", lw=0.8, label="izleyici eşikleri 0.5 / 1.5")
ax[4].axhline(0.5, color="k", ls=":", lw=0.8)
ax[4].set_ylim(0.3, 1.7)
ax[5].plot(R["on"]["t"], R["on"]["hca_alpha"], lw=0.4, color=COL["on"], label="HCA u_α, enkodersiz, HCA açık")
if "dtk_on" in R:
    ax[5].plot(R["dtk_on"]["t"], R["dtk_on"]["hca_alpha"], lw=0.4, color=COL["dtk_on"], label="HCA u_α, ÖZD, HCA açık")
ax[5].plot(R["on"]["t"], R["on"]["hca_ctl"] * 6, "k--", lw=1.0, label="hca_ctl × 6")
ax[1].set_ylim(-60, 80)
ax[0].set_ylabel("Hız [rpm]")
ax[1].set_ylabel("θ̂ hatası [°]")
ax[2].set_ylabel("dq akım [A]")
ax[3].set_ylabel("T_em [N·m]")
ax[4].set_ylabel("Aktif akı oranı [-]")
ax[5].set_ylabel("HCA u_α [V]")
ax[5].set_xlabel("Zaman [s]")
ax[5].set_xlim(0, R["on"]["t"][-1])
for a_, loc in zip(ax, ("lower right", "upper right", "upper right", "upper left", "lower right", "upper left")):
    shade(a_)
    finish(a_, loc)
fig.suptitle(f"IPMSM enkodersiz FOC + 6 harmonikli HCA — {SUB}", fontsize=10)
save(fig, "foc_hca_enk_genel.png")

print("kaydedildi: foc_hca_enk_{aci,hiz,fft,cikis,dtk_cikis,tork_hiz,genel}.png, metrics.txt ->", out)
