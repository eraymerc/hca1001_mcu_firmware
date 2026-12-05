"""FOC_HCA_varyant2: HCA kapalı / yalnız 5.–7. harmonik HCA (FOC_HCA) / 6 harmonikli HCA
(5, 7, 11, 13, 17, 19; bu varyant) karşılaştırması, metrikler ve grafikler:

    python3 plot.py <hca_kapali.csv> <foc_hca_5_7.csv> <hca_6harmonik.csv> [çıktı_klasörü]

  hca_kapali.csv    foc_hca_v2_off.hvr çıktısı (FOC_HCA/foc_hca_off.hvr ile bit düzeyinde aynı)
  foc_hca_5_7.csv   FOC_HCA/foc_hca.hvr çıktısı (karşılaştırma sütunu)
  hca_6harmonik.csv foc_hca_v2.hvr çıktısı

Çıktı klasörü verilmezse PNG'ler ve metrics.txt bu betiğin yanına yazılır.

foc_hca_v2_fft.png        faz-A akımı FFT'si (2.5 kHz'e kadar), 5/7/11/13/17/19 işaretli
foc_hca_v2_cikis.png      HCA çıkışları: u_α/u_β, harmonik başına 2|U_k| (ölü zaman
                          teorisiyle), 2|E_k| (log, yakınsama), hca_ctl
foc_hca_v2_tork_hiz.png   tork ve hız dalgalanması
foc_hca_v2_faz_akimi.png  faz-A akımı, son iki periyot
foc_hca_v2_dq.png         i_d, i_q dalgalanması (30 kHz kontrol örnekleri)
foc_hca_v2_genel.png      tüm koşu, üç durum üst üste

Metrik tanımları FOC_HCA/plot.py ile aynıdır (1 MHz ızgara, 0.6–0.7 s, 2·|Y|/N,
THD(3..13) = √Σ(h=3,5,7,9,11,13)² / temel). Ek olarak:
  THD(2..40)  = √Σ_{h=2..40} A_h² / A_1   (çift harmonikler dahil)
  THD(≤2 kHz) = √Σ_{h=2..20} A_h² / A_1
  tork 6·fe, 12·fe, 18·fe bileşenleri: 30 kHz kontrol anlarındaki tork örneklerinin FFT'si
  τ_k: ln(2|E_k|) doğrusal uydurması, 0.37–0.50 s (rampa 0.35 s'de biter)
  veriden etkin tesis X_k = (I_k(açık) − I_k(kapalı))/U_k(açık): tik anındaki i_a ve tutulan u_α
  dizilerinin k·fe fazörleri (kapalı: I = X·d, açık: I = X·(d + U)); model açısı ile karşılaştırma
  için tanı amaçlı
  Ki·E kırpma: hca_lib.h, artış |Ki·E·Ts| < 2^-9 → |Ki·E| < 58.6 (Ts = 33.3 µs),
  bileşen başına; burada |Ki|·|E| (bileşenlerin üst sınırı) raporlanır.
"""
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True        # gains.py içe aktarılırken __pycache__ yazma
import gains  # noqa: E402  (kazanç tablosu ve tesis modeli)

FE = 100.0
T_WIN = (0.6, 0.7)
FS = 1e6
T_CTRL = 1 / 30000
HARM = [3, 5, 7, 9, 11, 13]               # FOC_HCA THD tanımı
HARM_X = [3, 5, 7, 9, 11, 13, 17, 19, 23, 25]
ORD = [5, 7, 11, 13, 17, 19]
F_LPF = 2000.0
RPM = 60 / (2 * np.pi)
DV = 310 * 2e-6 * 15e3                    # 9.3 V
TAU_FIT = (0.37, 0.50)
INC_LIM = 2.0 ** -9 / T_CTRL              # 58.6

off_path = sys.argv[1] if len(sys.argv) > 1 else "off/simulation_output.csv"
o57_path = sys.argv[2] if len(sys.argv) > 2 else "on57/simulation_output.csv"
on_path = sys.argv[3] if len(sys.argv) > 3 else "on/simulation_output.csv"
out = sys.argv[4] if len(sys.argv) > 4 else HERE
os.makedirs(out, exist_ok=True)

P = "main.drv."
COLS = {
    "w": "omega", "w_ref": "omega_ref", "wdev": "w_dev", "id": "motor_i_d", "iq": "motor_i_q",
    "te": "torque_em", "tl": "t_load", "ia": "motor_pmsm.m.i_a",
    "ua": "hca_alpha", "ub": "hca_beta", "ctl": "hca_ctl",
    "calls": "hca_n_calls", "reps": "hca_n_repeats",
}
for k in ORD:
    COLS[f"u{k}"] = f"u{k}_mag"
    COLS[f"e{k}"] = f"e{k}_mag"


def load(path):
    head = pd.read_csv(path, nrows=0).columns
    use = ["Time"] + [P + c for c in COLS.values() if P + c in head]
    d = pd.read_csv(path, usecols=use)
    r = {"t": d["Time"].values}
    for k, c in COLS.items():
        if P + c in d.columns:
            r[k] = d[P + c].values
    return r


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
    allh[3] = at(3)
    thd = 100 * np.sqrt(sum(allh[h] ** 2 for h in HARM)) / a1
    thd40 = 100 * np.sqrt(sum(allh[h] ** 2 for h in range(2, 41))) / a1
    thd2k = 100 * np.sqrt(sum(allh[h] ** 2 for h in range(2, 21))) / a1
    return {"a1": a1, "h": allh, "thd": thd, "thd40": thd40, "thd2k": thd2k}


def ripple(x):
    m = x.mean()
    return {"ort": m, "tt": x.max() - x.min(), "std": x.std(),
            "rf_tt": 100 * (x.max() - x.min()) / m, "rf_std": 100 * x.std() / m}


def analyse(r):
    t = r["t"]
    tg = np.arange(T_WIN[0] - 0.02, T_WIN[1], 1 / FS)
    ia = np.interp(tg, t, r["ia"])
    ia_f = lpf1(ia, F_LPF, FS)
    m = tg >= T_WIN[0] - 1e-12
    res = {"tg": tg[m], "ia": ia[m], "ia_f": ia_f[m]}
    for key, x in (("raw", ia[m]), ("lpf", ia_f[m])):
        f, a = spectrum(x)
        res[key] = {"f": f, "a": a, **harmonics(f, a)}
    tw = res["tg"]
    tk = np.arange(np.ceil(T_WIN[0] / T_CTRL), np.floor(T_WIN[1] / T_CTRL)) * T_CTRL
    res["tk"] = tk
    for k in ("te", "w", "wdev", "id", "iq"):
        res[k + "_raw"] = np.interp(tw, t, r[k])
        res[k + "_k"] = np.interp(tk, t, r[k])
    res["te_rip_raw"] = ripple(res["te_raw"])
    res["te_rip_k"] = ripple(res["te_k"])
    res["rpm_rip_raw"] = ripple(res["w_raw"] * RPM)
    res["rpm_rip_k"] = ripple(res["w_k"] * RPM)
    for k_ in ("raw", "k"):
        dv = res["wdev_" + k_] * RPM
        mean_rpm = res["w_" + k_].mean() * RPM
        res["rpm_rip_" + k_].update({"tt": dv.max() - dv.min(), "std": dv.std(),
                                     "rf_tt": 100 * (dv.max() - dv.min()) / mean_rpm,
                                     "rf_std": 100 * dv.std() / mean_rpm})
    res["id_rip_k"] = ripple(res["id_k"])
    res["iq_rip_k"] = ripple(res["iq_k"])
    n = len(res["te_k"])
    yt = 2 * np.abs(np.fft.rfft(res["te_k"] - res["te_k"].mean())) / n
    ft = np.arange(len(yt)) / (n * T_CTRL)
    res["te_h"] = {m_: yt[np.argmin(np.abs(ft - m_ * FE))] for m_ in (6, 12, 18)}
    res["te_spec"] = (ft, yt)
    # faz-A akımı tam 30 kHz kontrol anlarında (HCA'nın gördüğü örnekler), tam 3000 örnek
    ts = np.arange(round(T_WIN[0] / T_CTRL), round(T_WIN[1] / T_CTRL)) * T_CTRL
    xs = np.interp(ts, t, r["ia"])
    ys = 2 * np.abs(np.fft.rfft(xs)) / len(xs)
    fs_ = np.arange(len(ys)) / (len(xs) * T_CTRL)
    res["ia_s"] = {h: ys[np.argmin(np.abs(fs_ - h * FE))] for h in ORD}
    # karmaşık fazörler, aynı zaman orijini (t = 0; pencere tam 60 periyot sonra başlar):
    # i_a tik anında, u_α tutma aralığının ortasında (tik + T/2: o tikte hesaplanan değer)
    ph = {h: np.exp(-2j * np.pi * h * FE * ts) for h in ORD}
    res["ia_ph"] = {h: 2 * np.mean(xs * ph[h]) for h in ORD}
    us = np.interp(ts + T_CTRL / 2, t, r["ua"])
    res["ua_ph"] = {h: 2 * np.mean(us * ph[h]) for h in ORD}
    return res


def hca_stats(r):
    """Pencere ortalaması 2|U_k|, τ uydurması, yakınsama, kırpma, çıkış tepe değerleri."""
    t = r["t"]
    win = (t >= T_WIN[0]) & (t <= T_WIN[1])
    s = {"u": {}, "e": {}, "tau": {}, "r2": {}, "e60": {}, "e70": {}, "kie": {}}
    gk = {row["k"]: row for row in gains.design(gains.I_OFF)}
    ramp = (t >= 0.30) & (t <= 0.37)
    fit = (t >= TAU_FIT[0]) & (t <= TAU_FIT[1])
    for k in ORD:
        if f"u{k}" not in r:
            continue
        s["u"][k] = r[f"u{k}"][win].mean()
        s["e"][k] = r[f"e{k}"][win].mean()
        e = r[f"e{k}"]
        x, y = t[fit], np.log(np.maximum(e[fit], 1e-12))
        A = np.vstack([x, np.ones_like(x)]).T
        coef, *_ = np.linalg.lstsq(A, y, rcond=None)
        yhat = A @ coef
        s["tau"][k] = -1 / coef[0]
        s["r2"][k] = 1 - np.sum((y - yhat) ** 2) / np.sum((y - y.mean()) ** 2)
        s["e60"][k] = np.interp(0.60, t, e)
        s["e70"][k] = e[-1]
        s["kie"][k] = gk[k]["ki"] * e[ramp].max() / 2      # |Ki|·|E|, E = (2|E|)/2
    s["ua_max"] = np.abs(r["ua"]).max()
    s["ub_max"] = np.abs(r["ub"]).max()
    s["ua_win"] = np.abs(r["ua"][win]).max()
    s["ub_win"] = np.abs(r["ub"][win]).max()
    s["n_sat"] = int(np.count_nonzero(np.maximum(np.abs(r["ua"]), np.abs(r["ub"])) >= 8.0 - 1e-6))
    return s


NAMES = ("off", "o57", "on")
R = {"off": load(off_path), "o57": load(o57_path), "on": load(on_path)}
A = {k: analyse(v) for k, v in R.items()}
H = {k: hca_stats(R[k]) for k in ("o57", "on")}


def red(a, b):
    return 100 * (1 - b / a) if a != 0 else float("nan")


def expected_ticks(t_end):
    k = np.arange(int(t_end / T_CTRL) + 3)
    return int(np.count_nonzero(k * T_CTRL <= t_end))


lines = []
pr = lines.append
gk_ = {row["k"]: row for row in gains.design(gains.I_OFF)}
LBL = {"off": "kapalı", "o57": "5/7 (FOC_HCA)", "on": "6 harmonik"}
pr(f"pencere {T_WIN[0]:.2f}–{T_WIN[1]:.2f} s, fe = {FE:g} Hz, Fs = {FS / 1e6:g} MHz")
pr("sütunlar: HCA kapalı | yalnız 5./7. HCA (FOC_HCA) | 6 harmonik HCA (5,7,11,13,17,19; bu varyant)"
   " — azalma: kapalıya göre")
for k in NAMES:
    r = R[k]
    pr(f"[{k}] {len(r['t'])} satır, t_son = {r['t'][-1]:.4f} s, HCA_Process çağrısı "
       f"{int(r['calls'][-1])} (tekrar {int(r['reps'][-1])}, tekil {int(r['calls'][-1] - r['reps'][-1])}, "
       f"beklenen {expected_ticks(r['t'][-1])})")
for key, name in (("raw", "ham"), ("lpf", "2 kHz LPF (MATLAB kaydı gibi)")):
    o, a, n = (A[k][key] for k in NAMES)
    pr(f"Faz-A akımı, {name}:            kapalı      5/7 (FOC_HCA)   6 harmonik   azalma 5/7  azalma 6h")
    pr(f"  temel                      {o['a1']:8.4f} A  {a['a1']:8.4f} A    {n['a1']:8.4f} A")
    for h in HARM_X:
        pr(f"  {h:2d}. harmonik              {1e3 * o['h'][h]:8.3f} mA {1e3 * a['h'][h]:8.3f} mA"
           f"   {1e3 * n['h'][h]:8.3f} mA  {red(o['h'][h], a['h'][h]):7.1f} %   {red(o['h'][h], n['h'][h]):7.1f} %")
    for tk, tn in (("thd", "THD(3..13)  "), ("thd40", "THD(2..40)  "), ("thd2k", "THD(≤2 kHz) ")):
        pr(f"  {tn}               {o[tk]:8.3f} %  {a[tk]:8.3f} %     {n[tk]:8.3f} %   "
           f"{red(o[tk], a[tk]):7.1f} %   {red(o[tk], n[tk]):7.1f} %")
o, a, n = (A[k]["ia_s"] for k in NAMES)
pr("Faz-A akımı, 30 kHz kontrol anlarında örnek (HCA'nın gördüğü), 3000 örnek:")
for h in ORD:
    pr(f"  {h:2d}. harmonik              {1e3 * o[h]:8.3f} mA {1e3 * a[h]:8.3f} mA   {1e3 * n[h]:8.3f} mA"
       f"  {red(o[h], a[h]):7.1f} %   {red(o[h], n[h]):7.1f} %")
for key, name, unit in (("te_rip_raw", "Tork, ham", "N·m"), ("te_rip_k", "Tork, 30 kHz örnek", "N·m"),
                        ("rpm_rip_raw", "Hız, ham", "rpm"), ("rpm_rip_k", "Hız, 30 kHz örnek", "rpm"),
                        ("id_rip_k", "i_d, 30 kHz örnek", "A"), ("iq_rip_k", "i_q, 30 kHz örnek", "A")):
    o, a, n = (A[k][key] for k in NAMES)
    pr(f"{name} (kapalı / 5/7 / 6h): ort {o['ort']:.4f} / {a['ort']:.4f} / {n['ort']:.4f} {unit}; "
       f"tepe-tepe {o['tt']:.4f} / {a['tt']:.4f} / {n['tt']:.4f} (azalma {red(o['tt'], a['tt']):.1f} / "
       f"{red(o['tt'], n['tt']):.1f} %); std {o['std']:.5f} / {a['std']:.5f} / {n['std']:.5f} "
       f"(azalma {red(o['std'], a['std']):.1f} / {red(o['std'], n['std']):.1f} %); "
       f"RF_tt {o['rf_tt']:.3g} / {a['rf_tt']:.3g} / {n['rf_tt']:.3g} %; "
       f"RF_std {o['rf_std']:.3g} / {a['rf_std']:.3g} / {n['rf_std']:.3g} %")
for m_ in (6, 12, 18):
    o, a, n = (A[k]["te_h"][m_] for k in NAMES)
    pr(f"Tork {m_:2d}·fe ({m_ * FE:4.0f} Hz) bileşeni (30 kHz örnek): kapalı {1e3 * o:6.3f}  5/7 {1e3 * a:6.3f}  "
       f"6h {1e3 * n:6.3f} mN·m   azalma {red(o, a):6.1f} / {red(o, n):6.1f} %")
pr("HCA enjeksiyonu (α, pencere ort.) ve ölü zaman teorisi (4/π)·9.3 V/k:")
pr("   k   teori [V]   2|U_k| 5/7 [V]   2|U_k| 6h [V]   6h/teori   2|E_k| 6h pencere [mA]")
for k in ORD:
    th = 4 / np.pi * DV / k
    u57 = H["o57"]["u"].get(k)
    s57 = f"{u57:10.3f}" if u57 is not None else "         —"
    pr(f"  {k:2d}   {th:8.3f}     {s57}       {H['on']['u'][k]:10.3f}     {H['on']['u'][k] / th:7.3f}"
       f"     {1e3 * H['on']['e'][k]:8.4f}")
pr("Veriden etkin tesis (tanı): X_k = (I_k(açık) − I_k(kapalı)) / U_k(açık); I: tik anında i_a fazörü,"
   " U: u_α fazörü (tutulan değer); HCA'nın gördüğü örnek→örnek tesis. Sağda aynı formül 5/7 (FOC_HCA) koşusuyla:")
pr("   k   |X| veri   ∠X veri   |X| model  ∠X model   kullanılan Ki açısı   faz hatası: model / veri  (±90° sınırı)"
   "   | 5/7 koşusu: |X|  ∠X")


def x_data(run, k):
    return (A[run]["ia_ph"][k] - A["off"]["ia_ph"][k]) / A[run]["ua_ph"][k]


for k in ORD:
    xd = x_data("on", k)
    xm = gains.plant_model(k)
    used = gk_[k]["ang"]
    em = used + np.degrees(np.angle(xm))
    ed = used + np.degrees(np.angle(xd))
    s57 = ""
    if k in (5, 7):
        x57 = x_data("o57", k)
        s57 = f"   | {abs(x57):.5f} {np.degrees(np.angle(x57)):7.2f}"
    pr(f"  {k:2d}   {abs(xd):.5f}   {np.degrees(np.angle(xd)):7.2f}   {abs(xm):.5f}   {np.degrees(np.angle(xm)):7.2f}"
       f"        {used:6.2f}°            {em:+7.2f}° / {ed:+7.2f}°{s57}")
pr(f"Yakınsama τ_k: ln(2|E_k|) uydurması {TAU_FIT[0]:.2f}–{TAU_FIT[1]:.2f} s; öngörü = 1/(|Ki||X|cos(faz hatası)),"
   " Kp yolu hariç, X = model ya da veri:")
pr("   k   τ 5/7 [ms]  τ 6h [ms]  R² 6h   öngörü model/veri [ms]  2|E_k| 0.60 s → 0.70 s [mA] (6h)"
   "  max|Ki||E| rampa (6h)  >58.6?")
gk = {row["k"]: row for row in gains.design(gains.I_OFF)}
for k in ORD:
    t57 = H["o57"]["tau"].get(k)
    s57 = f"{1e3 * t57:8.1f}" if t57 is not None else "       —"
    kie = H["on"]["kie"][k]
    xd = x_data("on", k)
    ki_c = gk[k]["ki"] * np.exp(1j * np.radians(gk[k]["ang"]))
    tau_d = 1 / np.real(ki_c * xd)
    pr(f"  {k:2d}   {s57}   {1e3 * H['on']['tau'][k]:8.1f}  {H['on']['r2'][k]:6.3f}   {1e3 * gk[k]['tau_pred']:8.1f} / {1e3 * tau_d:5.1f}"
       f"      {1e3 * H['on']['e60'][k]:7.4f} → {1e3 * H['on']['e70'][k]:7.4f}"
       f"              {kie:7.1f}               {'evet' if kie > INC_LIM else 'hayır'}")
for k, name in (("o57", "5/7 (FOC_HCA)"), ("on", "6 harmonik")):
    s = H[k]
    pr(f"HCA toplam çıkış tepe, {name}: tüm koşu |u_α| {s['ua_max']:.3f} V, |u_β| {s['ub_max']:.3f} V; "
       f"pencere |u_α| {s['ua_win']:.3f} V, |u_β| {s['ub_win']:.3f} V; sınır ±8 V, sınırdaki örnek {s['n_sat']}")
print("\n".join(lines))
with open(os.path.join(out, "metrics.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")

# ── Grafikler ────────────────────────────────────────────────────────────────
COL = {"off": "tab:blue", "o57": "tab:orange", "on": "tab:red"}
LAB = {"off": "HCA kapalı", "o57": "HCA 5./7. (FOC_HCA)", "on": "HCA 5/7/11/13/17/19 (varyant 2)"}
KCOL = dict(zip(ORD, ("tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple", "tab:brown")))
SUB = "310 V, 15 kHz SVPWM, 2 µs ölü zaman, 30 kHz kontrolcü, 1500 rpm, 3 N·m"


def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(out, name), dpi=130)
    plt.close(fig)


# 1) FFT
fig, ax = plt.subplots(2, 1, figsize=(13, 9))
for k, off in (("off", -15), ("o57", 0), ("on", 15)):
    s = A[k]["raw"]
    idx = np.array([np.argmin(np.abs(s["f"] - h * FE)) for h in range(1, 26)])
    ax[0].bar(s["f"][idx] + off, s["a"][idx], width=14, color=COL[k],
              label=f"{LAB[k]}: THD(2..40) = {s['thd40']:.3f} %, THD(≤2 kHz) = {s['thd2k']:.3f} %")
for h in ORD:
    ax[0].axvline(h * FE, color="k", ls="--", lw=0.7)
    ax[0].text(h * FE + 12, 2e-6, f"{h}.", ha="left", fontsize=9)
ax[0].set_yscale("log")
ax[0].set_ylim(1e-6, 10)
ax[0].set_xlim(0, 2550)
ax[0].set_xlabel("Frekans [Hz]")
ax[0].set_ylabel("Genlik [A]")
ax[0].set_title(f"Faz-A akımı FFT, ham, 0.6–0.7 s (temel = {FE:g} Hz) — {SUB}", fontsize=10)
finish(ax[0])
xb = np.arange(len(ORD))
for j, k in enumerate(NAMES):
    v = [1e3 * A[k]["raw"]["h"][h] for h in ORD]
    bars = ax[1].bar(xb + (j - 1) * 0.27, v, width=0.26, color=COL[k], label=LAB[k])
    for b_, vv in zip(bars, v):
        ax[1].text(b_.get_x() + b_.get_width() / 2, vv * 1.15, f"{vv:.3g}", ha="center", fontsize=7)
ax[1].set_yscale("log")
ax[1].set_ylim(1e-4, 60)
ax[1].set_xticks(xb)
ax[1].set_xticklabels([f"{h}. ({h * FE:.0f} Hz)" for h in ORD])
ax[1].set_ylabel("Genlik [mA]")
ax[1].set_title("Hedef harmonikler, faz-A akımı (ham)", fontsize=10)
finish(ax[1])
save(fig, "foc_hca_v2_fft.png")

# 2) HCA çıkışları
r = R["on"]
fig, ax = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
ax[0].plot(r["t"], r["ua"], lw=0.4, label="u_α (HCA α toplam çıkışı)")
ax[0].plot(r["t"], r["ub"], lw=0.4, label="u_β (HCA β toplam çıkışı)")
ax[0].axhline(8, color="k", ls=":", lw=0.8)
ax[0].axhline(-8, color="k", ls=":", lw=0.8, label="±8 V sınırı")
ax[0].set_ylabel("HCA gerilimi [V]")
ax[0].set_ylim(-9, 9)
for k in ORD:
    th = 4 / np.pi * DV / k
    ax[1].plot(r["t"], r[f"u{k}"], lw=1.0, color=KCOL[k], label=f"2|U$_{{{k}}}$| (teori {th:.2f} V)")
    ax[1].axhline(th, color=KCOL[k], ls=":", lw=0.8)
ax[1].plot(r["t"], r["ctl"], "k--", lw=1.0, label="hca_ctl")
ax[1].set_ylabel("Enjeksiyon genliği [V] / [-]")
for k in ORD:
    ax[2].semilogy(r["t"], np.maximum(r[f"e{k}"], 1e-7) * 1e3, lw=1.0, color=KCOL[k],
                   label=f"2|E$_{{{k}}}$|, τ = {1e3 * H['on']['tau'][k]:.0f} ms")
ax[2].axvspan(*TAU_FIT, color="0.7", alpha=0.3, zorder=0, label="τ uydurma aralığı")
ax[2].set_ylim(1e-4, 50)
ax[2].set_ylabel("Hata harmoniği 2|E_k| [mA]")
ro = R["o57"]
for k in (5, 7):
    ax[3].semilogy(ro["t"], np.maximum(ro[f"e{k}"], 1e-7) * 1e3, lw=1.0, color=KCOL[k], ls="--",
                   label=f"2|E$_{{{k}}}$|, 5/7 (FOC_HCA)")
    ax[3].semilogy(r["t"], np.maximum(r[f"e{k}"], 1e-7) * 1e3, lw=1.0, color=KCOL[k],
                   label=f"2|E$_{{{k}}}$|, 6 harmonik")
ax[3].set_ylim(1e-4, 50)
ax[3].set_ylabel("2|E_k| [mA]")
ax[3].set_xlabel("Zaman [s]")
ax[3].set_xlim(0.25, r["t"][-1])
for a_ in ax:
    a_.axvspan(*T_WIN, color="0.85", zorder=0)
for a_, loc in zip(ax, ("upper right", "center right", "upper right", "upper right")):
    finish(a_, loc)
ax[0].set_title("HCA çıkışları, varyant 2 (gri bant: metrik penceresi; noktalı: ölü zaman teorisi (4/π)·9.3 V/k)",
                fontsize=10)
save(fig, "foc_hca_v2_cikis.png")

# 3) tork ve hız
fig, ax = plt.subplots(3, 1, figsize=(11, 10))
for k in NAMES:
    a = A[k]
    ax[0].plot(a["tk"] * 1e3, a["te_k"], lw=1.0, color=COL[k],
               label=f"{LAB[k]}: tepe-tepe {a['te_rip_k']['tt'] * 1e3:.1f} mN·m, std {a['te_rip_k']['std'] * 1e3:.2f}")
    ax[1].plot(a["tg"] * 1e3, a["wdev_raw"] * RPM, lw=0.9, color=COL[k],
               label=f"{LAB[k]}: tepe-tepe {a['rpm_rip_raw']['tt']:.4f} rpm, std {a['rpm_rip_raw']['std']:.5f}")
    ft, yt = a["te_spec"]
    mm = ft <= 2500
    ax[2].semilogy(ft[mm], np.maximum(yt[mm], 1e-7) * 1e3, lw=0.0, marker="o", ms=3, color=COL[k],
                   label=f"{LAB[k]}: 6/12/18·fe = {1e3 * a['te_h'][6]:.2f} / {1e3 * a['te_h'][12]:.2f} / "
                         f"{1e3 * a['te_h'][18]:.2f} mN·m")
for m_ in (6, 12, 18):
    ax[2].axvline(m_ * FE, color="k", ls="--", lw=0.7)
    ax[2].text(m_ * FE + 10, 2e-4, f"{m_}·fe", ha="left", fontsize=8)
ax[0].set_ylabel("T_em, 30 kHz örnek [N·m]")
ax[0].set_xlabel("Zaman [ms]")
ax[1].set_ylabel("Hız − 1500 [rpm]")
ax[1].set_xlabel("Zaman [ms]")
ax[2].set_ylabel("Tork genliği [mN·m]")
ax[2].set_xlabel("Frekans [Hz]")
ax[2].set_ylim(1e-4, 50)
for a_ in ax:
    finish(a_)
ax[0].set_title(f"Tork ve hız dalgalanması, kararlı hal penceresi — {SUB}", fontsize=10)
save(fig, "foc_hca_v2_tork_hiz.png")

# 4) faz-A akımı
z0 = T_WIN[1] - 2 / FE
fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
mz = A["off"]["tg"] >= z0
for k in NAMES:
    a = A[k]
    ax[0].plot(a["tg"][mz] * 1e3, a["ia_f"][mz], lw=1.0, color=COL[k], label=f"{LAB[k]}, 2 kHz LPF")
for k in ("o57", "on"):
    ax[1].plot(A[k]["tg"][mz] * 1e3, A[k]["ia_f"][mz] - A["off"]["ia_f"][mz], lw=1.0, color=COL[k],
               label=f"i_a({LAB[k]}) − i_a(kapalı), 2 kHz LPF")
ax[0].set_ylabel("i_a [A]")
ax[1].set_ylabel("fark [A]")
ax[1].set_xlabel("Zaman [ms]")
finish(ax[0]); finish(ax[1])
ax[0].set_title(f"Faz-A akımı, kararlı hal (son iki periyot) — {SUB}", fontsize=10)
save(fig, "foc_hca_v2_faz_akimi.png")

# 5) dq
fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
for k in NAMES:
    a = A[k]
    ax[0].plot(a["tk"] * 1e3, a["id_k"], lw=0.8, color=COL[k],
               label=f"{LAB[k]}: tepe-tepe {a['id_rip_k']['tt'] * 1e3:.1f} mA, std {a['id_rip_k']['std'] * 1e3:.2f} mA")
    ax[1].plot(a["tk"] * 1e3, a["iq_k"], lw=0.8, color=COL[k],
               label=f"{LAB[k]}: tepe-tepe {a['iq_rip_k']['tt'] * 1e3:.1f} mA, std {a['iq_rip_k']['std'] * 1e3:.2f} mA")
ax[0].set_ylabel("i_d [A]")
ax[1].set_ylabel("i_q [A]")
ax[1].set_xlabel("Zaman [ms]")
finish(ax[0]); finish(ax[1])
ax[0].set_title("dq akım dalgalanması, 30 kHz kontrol anlarında örneklenmiş (PWM tepe/çukur)", fontsize=10)
save(fig, "foc_hca_v2_dq.png")

# 6) genel
fig, ax = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
for k in NAMES:
    r = R[k]
    ax[0].plot(r["t"], r["w"] * RPM, lw=0.8, color=COL[k], label=LAB[k])
    ax[1].plot(r["t"], r["iq"], lw=0.3, color=COL[k], label=f"i_q, {LAB[k]}")
    ax[1].plot(r["t"], r["id"], lw=0.3, color=COL[k], alpha=0.6)
    ax[2].plot(r["t"], r["te"], lw=0.3, color=COL[k], label=LAB[k])
    if k != "off":
        ax[3].plot(r["t"], r["ua"], lw=0.4, color=COL[k], label=f"u_α, {LAB[k]}")
ax[0].plot(R["on"]["t"], R["on"]["w_ref"] * RPM, "k--", lw=1.0, label="ω_ref")
ax[2].plot(R["on"]["t"], R["on"]["tl"], "k--", lw=1.0, label="T_yük")
ax3b = ax[3].twinx()
ax3b.plot(R["on"]["t"], R["on"]["ctl"], "k--", lw=1.0)
ax3b.set_ylabel("hca_ctl [-]")
ax[0].set_ylabel("Hız [rpm]")
ax[1].set_ylabel("dq akım [A]")
ax[2].set_ylabel("T_em [N·m]")
ax[3].set_ylabel("HCA u_α [V]")
ax[3].set_xlabel("Zaman [s]")
ax[3].set_xlim(0, R["on"]["t"][-1])
for a_, loc in zip(ax, ("lower right", "upper right", "upper right", "upper left")):
    a_.axvspan(*T_WIN, color="0.9", zorder=0)
    finish(a_, loc)
fig.suptitle(f"IPMSM FOC + 6 harmonikli HCA (varyant 2) — {SUB}", fontsize=11)
save(fig, "foc_hca_v2_genel.png")

print("kaydedildi: foc_hca_v2_fft.png, foc_hca_v2_cikis.png, foc_hca_v2_tork_hiz.png, foc_hca_v2_faz_akimi.png, "
      "foc_hca_v2_dq.png, foc_hca_v2_genel.png, metrics.txt ->", out)
