"""foc_hca.hvr (HCA açık) ve foc_hca_off.hvr (HCA kapalı) çıktılarını karşılaştırır,
MATLAB'daki foc_hca_comparison.m metriklerini hesaplar ve grafikleri çizer:

    python3 plot.py <hca_kapali.csv> <hca_acik.csv> [çıktı_klasörü]

Çıktı klasörü verilmezse PNG'ler bu betiğin yanına (hover_simulations/FOC_HCA/)
yazılır.

foc_hca_faz_akimi.png  : faz-A akımı, kararlı-hal penceresinden iki periyot,
                         HCA kapalı/açık (ham ve 2 kHz alçak geçiren)
foc_hca_fft.png        : faz-A akımı FFT'si, 5. ve 7. harmonik işaretli, THD
foc_hca_dq.png         : i_d, i_q dalgalanması (30 kHz kontrol örnekleri)
foc_hca_tork_hiz.png   : tork ve hız dalgalanması
foc_hca_cikis.png      : HCA çıkışları (u_α, u_β, hca_ctl, 5./7. harmonik
                         genlikleri)
foc_hca_genel.png      : tüm koşu, HCA kapalı/açık üst üste

Metrikler foc_hca_comparison.m ile aynı tanımlıdır: 1 MHz düzgün ızgara
(MATLAB Fs = 1/T_s), kararlı-hal penceresi, FFT genlikleri 2·|Y|/N,
THD = √Σ(h=3,5,7,9,11,13)² / temel; tork ve hız için ortalama, tepe-tepe,
std (RMS dalgalanma) ve bunların ortalamaya oranı.

MATLAB'da kaydedilen faz akımları 2 kHz birinci derece alçak geçiren
süzgeçten (Low-Pass Filter 1) geçer; tork, kontrolcünün dq akımlarından
hesaplanıp 1.5·Current_BW (3.77 kHz) süzgeçten geçer. Hover akımları ham
(15 kHz PWM dalgalanması dahil) olduğundan akım metrikleri hem ham hem 2 kHz
süzgeçli verilir; tork/hız için ham değerler ve 30 kHz kontrol anlarındaki
(PWM tepe/çukur = dalgalanmasız ortalama) örnekler ayrı ayrı verilir.
"""
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Deck parametreleri (model/drive.hvr, foc_hca.hvr)
FE = 100.0                 # temel elektriksel frekans [Hz] (1500 rpm, p = 4)
W_FINAL = 50 * np.pi       # [rad/s]
T_WIN = (0.6, 0.7)         # kararlı-hal penceresi [s] (10 temel periyot)
FS = 1e6                   # MATLAB: Fs = 1/pmsm.T_s
T_CTRL = 1 / 30000         # 30 kHz kontrol saati
HARM = [3, 5, 7, 9, 11, 13]
F_LPF = 2000.0             # MATLAB faz akımı kayıt süzgeci
RPM = 60 / (2 * np.pi)

off_path = sys.argv[1] if len(sys.argv) > 1 else "off/simulation_output.csv"
on_path = sys.argv[2] if len(sys.argv) > 2 else "on/simulation_output.csv"
out = sys.argv[3] if len(sys.argv) > 3 else os.path.dirname(os.path.abspath(__file__))
os.makedirs(out, exist_ok=True)

P = "main.drv."
COLS = {
    "w": "omega", "w_ref": "omega_ref", "wdev": "w_dev", "id": "motor_i_d", "iq": "motor_i_q",
    "id_ref": "id_ref", "iq_ref": "iq_ref", "te": "torque_em", "tl": "t_load",
    "ia": "motor_pmsm.m.i_a", "ib": "motor_pmsm.m.i_b", "ic": "motor_pmsm.m.i_c",
    "ua": "hca_alpha", "ub": "hca_beta", "ctl": "hca_ctl",
    "u5": "u5_mag", "u7": "u7_mag", "e5": "e5_mag", "e7": "e7_mag",
    "calls": "hca_n_calls", "reps": "hca_n_repeats",
}


def load(path):
    d = pd.read_csv(path)
    r = {"t": d["Time"].values}
    for k, c in COLS.items():
        r[k] = d[P + c].values
    return r


def lpf1(x, fc, fs):
    """Birinci derece alçak geçiren (MATLAB 'Low-Pass Filter', ayrık)."""
    a = np.exp(-2 * np.pi * fc / fs)
    y = np.empty_like(x)
    acc = x[0]
    for i, v in enumerate(x):
        acc = a * acc + (1 - a) * v
        y[i] = acc
    return y


def lpf1_fast(x, fc, fs):
    from scipy.signal import lfilter
    a = np.exp(-2 * np.pi * fc / fs)
    zi = np.array([a * x[0]])
    y, _ = lfilter([1 - a], [1, -a], x, zi=zi)
    return y


try:
    import scipy  # noqa: F401
    LPF = lpf1_fast
except ImportError:  # scipy yoksa yavaş ama aynı süzgeç
    LPF = lpf1


def spectrum(x):
    n = len(x)
    y = np.abs(np.fft.rfft(x)) / n
    f = np.arange(len(y)) * FS / n
    return f, 2 * y


def harmonics(f, a):
    def at(h):
        return a[np.argmin(np.abs(f - h * FE))]
    a1 = at(1)
    hs = {h: at(h) for h in HARM}
    thd = 100 * np.sqrt(sum(v * v for v in hs.values())) / a1
    return a1, hs, thd


def ripple(x):
    m = x.mean()
    return {"ort": m, "tt": x.max() - x.min(), "std": x.std(),
            "rf_tt": 100 * (x.max() - x.min()) / m, "rf_std": 100 * x.std() / m}


def analyse(r):
    t = r["t"]
    # 1 MHz düzgün ızgara (pencere + süzgeç ısınması için 20 ms öncesi)
    tg = np.arange(T_WIN[0] - 0.02, T_WIN[1], 1 / FS)
    ia = np.interp(tg, t, r["ia"])
    ia_f = LPF(ia, F_LPF, FS)
    m = tg >= T_WIN[0] - 1e-12
    res = {"tg": tg[m], "ia": ia[m], "ia_f": ia_f[m]}
    for key, x in (("raw", ia[m]), ("lpf", ia_f[m])):
        f, a = spectrum(x)
        a1, hs, thd = harmonics(f, a)
        res[key] = {"f": f, "a": a, "a1": a1, "h": hs, "thd": thd}
    # tork / hız: ham (1 MHz ızgara) ve 30 kHz kontrol anları
    tw = res["tg"]
    tk = np.arange(np.ceil(T_WIN[0] / T_CTRL), np.floor(T_WIN[1] / T_CTRL)) * T_CTRL
    res["tk"] = tk
    for k in ("te", "w", "wdev", "id", "iq"):
        res[k + "_raw"] = np.interp(tw, t, r[k])
        res[k + "_k"] = np.interp(tk, t, r[k])
    res["te_rip_raw"] = ripple(res["te_raw"])
    res["te_rip_k"] = ripple(res["te_k"])
    # hız: ortalama ω'dan, dalgalanma çözünürlüğü yüksek w_dev = ω − ω_final'dan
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
    # torkun 6·fe bileşeni (5./7. harmonik akımların tork imzası), kontrol örnekleri
    n = len(res["te_k"])
    yt = 2 * np.abs(np.fft.rfft(res["te_k"] - res["te_k"].mean())) / n
    ft = np.arange(len(yt)) / (n * T_CTRL)
    res["te6"] = yt[np.argmin(np.abs(ft - 6 * FE))]
    res["te_spec"] = (ft, yt)
    return res


R = {"off": load(off_path), "on": load(on_path)}
A = {k: analyse(v) for k, v in R.items()}

# ── Konsol özeti ─────────────────────────────────────────────────────────────
def red(a, b):
    return 100 * (1 - b / a) if a != 0 else float("nan")


def expected_ticks(t_end):
    """Tikler k·T_CTRL anlarında (double); t_end'i aşmayanların sayısı."""
    k = np.arange(int(t_end / T_CTRL) + 3)
    return int(np.count_nonzero(k * T_CTRL <= t_end))


lines = []
pr = lines.append
pr(f"pencere {T_WIN[0]:.2f}–{T_WIN[1]:.2f} s, fe = {FE:g} Hz, Fs = {FS / 1e6:g} MHz")
for k in ("off", "on"):
    r = R[k]
    pr(f"[{k}] {len(r['t'])} satır, t_son = {r['t'][-1]:.4f} s, HCA_Process çağrısı "
       f"{int(r['calls'][-1])} (tekrar {int(r['reps'][-1])}, tekil {int(r['calls'][-1] - r['reps'][-1])}, "
       f"beklenen {expected_ticks(r['t'][-1])})")
for key, name in (("raw", "ham"), ("lpf", "2 kHz LPF (MATLAB kaydı gibi)")):
    o, n = A["off"][key], A["on"][key]
    pr(f"Faz-A akımı, {name}:")
    pr(f"  temel        kapalı {o['a1']:.4f} A   açık {n['a1']:.4f} A")
    for h in HARM:
        pr(f"  {h:2d}. harmonik kapalı {1e3 * o['h'][h]:8.3f} mA  açık {1e3 * n['h'][h]:8.3f} mA"
           f"  azalma {red(o['h'][h], n['h'][h]):6.1f} %")
    pr(f"  THD(3..13)   kapalı {o['thd']:.3f} %   açık {n['thd']:.3f} %   azalma {red(o['thd'], n['thd']):.1f} %")
for key, name, unit in (("te_rip_raw", "Tork, ham", "N·m"), ("te_rip_k", "Tork, 30 kHz örnek", "N·m"),
                        ("rpm_rip_raw", "Hız, ham", "rpm"), ("rpm_rip_k", "Hız, 30 kHz örnek", "rpm"),
                        ("id_rip_k", "i_d, 30 kHz örnek", "A"), ("iq_rip_k", "i_q, 30 kHz örnek", "A")):
    o, n = A["off"][key], A["on"][key]
    pr(f"{name}: ort {o['ort']:.4f} / {n['ort']:.4f} {unit}; tepe-tepe {o['tt']:.4f} / {n['tt']:.4f} "
       f"(azalma {red(o['tt'], n['tt']):.1f} %); std {o['std']:.5f} / {n['std']:.5f} "
       f"(azalma {red(o['std'], n['std']):.1f} %); RF_tt {o['rf_tt']:.3g} / {n['rf_tt']:.3g} %; "
       f"RF_std {o['rf_std']:.3g} / {n['rf_std']:.3g} %")
pr(f"Tork 6·fe (600 Hz) bileşeni: kapalı {1e3 * A['off']['te6']:.2f} mN·m  açık {1e3 * A['on']['te6']:.2f} mN·m"
   f"  azalma {red(A['off']['te6'], A['on']['te6']):.1f} %")
ron = R["on"]
m = (ron["t"] >= T_WIN[0]) & (ron["t"] <= T_WIN[1])
pr(f"HCA (açık, pencere ort.): 2|U5| = {ron['u5'][m].mean():.3f} V, 2|U7| = {ron['u7'][m].mean():.3f} V, "
   f"|u_α| tepe {np.abs(ron['ua'][m]).max():.3f} V")
print("\n".join(lines))
with open(os.path.join(out, "metrics.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")

# ── Grafikler ────────────────────────────────────────────────────────────────
C_OFF, C_ON = "tab:blue", "tab:red"
L_OFF, L_ON = "HCA kapalı", "HCA açık"
SUB = "310 V, 15 kHz SVPWM, 2 µs ölü zaman, 30 kHz kontrolcü, 1500 rpm, 3 N·m"


def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(out, name), dpi=130)
    plt.close(fig)


# 1) faz-A akımı
z0, z1 = T_WIN[1] - 2 / FE, T_WIN[1]
fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
for k, c, lab in (("off", C_OFF, L_OFF), ("on", C_ON, L_ON)):
    a = A[k]
    mz = (a["tg"] >= z0)
    ax[0].plot(a["tg"][mz] * 1e3, a["ia"][mz], lw=0.4, color=c, alpha=0.8, label=f"{lab}, ham")
    ax[0].plot(a["tg"][mz] * 1e3, a["ia_f"][mz], lw=1.2, color=c, ls="--", label=f"{lab}, 2 kHz LPF")
mz = A["off"]["tg"] >= z0
ax[1].plot(A["off"]["tg"][mz] * 1e3, A["on"]["ia_f"][mz] - A["off"]["ia_f"][mz], lw=1.0, color="k",
           label="i_a(açık) − i_a(kapalı), 2 kHz LPF")
ax[0].set_ylabel("i_a [A]")
ax[1].set_ylabel("fark [A]")
ax[1].set_xlabel("Zaman [ms]")
finish(ax[0]); finish(ax[1])
ax[0].set_title(f"Faz-A akımı, kararlı hal (son iki periyot) — {SUB}", fontsize=10)
save(fig, "foc_hca_faz_akimi.png")

# 2) FFT
fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
for j, (key, name) in enumerate((("raw", "ham"), ("lpf", "2 kHz LPF"))):
    for k, c, lab, off in (("off", C_OFF, L_OFF, -8), ("on", C_ON, L_ON, 8)):
        s = A[k][key]
        idx = np.array([np.argmin(np.abs(s["f"] - h * FE)) for h in range(1, 21)])
        ax[j].bar(s["f"][idx] + off, s["a"][idx], width=14, color=c,
                  label=f"{lab}: THD(3..13) = {s['thd']:.3f} %")
    for h in (5, 7):
        ax[j].axvline(h * FE, color="k", ls="--", lw=0.8)
        ax[j].text(h * FE, 1.2, f"{h}.", ha="center", fontsize=9)
    ax[j].set_yscale("log")
    ax[j].set_ylim(1e-4, 10)
    ax[j].set_xlim(0, 2100)
    ax[j].set_xlabel("Frekans [Hz]")
    ax[j].set_ylabel("Genlik [A]")
    ax[j].set_title(f"Faz-A akımı FFT, {name} (temel = {FE:g} Hz)", fontsize=10)
    finish(ax[j])
save(fig, "foc_hca_fft.png")

# 3) dq akımları (kontrol örnekleri)
fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
for k, c, lab in (("off", C_OFF, L_OFF), ("on", C_ON, L_ON)):
    a = A[k]
    ax[0].plot(a["tk"] * 1e3, a["id_k"], lw=0.8, color=c,
               label=f"{lab}: tepe-tepe {a['id_rip_k']['tt'] * 1e3:.1f} mA, std {a['id_rip_k']['std'] * 1e3:.2f} mA")
    ax[1].plot(a["tk"] * 1e3, a["iq_k"], lw=0.8, color=c,
               label=f"{lab}: tepe-tepe {a['iq_rip_k']['tt'] * 1e3:.1f} mA, std {a['iq_rip_k']['std'] * 1e3:.2f} mA")
ax[0].set_ylabel("i_d [A]")
ax[1].set_ylabel("i_q [A]")
ax[1].set_xlabel("Zaman [ms]")
finish(ax[0]); finish(ax[1])
ax[0].set_title("dq akım dalgalanması, 30 kHz kontrol anlarında örneklenmiş (PWM tepe/çukur)", fontsize=10)
save(fig, "foc_hca_dq.png")

# 4) tork ve hız
fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
for k, c in (("off", C_OFF), ("on", C_ON)):          # ham (PWM dalgalı) arkada
    ax[0].plot(A[k]["tg"] * 1e3, A[k]["te_raw"], lw=0.3, color=c, alpha=0.3)
for k, c, lab in (("off", C_OFF, L_OFF), ("on", C_ON, L_ON)):
    a = A[k]
    ax[0].plot(a["tk"] * 1e3, a["te_k"], lw=1.1, color=c,
               label=f"{lab}: 30 kHz örnek tepe-tepe {a['te_rip_k']['tt'] * 1e3:.1f} mN·m, "
                     f"6·fe bileşeni {a['te6'] * 1e3:.2f} mN·m (soluk: ham)")
    ax[1].plot(a["tg"] * 1e3, a["wdev_raw"] * RPM, lw=0.9, color=c,
               label=f"{lab}: tepe-tepe {a['rpm_rip_raw']['tt']:.4f} rpm, std {a['rpm_rip_raw']['std']:.4f} rpm")
ax[0].set_ylabel("T_em [N·m]")
ax[1].set_ylabel("Hız − 1500 [rpm]")
ax[1].set_xlabel("Zaman [ms]")
finish(ax[0]); finish(ax[1])
ax[0].set_title(f"Tork ve hız dalgalanması, kararlı hal penceresi — {SUB}", fontsize=10)
save(fig, "foc_hca_tork_hiz.png")

# 5) HCA çıkışları
r = R["on"]
fig, ax = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
ax[0].plot(r["t"], r["ua"], lw=0.4, label="u_α (HCA α çıkışı)")
ax[0].plot(r["t"], r["ub"], lw=0.4, label="u_β (HCA β çıkışı)")
ax[0].set_ylabel("HCA gerilimi [V]")
ax[1].plot(r["t"], r["u5"], lw=1.0, label="2|U₅|: 5. harmonik enjeksiyon genliği (α)")
ax[1].plot(r["t"], r["u7"], lw=1.0, label="2|U₇|: 7. harmonik enjeksiyon genliği (α)")
ax[1].plot(r["t"], r["ctl"], "k--", lw=1.0, label="hca_ctl (devreye alma rampası)")
ax[1].set_ylabel("[V] / [-]")
ax[2].plot(R["off"]["t"], R["off"]["e5"] * 1e3, lw=0.8, color=C_OFF, alpha=0.6, label="2|E₅|, HCA kapalı (girişi 0)")
ax[2].plot(r["t"], r["e5"] * 1e3, lw=1.0, label="2|E₅|: i_α'daki 5. harmonik (HCA açık)")
ax[2].plot(r["t"], r["e7"] * 1e3, lw=1.0, label="2|E₇|: i_α'daki 7. harmonik (HCA açık)")
ax[2].set_ylabel("Hata harmoniği [mA]")
ax[2].set_xlabel("Zaman [s]")
ax[2].set_xlim(0, r["t"][-1])
for a_ in ax:
    a_.axvspan(*T_WIN, color="0.85", zorder=0)
    finish(a_)
ax[0].set_title("HCA çıkışları (gri bant: metrik penceresi)", fontsize=10)
save(fig, "foc_hca_cikis.png")

# 6) genel
fig, ax = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
for k, c, lab in (("off", C_OFF, L_OFF), ("on", C_ON, L_ON)):
    r = R[k]
    ax[0].plot(r["t"], r["w"] * RPM, lw=0.8, color=c, label=lab)
    ax[1].plot(r["t"], r["iq"], lw=0.3, color=c, label=f"i_q, {lab}")
    ax[1].plot(r["t"], r["id"], lw=0.3, color=c, alpha=0.6, label=f"i_d, {lab}")
    ax[2].plot(r["t"], r["te"], lw=0.3, color=c, label=lab)
    ax[3].plot(r["t"], r["ua"], lw=0.4, color=c, label=f"u_α, {lab}")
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
fig.suptitle(f"IPMSM FOC + HCA (ölü zaman kompanzasyonu) — {SUB}", fontsize=11)
save(fig, "foc_hca_genel.png")

print("kaydedildi: foc_hca_faz_akimi.png, foc_hca_fft.png, foc_hca_dq.png, foc_hca_tork_hiz.png, "
      "foc_hca_cikis.png, foc_hca_genel.png, metrics.txt ->", out)
