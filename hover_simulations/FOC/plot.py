"""foc.hvr çıktısını çizer ve özet sayıları basar:
    python3 plot.py [simulation_output.csv] [çıktı_klasörü]

Çıktı klasörü verilmezse PNG'ler bu betiğin yanına (hover_simulations/FOC/)
yazılır.

foc_hiz.png        : ω ve ω_ref (rad/s, sağ eksende rpm)
foc_dq_akim.png    : i_d ve i_q (MTPA: tork istendikçe i_d negatife iner)
foc_tork.png       : elektromanyetik tork ve yük torku (200–250 ms yükseltilmiş
                     kosinüs ile yumuşak geçiş)
foc_bara_akimi.png : DC bara akımı −I(vbus), ham (15 kHz kıyılmış) ve
                     kayan ortalama
foc_genel.png      : dördü alt alta, ortak zaman ekseni

Çözücü değişken adımlı (.zcd her PWM kenarına adım bitirir), bu yüzden
ortalamalar satır ortalaması değil, zamana göre ağırlıklı (trapez) alınır.
"""
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Deck'teki parametreler (foc.hvr)
RS, LD, LQ, PSI, P = 3.1, 15.7e-3, 19.7e-3, 99e-3, 4
B_VISC = 50e-6
VDC = 310.0
W_FINAL, T_RAMP = 314.0, 0.1
T_LOAD, T_START, T_RISE = 3.0, 0.2, 0.05
F_SW = 15e3
AVG_WIN = 1e-3            # bara akımı kayan ortalama penceresi [s] (15 PWM periyodu)

path = sys.argv[1] if len(sys.argv) > 1 else "simulation_output.csv"
out = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
os.makedirs(out, exist_ok=True)

d = pd.read_csv(path)
t = d["Time"].values
w = d["main.omega"].values
w_ref = d["main.omega_ref"].values
i_d = d["main.motor_i_d"].values
i_q = d["main.motor_i_q"].values
te = d["main.torque_em"].values
i_bus = -d["I(main.vbus)"].values          # baranın verdiği akım
# Yük torku: deck main.t_load'u kaydediyorsa simülasyondaki değer, yoksa aynı
# formül (LoadRamp: 0.5·(1 − cos(π·x)), x = (t − t_start)/t_rise).
if "main.t_load" in d:
    t_load = d["main.t_load"].values
else:
    x = np.clip((t - T_START) / T_RISE, 0.0, 1.0)
    t_load = np.where(t >= T_START, T_LOAD * 0.5 * (1 - np.cos(np.pi * x)), 0.0)

# Kümülatif integral: her pencere ortalaması iki fark ile çıkar.
def cumint(y):
    return np.concatenate(([0.0], np.cumsum(0.5 * (y[1:] + y[:-1]) * np.diff(t))))

def tmean(y, t0, t1, c=None):
    c = cumint(y) if c is None else c
    return (np.interp(t1, t, c) - np.interp(t0, t, c)) / (t1 - t0)

# Bara akımı: düzgün ızgarada kayan ortalama (kümülatif integralin farkı).
c_bus = cumint(i_bus)
tg = np.arange(AVG_WIN / 2, t[-1] - AVG_WIN / 2, 10e-6)
i_bus_avg = (np.interp(tg + AVG_WIN / 2, t, c_bus)
             - np.interp(tg - AVG_WIN / 2, t, c_bus)) / AVG_WIN


def mtpa_id(iq):
    k = PSI / (2 * (LQ - LD))
    return k - np.sqrt(k * k + iq * iq)


# ── Özet sayılar ─────────────────────────────────────────────────────────────
r = {}
m = t < T_RAMP
lag = w_ref - w
k = np.argmax(np.where(m, lag, -np.inf))
r["lag_max"], r["t_lag_max"] = lag[k], t[k]
km = np.argmax(np.where(m, i_q, -np.inf))
r["iq_peak_ramp"], r["t_iq_peak"] = i_q[km], t[km]
after = np.flatnonzero((t > t[k]) & m & (w >= w_ref))
r["t_catch"] = t[after[0]] if after.size else np.nan   # nan: hiç yetişmedi
mm = (t > t[k]) & m
kk = np.argmin(np.where(mm, lag, np.inf))
r["lag_min_after"], r["t_lag_min"] = lag[kk], t[kk]
r["iq_30_95"] = tmean(i_q, 0.03, 0.095)
r["id_30_95"] = tmean(i_d, 0.03, 0.095)
r["te_30_95"] = tmean(te, 0.03, 0.095)
r["mtpa_id_30_95"] = mtpa_id(r["iq_30_95"])

m = (t >= T_RAMP) & (t < T_START)
k = np.argmax(np.where(m, w, -np.inf))
r["w_peak"], r["t_w_peak"] = w[k], t[k]
r["overshoot_pct"] = 100 * (w[k] - W_FINAL) / W_FINAL
out_band = np.flatnonzero(m & (np.abs(w - W_FINAL) > 1.5))
r["t_settle_1p5"] = t[out_band[-1] + 1]
r["iq_min_brake"] = i_q[m].min()
mg = (tg >= T_RAMP) & (tg < T_START)
r["ibus_avg_min_brake"] = i_bus_avg[mg].min()

m = (t >= T_START) & (t < 0.4)
k = np.argmin(np.where(m, w, np.inf))
r["w_dip"], r["t_w_dip"] = w[k], t[k]
r["w_over_after_dip"] = np.max(np.where(m & (t > t[k]), w, -np.inf)) - W_FINAL
out_band = np.flatnonzero(m & (np.abs(w - W_FINAL) > 0.5))
r["t_settle_0p5"] = t[out_band[-1] + 1]

a, b = 0.4, 0.5
r["w_ss"] = tmean(w, a, b)
r["iq_ss"] = tmean(i_q, a, b)
r["id_ss"] = tmean(i_d, a, b)
r["mtpa_id_ss"] = mtpa_id(r["iq_ss"])
r["te_ss"] = tmean(te, a, b)
r["p_bus"] = VDC * tmean(i_bus, a, b, c_bus)
r["p_shaft"] = tmean(te * w, a, b)
r["p_cu"] = 1.5 * RS * tmean(i_d**2 + i_q**2, a, b)
r["p_resid"] = r["p_bus"] - r["p_shaft"] - r["p_cu"]
m = (t >= a) & (t < b)
r["iq_pp_window"] = i_q[m].max() - i_q[m].min()      # pencerenin tümünde tepe-tepe
# PWM periyodu başına i_q tepe-tepe dalgalanması (ortalama)
per = np.floor(t[m] * F_SW).astype(int)
dfp = pd.DataFrame({"p": per, "iq": i_q[m]}).groupby("p")["iq"]
r["iq_ripple_pp"] = (dfp.max() - dfp.min()).mean()

# Gerilim sınırı: kararlı-hal dq denklemleriyle (L·di/dt ihmal) gereken |v_dq|,
# 1 ms ortalamalı i_d, i_q, ω ile; doğrusal SVPWM sınırı Vdc/√3.
def wavg(y):
    c = cumint(y)
    return (np.interp(tg + AVG_WIN / 2, t, c) - np.interp(tg - AVG_WIN / 2, t, c)) / AVG_WIN
id_a, iq_a, we_a = wavg(i_d), wavg(i_q), P * wavg(w)
v_req = np.hypot(RS * id_a - we_a * LQ * iq_a, RS * iq_a + we_a * (LD * id_a + PSI))
sat = np.flatnonzero(v_req > VDC / np.sqrt(3))
r["vreq_max"] = v_req.max()
# sınırı aşan aralıklar
brk = np.flatnonzero(np.diff(sat) > 100)          # 1 ms boşluktan kısa kesintiler birleşir
for j, (i0, i1) in enumerate(zip(np.r_[sat[:1], sat[brk + 1]], np.r_[sat[brk], sat[-1:]])):
    r[f"vsat{j}_t0"], r[f"vsat{j}_t1"] = tg[i0], tg[i1]
    r[f"vsat{j}_vmax"] = v_req[i0:i1 + 1].max()
r["vreq_ss"] = v_req[(tg >= a) & (tg < b)].mean()

print(f"{len(t)} satır, t_son = {t[-1]:.4f} s")
for key, v in r.items():
    print(f"  {key:20s} {v: .4f}")

# ── Grafikler ────────────────────────────────────────────────────────────────
RPM = 60 / (2 * np.pi)


def draw_speed(ax):
    ax.plot(t, w, lw=0.8, label="ω (motor)")
    ax.plot(t, w_ref, "--", lw=1.2, label="ω_ref (komut)")
    ax.set_ylabel("Hız [rad/s]")
    sec = ax.secondary_yaxis("right", functions=(lambda x: x * RPM, lambda x: x / RPM))
    sec.set_ylabel("[rpm]")


def draw_dq(ax):
    ax.plot(t, i_d, lw=0.5, label="i_d")
    ax.plot(t, i_q, lw=0.5, label="i_q")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("dq akım [A]")


def draw_torque(ax):
    ax.plot(t, te, lw=0.5, color="tab:green", label="T_em (elektromanyetik)")
    ax.plot(t, t_load, "--", lw=1.2, color="tab:gray", label="T_yük (3 N·m, 200–250 ms yumuşak geçiş)")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("Tork [N·m]")


def draw_bus(ax):
    ax.plot(t, i_bus, lw=0.2, color="tab:red", alpha=0.5, label="−I(vbus), ham")
    ax.plot(tg, i_bus_avg, lw=1.2, color="k",
            label=f"{AVG_WIN * 1e3:g} ms kayan ortalama")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("DC bara akımı [A]")


def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


TITLE = "IPMSM FOC hız kontrolü — 310 V bara, 15 kHz min-max SVPWM, 30 kHz kontrolcü"
singles = [
    (draw_speed, "foc_hiz.png", "Rotor hızı ve referans", "lower right"),
    (draw_dq, "foc_dq_akim.png", "dq akımları (MTPA)", "upper right"),
    (draw_torque, "foc_tork.png", "Elektromanyetik tork", "upper right"),
    (draw_bus, "foc_bara_akimi.png", "DC bara akımı (15 kHz kıyılmış ve ortalaması)", "upper right"),
]
for fn, name, title, loc in singles:
    fig, ax = plt.subplots(figsize=(11, 4.2))
    fn(ax)
    finish(ax, loc)
    ax.set_xlabel("Zaman [s]")
    ax.set_xlim(0, t[-1])
    ax.set_title(f"{title} — {TITLE.split(' — ')[1]}", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, name), dpi=130)
    plt.close(fig)

fig, ax = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
for a_, (fn, _, _, loc) in zip(ax, singles):
    fn(a_)
    finish(a_, loc)
ax[-1].set_xlabel("Zaman [s]")
ax[-1].set_xlim(0, t[-1])
fig.suptitle(TITLE)
fig.tight_layout()
fig.savefig(os.path.join(out, "foc_genel.png"), dpi=130)
plt.close(fig)

print("kaydedildi:", ", ".join([s[1] for s in singles] + ["foc_genel.png"]), "->", out)
