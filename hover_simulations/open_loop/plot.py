"""pmsm_open_loop.hvr çıktısını çizer: python3 plot.py [simulation_output.csv]

pmsm_open_loop.png          : tüm koşu (hız, açı, dq akımları, ham ve LPF kol akımı)
pmsm_leg_a_raw.png          : 3000 rpm sabit hızda 3 periyot, ham kol A akımı
                              (osiloskopta görülecek)
pmsm_leg_a_lpf.png          : aynı pencere, 2 kHz LPF'li kol A akımı
                              (main.i_f_a, MATLAB "To Workspace" karşılığı)
"""
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Deck'teki parametreler
FE_MAX, T_RAMP, POLE_PAIRS = 200.0, 5.0, 4

path = sys.argv[1] if len(sys.argv) > 1 else "simulation_output.csv"
d = pd.read_csv(path)
t = d["Time"].values
omega_ref = 2 * np.pi * FE_MAX * np.minimum(t / T_RAMP, 1.0) / POLE_PAIRS


raw_a = d["main.i_leg_a"].values

# ── 1) Tüm koşu ──────────────────────────────────────────────────────────────
fig, ax = plt.subplots(5, 1, figsize=(11, 12), sharex=True)

ax[0].plot(t, d["main.omega"], lw=0.8, label="ω (motor)")
ax[0].plot(t, omega_ref, "--", lw=1.2, label="ω_ref (komut)")
ax[0].set_ylabel("Hız [rad/s]")

ax[1].plot(t, d["main.delta_deg"], lw=0.8, color="tab:purple")
ax[1].set_ylabel("Vektör − rotor [°el]")

ax[2].plot(t, d["main.motor_i_d"], lw=0.5, label="i_d")
ax[2].plot(t, d["main.motor_i_q"], lw=0.5, label="i_q")
ax[2].set_ylabel("dq akım [A]")

ax[3].plot(t, raw_a, lw=0.2, color="tab:red", label="i_leg_a (ham)")
ax[3].set_ylabel("Ham A [A]")

ax[4].plot(t, d["main.i_f_a"], lw=0.3, color="k", label="i_f_a (2 kHz LPF)")
ax[4].set_ylabel("LPF A [A]")
ax[4].set_xlabel("Zaman [s]")
ax[4].sharey(ax[3])

for a in ax:
    a.grid(alpha=0.3)
    if a.get_legend_handles_labels()[0]:
        a.legend(loc="upper left", fontsize=8)
fig.suptitle("PMSM V/f (MATLAB eşlenik) — 310 V bara, 148 V / 200 Hz, 4 kHz SVPWM")
fig.tight_layout()
fig.savefig("pmsm_open_loop.png", dpi=130)
plt.close(fig)

# ── 2) Sabit hızda kol A akımı, yakın plan: ham ve LPF ayrı grafik ─────────
T_el = 1.0 / FE_MAX
t0 = t[-1] - 3 * T_el - 1e-4
m = t >= t0
tm = (t[m] - t0) * 1e3
ylim = np.abs(raw_a[m]).max() * 1.1

for sig, name, title, lw, c in [
        (raw_a, "pmsm_leg_a_raw.png", "Kol A akımı, ham (osiloskopta görülecek)", 0.8, "tab:red"),
        (d["main.i_f_a"].values, "pmsm_leg_a_lpf.png",
         "Kol A akımı, 2 kHz LPF (MATLAB 'To Workspace' karşılığı)", 1.3, "k")]:
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(tm, sig[m], lw=lw, color=c, label="i_a")
    ax.set_ylim(-ylim, ylim)            # iki grafik aynı ölçekte
    ax.set_title(f"{title} — boşta 3000 rpm, 310 V bara, 4 kHz SVPWM", fontsize=10)
    ax.set_xlabel(f"Zaman [ms] (t0 = {t0:.4f} s)")
    ax.set_ylabel("Akım [A]")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(name, dpi=130)
    plt.close(fig)

print("kaydedildi: pmsm_open_loop.png, pmsm_leg_a_raw.png, pmsm_leg_a_lpf.png")
