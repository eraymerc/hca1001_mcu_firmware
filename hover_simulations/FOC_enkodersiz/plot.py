"""foc_enkodersiz.hvr çıktısını çizer ve metrikleri basar:
    python3 plot.py [simulation_output.csv] [çıktı_klasörü]

Çıktı klasörü verilmezse PNG'ler bu betiğin yanına (hover_simulations/
FOC_enkodersiz/) yazılır. Konsol çıktısı metrics.txt'nin içeriğidir.

foc_enkodersiz_aci.png      : gerçek ve kestirilen açı, ±180°'ye sarılmış açı
                              hatası; kalkış ve devir teslim yakınlaştırmaları
foc_enkodersiz_hiz.png      : gerçek, kestirilen ve referans hız; hız kestirim hatası
foc_enkodersiz_dq_akim.png  : i_d, i_q (gerçek, kontrolcünün ölçtüğü, referans)
foc_enkodersiz_tork_hiz.png : elektromanyetik tork, yük torku ve hız
foc_enkodersiz_genel.png    : hepsi alt alta, ortak zaman ekseni, mod bantları;
                              gözlemci kayıp izleyicisi (|η̂|/ψa_ref, PLL hatası, bayrak)

Kontrolcünün (30 kHz) çıktıları ve tanı modülünün hataları tick'ler arasında
sabit tutulur. "Tick örnekleri" iki tick'in ortasındaki satırdan okunur
(CSV zamanı 7 anlamlı basamaklıdır; t > 1 s'de çözünürlük 1 µs, tick'e çok
yakın satırlar eski/yeni değere karışabilir). Ortalamalar ham veride zamana
göre ağırlıklı (trapez) alınır.
"""
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Deck'teki parametreler (foc_enkodersiz.hvr)
P = 4
TS = 1 / 30000.0
I_AL = I_IF = 3.0
T_AL1, T_AL2, T_BLEND = 0.15, 0.30, 0.05
W_H, W_FINAL, A_REF = 31.41592653589793, 157.07963267948966, 157.07963267948966
T_H = T_AL2 + W_H / A_REF                            # 0.50 s (ω_ref = 300 rpm)
T_RAMP_END = T_AL2 + W_FINAL / A_REF                 # 1.30 s
T_LOAD, T_START, T_RISE = 3.0, 1.35, 0.05
SS = (1.75, 1.95)                                    # kararlı hal penceresi
K_LO, K_HI, EPS_LIM = 0.5, 1.5, 0.5                  # gözlemci kayıp izleyicisi
GAMMA, PSIM = 2.5e4, 0.099
WN, ZETA = 2 * np.pi * 40, 1.0
KP_PLL, KI_PLL = 2 * ZETA * WN, WN**2
RPM = 60 / (2 * np.pi)
D = np.degrees

path = sys.argv[1] if len(sys.argv) > 1 else "simulation_output.csv"
out = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
os.makedirs(out, exist_ok=True)

d = pd.read_csv(path)
t = d["Time"].values
col = lambda c: d["main." + c].values

# ── tick örnekleri: (k + 1/2)·Ts anındaki satır = k. tick'in tuttuğu değer ──
n_tick = int(np.floor(t[-1] / TS)) - 1
tk = np.arange(n_tick) * TS
ik = np.minimum(np.searchsorted(t, tk + 0.5 * TS), len(t) - 1)
K = lambda c: col(c)[ik]

e_pll = D(K("err_pll"))          # θ̂ − θe  [°]  (kontrolde kullanılan açı)
e_obs = D(K("err_obs"))          # θ_obs − θe  [°]
th_true = D(K("theta_e_w"))
th_hat = D(K("theta_hat"))
th_obs = D(K("theta_obs"))
w_err_k = K("w_err")             # ω̂m − ω  [rad/s]
w_hat_k = K("omega_m_hat")
w_ref_k = K("omega_ref")
mode_k = K("mode")
idm_k, iqm_k = K("id_meas"), K("iq_meas")
idr_k, iqr_k = K("id_ref"), K("iq_ref")
dv_k = K("dv_step")              # |v*_αβ,k − v*_αβ,k−1|
vlim_k = K("v_limited")
psi_hat_k, fr_k = K("psi_a_hat"), K("flux_ratio")
psi_ref_k = np.where(fr_k > 0, psi_hat_k / np.where(fr_k > 0, fr_k, 1), np.nan)
pll_e_k, fault_k = K("pll_err"), K("obs_fault")
w_true_k = w_hat_k - w_err_k     # tick anındaki gerçek ω (tanı modülünden)

w = col("omega")
w_ref = col("omega_ref")
w_hat = col("omega_m_hat")
i_d, i_q = col("motor_i_d"), col("motor_i_q")
te = col("torque_em")
t_load = col("t_load")
i_s = np.hypot(i_d, i_q)         # faz akımı tepe değeri (genlik-değişmez dönüşüm)


def cumint(y):
    return np.concatenate(([0.0], np.cumsum(0.5 * (y[1:] + y[:-1]) * np.diff(t))))


def tmean(y, a, b):
    c = cumint(y)
    return (np.interp(b, t, c) - np.interp(a, t, c)) / (b - a)


def win(x, a, b):
    return (x >= a) & (x < b)


def conv_time(e, thr, t_from=0.0, t_to=np.inf):
    """|e| < thr'nin t_to'ya (varsayılan: koşu sonu) dek kalıcı sağlandığı ilk tick zamanı."""
    bad = np.flatnonzero((np.abs(e) >= thr) & (tk >= t_from) & (tk < t_to))
    if bad.size == 0:
        return t_from
    return tk[bad[-1] + 1] if bad[-1] + 1 < len(tk) else np.nan


def harm(x, tt, f):
    """tt üzerinde düzgün örneklenmiş x'in f bileşeninin genliği (tam periyot)."""
    return 2 * np.abs(np.sum(x * np.exp(-2j * np.pi * f * tt))) / len(x)


lines = []


def say(s=""):
    lines.append(s)
    print(s)


# ═════════════════════════ METRİKLER ═════════════════════════════════════════
say("foc_enkodersiz.hvr — enkodersiz FOC (aktif akı Ortega gözlemcisi + PLL)")
say(f"{len(t)} satır, t_son = {t[-1]:.4f} s, {n_tick} kontrol tick'i (30 kHz)")
say(f"γ = {GAMMA:g} (λ = γ·ψm² = {GAMMA * PSIM**2:.1f} rad/s);  PLL ωn = 2π·40 Hz = {WN:.1f} rad/s, "
    f"ζ = {ZETA:g}, Kp = {KP_PLL:.2f}, Ki = {KI_PLL:.0f}")
say("Açı hataları: θ̂ = PLL açısı (Park/ters Park'ta kullanılan), θ_obs = gözlemcinin ham açısı;")
say("hepsi tick anında (kontrolcünün kullandığı değer), gerçek θe'ye göre, ±180°'ye sarılmış.")

# ── 1) kararlı hal ──
a, b = SS
m = win(tk, a, b)
fe = P * tmean(w, a, b) / (2 * np.pi)
say()
say(f"[1] Kararlı hal, {a:.2f}–{b:.2f} s (1500 rpm, 3 N·m), {m.sum()} tick, fe = {fe:.3f} Hz")
for name, e in (("θ̂ − θe (PLL)", e_pll), ("θ_obs − θe   ", e_obs)):
    say(f"  {name}: ortalama {e[m].mean() * 1e3:9.3f} m°  tepe-tepe {np.ptp(e[m]) * 1e3:8.3f} m°  "
        f"std {e[m].std() * 1e3:7.3f} m°  6·fe ({6 * fe:.0f} Hz) genliği {harm(e[m], tk[m], 6 * fe) * 1e3:8.4f} m°")
we = w_err_k[m]
say(f"  ω̂m − ω       : ortalama {we.mean() * 1e3:8.4f} mrad/s ({we.mean() * RPM * 1e3:7.4f} mrpm)  "
    f"tepe-tepe {np.ptp(we) * 1e3:7.4f} mrad/s  std {we.std() * 1e3:7.4f} mrad/s  "
    f"6·fe genliği {harm(we, tk[m], 6 * fe) * 1e3:7.4f} mrad/s")
say(f"  ω ortalama {tmean(w, a, b):.5f} rad/s ({tmean(w, a, b) * RPM:.3f} rpm), "
    f"id {tmean(i_d, a, b):.4f} A, iq {tmean(i_q, a, b):.4f} A, Te {tmean(te, a, b):.4f} N·m")
say(f"  |η̂| = {psi_hat_k[m].mean() * 1e3:.4f} mWb, ψa_ref = {psi_ref_k[m].mean() * 1e3:.4f} mWb "
    f"(ψm + (Ld−Lq)·id = {(PSIM + (15.7e-3 - 19.7e-3) * tmean(i_d, a, b)) * 1e3:.4f} mWb)")

# ── 2) hız kestirim hatası, diğer evreler ──
say()
say("[2] Hız kestirim hatası ω̂m − ω [rad/s] (tick örnekleri)")
for lbl, a2, b2 in (("hizalama 1 (−90°)", 0.0, T_AL1), ("hizalama 2 (0°)", T_AL1, T_AL2),
                    ("I/f (rampa 0 → 300 rpm)", T_AL2, T_H),
                    ("kapalı çevrim hız rampası", T_H + 0.1, T_RAMP_END),
                    ("rampa sonu + yük", T_RAMP_END, SS[0]), ("kararlı hal", SS[0], SS[1])):
    mm = win(tk, a2, b2)
    say(f"  {lbl:28s} {a2:5.3f}–{b2:5.3f} s: ortalama {w_err_k[mm].mean():8.4f}  "
        f"min {w_err_k[mm].min():8.4f}  maks {w_err_k[mm].max():8.4f}   |θ̂ hata| maks {np.abs(e_pll[mm]).max():7.3f}°  "
        f"ortalama {e_pll[mm].mean():7.3f}°")
mm = win(tk, T_H + 0.1, T_RAMP_END)
say(f"  hız rampasında beklenen PLL gecikmesi α_e/Ki = {P * A_REF / KI_PLL:.4f} rad = "
    f"{D(P * A_REF / KI_PLL):.3f}° (ölçülen ortalama {e_pll[mm].mean():.3f}°)")

# ── 3) devir teslim ──
say()
kh = np.flatnonzero(mode_k >= 2.5)[0]
th_ = tk[kh]
say(f"[3] Devir teslim (I/f → θ̂), tick {kh} @ {th_ * 1e3:.4f} ms")
# Δ from the references on the switching tick: id_ref = id_h = −I·sin Δ, iq_ref = iq_h = I·cos Δ
dth = np.arctan2(-idr_k[kh], iqr_k[kh])
say(f"  Δ = θ_f − θ̂ = {D(dth):.3f}°  (θ_f: I/f açısı; akım θ_f'nin q ekseninde → θ̂ ekseninde "
    f"id_h = {-np.sin(dth) * I_IF:.3f} A, iq_h = {np.cos(dth) * I_IF:.3f} A; yük açısı {90 + D(dth):.2f}°)")
say(f"  o tick'te θ̂ hatası {e_pll[kh]:.3f}°, θ_obs hatası {e_obs[kh]:.3f}°, ω̂m − ω = {w_err_k[kh]:.4f} rad/s")
pre = win(tk, th_ - 0.05, th_)
say(f"  komut v_αβ adımı: devir teslim tick'inde {dv_k[kh]:.3f} V; önceki 50 ms'de tick başına maks "
    f"{dv_k[pre].max():.3f} V, ortalama {dv_k[pre].mean():.3f} V; sonraki tick {dv_k[kh + 1]:.3f} V")
ierr = np.hypot(idr_k - idm_k, iqr_k - iqm_k)        # akım çevrimi izleme hatası (çerçeveden bağımsız)
p0, p1 = win(tk, th_ - 0.05, th_), win(tk, th_, th_ + 0.1)
say(f"  akım izleme hatası |i_ref − i_ölçülen|: önceki 50 ms maks {ierr[p0].max() * 1e3:.2f} mA, "
    f"sonraki 100 ms maks {ierr[p1].max() * 1e3:.2f} mA")
r0, r1 = win(t, th_ - 0.05, th_), win(t, th_, th_ + 0.1)
say(f"  faz akımı genliği |i_s| (ham): önceki 50 ms {i_s[r0].min():.3f}–{i_s[r0].max():.3f} A, "
    f"sonraki 100 ms maks {i_s[r1].max():.3f} A (I/f genliği {I_AL:.1f} A); tepe sapma "
    f"{(i_s[r1].max() - I_AL) * 1e3:+.1f} mA")
diq = np.abs(np.diff(i_q[win(t, th_ - 0.002, th_ + 0.002)]))
say(f"  gerçek iq, devir teslim ±2 ms: adım başına maks değişim {diq.max() * 1e3:.2f} mA; "
    f"iq {i_q[np.searchsorted(t, th_ - 1e-4)]:.3f} A → {i_q[np.searchsorted(t, th_ + 1e-3)]:.3f} A (+1 ms)")
say(f"  Te (ham) önceki 50 ms {te[r0].min():.3f}–{te[r0].max():.3f} N·m, sonraki 100 ms {te[r1].min():.3f}–{te[r1].max():.3f} N·m")
ew = w_true_k - w_ref_k
q0, q1 = win(tk, th_ - 0.05, th_), win(tk, th_, th_ + 0.2)
say(f"  ω − ω_ref: önceki 50 ms (I/f salınımı) {ew[q0].min():+.3f} … {ew[q0].max():+.3f} rad/s; "
    f"sonraki 200 ms {ew[q1].min():+.3f} … {ew[q1].max():+.3f} rad/s")
k1 = np.argmin(np.where(q1, ew, np.inf))
k2 = np.argmax(np.where(q1, ew, -np.inf))
say(f"  hız düşümü (referansa göre) {ew[k1]:+.3f} rad/s ({ew[k1] * RPM:+.2f} rpm) @ {tk[k1] * 1e3:.1f} ms; "
    f"aşım {ew[k2]:+.3f} rad/s ({ew[k2] * RPM:+.2f} rpm) @ {tk[k2] * 1e3:.1f} ms")
band = np.flatnonzero(q1 & (np.abs(ew) > 0.5))
say(f"  |ω − ω_ref| < 0.5 rad/s kalıcı: {tk[band[-1] + 1] * 1e3:.1f} ms'den itibaren"
    if band.size else "  |ω − ω_ref| < 0.5 rad/s hep sağlandı")

# ── 4) yakınsama ──
say()
say("[4] Gözlemci/PLL yakınsaması (t = 0'dan; rotor θe(0) = 143°, gözlemcinin tahmini 0°)")
say(f"  başlangıç hatası (1. tick; 0. tick'te motorun θe çıkışı henüz 0) θ_obs {e_obs[1]:.1f}°, θ̂ {e_pll[1]:.1f}°")
for lbl, a2, b2 in (("hizalama 1 sonu", T_AL1 - 0.01, T_AL1), ("hizalama 2 sonu", T_AL2 - 0.01, T_AL2),
                    ("devir teslimden hemen önce", T_H - 0.01, T_H)):
    mm = win(tk, a2, b2)
    say(f"  {lbl}: θ_obs hatası {e_obs[mm].mean():7.2f}°, θ̂ hatası {e_pll[mm].mean():7.2f}°, "
        f"ω {w_true_k[mm].mean():6.2f} rad/s" + ("  (durağanken akı açısı gözlenemez)" if b2 <= T_AL2 else ""))
for thr in (10.0, 5.0, 2.0, 1.0):
    c_o, c_p = conv_time(e_obs, thr), conv_time(e_pll, thr)
    wo = np.interp(c_o, tk, w_true_k) * RPM if np.isfinite(c_o) else np.nan
    wp = np.interp(c_p, tk, w_true_k) * RPM if np.isfinite(c_p) else np.nan
    say(f"  |hata| < {thr:4.1f}° kalıcı: θ_obs {c_o * 1e3:7.1f} ms (o an {wo:5.0f} rpm)   "
        f"θ̂ {c_p * 1e3:7.1f} ms (o an {wp:5.0f} rpm)")
for thr in (2.0, 1.0):
    c_p = conv_time(e_pll, thr, 0.0, T_START)
    say(f"  yük gelmeden önce (t < {T_START:.2f} s) |θ̂ hata| < {thr:.1f}° kalıcı: {c_p * 1e3:7.1f} ms "
        f"(o an {np.interp(c_p, tk, w_true_k) * RPM:5.0f} rpm); yük geçişinde maks "
        f"{np.abs(e_pll[win(tk, T_START, SS[0])]).max():.2f}°")
mm = win(tk, T_H, t[-1])
say(f"  devir teslimden sonra |θ̂ hata| maks {np.abs(e_pll[mm]).max():.3f}°, |θ_obs hata| maks "
    f"{np.abs(e_obs[mm]).max():.3f}°")

# ── 5) hız çevrimi ──
say()
say("[5] Hız çevrimi (gerçek ω, ω̂ ile kapalı)")
mm = win(t, T_RAMP_END, T_START)
k = np.argmax(np.where(mm, w, -np.inf))
say(f"  rampa sonu aşımı: {w[k]:.3f} rad/s @ {t[k]:.4f} s ({100 * (w[k] - W_FINAL) / W_FINAL:+.2f} %)")
mm = win(t, T_START, SS[0])
k = np.argmin(np.where(mm, w, np.inf))
say(f"  yük düşümü: {w[k]:.3f} rad/s @ {t[k]:.4f} s ({w[k] - W_FINAL:+.3f} rad/s, {(w[k] - W_FINAL) * RPM:+.1f} rpm)")
ob = np.flatnonzero(mm & (np.abs(w - W_FINAL) > 0.5))
say(f"  ±0.5 rad/s bandına dönüş: {t[ob[-1] + 1]:.4f} s")
mm = win(t, SS[0], SS[1])
say(f"  kararlı hal penceresinde ω − ω_ref: ortalama {tmean(w, *SS) - W_FINAL:+.4f} rad/s, "
    f"min {w[mm].min() - W_FINAL:+.4f}, maks {w[mm].max() - W_FINAL:+.4f} rad/s")

# ── 6) gerilim sınırı ve gözlemci kayıp izleyicisi ──
say()
say("[6] Gerilim vektörü sınırı ve gözlemci kayıp izleyicisi")
for lbl, a2, b2 in (("hizalama", 0, T_AL2), ("I/f", T_AL2, T_H), ("kapalı çevrim", T_H, t[-1])):
    mm = win(tk, a2, b2)
    say(f"  {lbl:14s}: sınırda geçen tick oranı {100 * vlim_k[mm].mean():6.3f} %  ({int(vlim_k[mm].sum())} tick)")
mm = win(tk, T_H, t[-1])
say(f"  kapalı çevrim: |η̂|/ψa_ref {fr_k[mm].min():.4f} … {fr_k[mm].max():.4f} (eşik {K_LO}–{K_HI}), "
    f"|ε| maks {np.abs(pll_e_k[mm]).max():.4f} (eşik {EPS_LIM}), bayrak {'KALKTI @ %.4f s' % tk[np.flatnonzero(fault_k > 0.5)[0]] if (fault_k > 0.5).any() else 'hiç kalkmadı'}")

# ═════════════════════════ GRAFİKLER ════════════════════════════════════════
PHASES = [(0, T_AL1, "hiz. 1 (−90°)"), (T_AL1, T_AL2, "hiz. 2 (0°)"),
          (T_AL2, T_H, "I/f"), (T_H, t[-1], "kapalı çevrim (θ̂)")]
PHASES[2] = (T_AL2, th_, "I/f")
PHASES[3] = (th_, t[-1], "kapalı çevrim (θ̂)")
SHADE = ["#f2e6d9", "#e6eef2", "#eaf2e6", None]


def shade(ax, labels=False, x0=0, x1=None):
    for (a_, b_, lb), c in zip(PHASES, SHADE):
        if c:
            ax.axvspan(a_, b_, color=c, zorder=0, lw=0)
        if labels and (x1 is None or (a_ < x1 and b_ > x0)):
            xm = 0.5 * (max(a_, x0) + min(b_, x1 if x1 else b_))
            ax.text(xm, 0.98, lb, transform=ax.get_xaxis_transform(), ha="center", va="top",
                    fontsize=7, color="0.35")
    ax.axvline(th_, color="k", lw=0.6, ls=":")


def finish(ax, loc="upper right"):
    ax.grid(alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc=loc, fontsize=8)


def draw_speed(ax, x0=0, x1=None):
    shade(ax, True, x0, x1)
    ax.plot(t, w, lw=0.8, label="ω (gerçek)")
    ax.plot(tk, w_hat_k, lw=0.8, ls="--", color="tab:red", label="ω̂m (PLL kestirimi)")
    ax.plot(t, w_ref, ":", lw=1.2, color="k", label="ω_ref")
    ax.set_ylabel("Hız [rad/s]")
    sec = ax.secondary_yaxis("right", functions=(lambda x: x * RPM, lambda x: x / RPM))
    sec.set_ylabel("[rpm]")


def draw_angle_err(ax, ylim=(-180, 180)):
    shade(ax, True)
    ax.plot(tk, e_obs, lw=0.7, color="tab:orange", label="θ_obs − θe (gözlemci)")
    ax.plot(tk, e_pll, lw=0.7, color="tab:blue", label="θ̂ − θe (PLL, kontrolde)")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylim(*ylim)
    ax.set_ylabel("Açı hatası [°]")


def draw_dq(ax):
    shade(ax, True)
    ax.plot(t, i_d, lw=0.5, color="tab:blue", label="i_d (gerçek, rotor ekseni)")
    ax.plot(t, i_q, lw=0.5, color="tab:orange", label="i_q (gerçek, rotor ekseni)")
    ax.plot(tk, idr_k, "--", lw=1.0, color="navy", label="i_d,ref (kontrolcü ekseni)")
    ax.plot(tk, iqr_k, "--", lw=1.0, color="saddlebrown", label="i_q,ref (kontrolcü ekseni)")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("dq akım [A]")


def draw_torque(ax):
    shade(ax, True)
    ax.plot(t, te, lw=0.5, color="tab:green", label="T_em (elektromanyetik)")
    ax.plot(t, t_load, "--", lw=1.2, color="tab:gray", label="T_yük (3 N·m, 1.35–1.40 s yumuşak geçiş)")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("Tork [N·m]")


SUB = "310 V bara, 15 kHz SVPWM, 30 kHz kontrolcü, aktif akı gözlemcisi + PLL"

# ── açı ──
fig = plt.figure(figsize=(12, 13))
gs = fig.add_gridspec(4, 2, height_ratios=[1, 1, 1, 1])
ax = fig.add_subplot(gs[0, :])
draw_angle_err(ax)
finish(ax, "lower right")
ax.set_xlim(0, t[-1])
ax.set_yticks(np.arange(-180, 181, 60))
ax.set_title("Açı hatası, tüm koşu (±180°'ye sarılmış)", fontsize=10)

ax = fig.add_subplot(gs[1, 0])
mz = win(tk, 0, T_H + 0.05)
shade(ax, True, 0, T_H + 0.05)
ax.plot(tk[mz], e_obs[mz], lw=0.8, color="tab:orange", label="θ_obs − θe")
ax.plot(tk[mz], e_pll[mz], lw=0.8, color="tab:blue", label="θ̂ − θe")
ax.axhline(0, color="k", lw=0.5)
ax.set_xlim(0, T_H + 0.05)
ax.set_ylim(-180, 180)
ax.set_yticks(np.arange(-180, 181, 45))
ax.set_ylabel("Açı hatası [°]")
ax.set_title("Kalkış: hizalama ve I/f boyunca yakınsama", fontsize=10)
finish(ax, "lower right")

ax = fig.add_subplot(gs[1, 1])
mz = win(tk, 0.35, T_H + 0.15)
shade(ax, True, 0.35, T_H + 0.15)
ax.plot(tk[mz], e_obs[mz], lw=0.8, color="tab:orange", label="θ_obs − θe")
ax.plot(tk[mz], e_pll[mz], lw=0.8, color="tab:blue", label="θ̂ − θe")
ax.axhline(0, color="k", lw=0.5)
ax.set_xlim(0.35, T_H + 0.15)
ax.set_ylim(-4, 16)
ax.set_ylabel("Açı hatası [°]")
ax.set_title(f"Yakınlaştırma: I/f ve devir teslim ({th_:.2f} s, 300 rpm)", fontsize=10)
finish(ax)

ax = fig.add_subplot(gs[2, 0])
mz = win(tk, 0, T_AL2 + 0.05)
shade(ax, True, 0, T_AL2 + 0.05)
ax.plot(tk[mz], th_true[mz], ".", ms=1.2, color="k", label="θe (gerçek)")
ax.plot(tk[mz], th_obs[mz], ".", ms=1.2, color="tab:orange", label="θ_obs")
ax.plot(tk[mz], th_hat[mz], ".", ms=1.2, color="tab:blue", label="θ̂ (PLL)")
ax.set_xlim(0, T_AL2 + 0.05)
ax.set_ylim(-180, 180)
ax.set_yticks(np.arange(-180, 181, 90))
ax.set_ylabel("Elektriksel açı [°]")
ax.set_title("Hizalama: rotor −90°'ye, sonra 0°'ye çekiliyor", fontsize=10)
finish(ax, "lower right")

ax = fig.add_subplot(gs[2, 1])
mz = win(tk, T_H - 0.03, T_H + 0.03)
ax.plot(tk[mz], th_true[mz], lw=2.2, color="0.6", label="θe (gerçek)")
ax.plot(tk[mz], th_obs[mz], lw=0.8, color="tab:orange", label="θ_obs")
ax.plot(tk[mz], th_hat[mz], "--", lw=0.8, color="tab:blue", label="θ̂ (PLL)")
ax.axvline(T_H, color="k", lw=0.6, ls=":")
ax.set_xlim(T_H - 0.03, T_H + 0.03)
ax.set_ylim(-180, 180)
ax.set_yticks(np.arange(-180, 181, 90))
ax.set_ylabel("Elektriksel açı [°]")
ax.set_title("Devir teslim ±30 ms: gerçek ve kestirilen açı", fontsize=10)
finish(ax, "lower right")

ax = fig.add_subplot(gs[3, :])
mz = win(tk, T_H, t[-1])
shade(ax, False)
ax.plot(tk[mz], e_obs[mz], lw=0.8, color="tab:orange", label="θ_obs − θe")
ax.plot(tk[mz], e_pll[mz], lw=0.8, color="tab:blue", label="θ̂ − θe (hız rampasında α_e/Ki ≈ 0.57° gecikme)")
ax.axhline(0, color="k", lw=0.5)
ax.axvspan(*SS, color="tab:green", alpha=0.08, lw=0, label="kararlı hal penceresi")
ax.set_xlim(T_H, t[-1])
ax.set_ylim(-3.5, 3.5)
ax.set_ylabel("Açı hatası [°]")
ax.set_xlabel("Zaman [s]")
ax.set_title(f"Kapalı çevrim: devir teslim ({th_:.2f} s), hız rampası (–1.30 s), yük (1.35–1.40 s), kararlı hal", fontsize=10)
finish(ax, "lower right")
for a_ in fig.axes[:-1]:
    a_.set_xlabel("Zaman [s]")
fig.suptitle(f"Rotor açısı: gerçek ve kestirilen — {SUB}", fontsize=11)
fig.tight_layout(rect=(0, 0, 1, 0.985))
fig.savefig(os.path.join(out, "foc_enkodersiz_aci.png"), dpi=130)
plt.close(fig)

# ── hız ──
fig, ax = plt.subplots(3, 1, figsize=(11, 10), height_ratios=[1.4, 1, 1])
draw_speed(ax[0])
ax[0].set_xlim(0, t[-1])
finish(ax[0], "lower right")
ax[0].set_title("Rotor hızı: gerçek, kestirilen ve referans", fontsize=10)
shade(ax[1], True)
ax[1].plot(tk, w_err_k, lw=0.6, color="tab:red", label="ω̂m − ω")
ax[1].axhline(0, color="k", lw=0.5)
ax[1].set_xlim(0, t[-1])
ax[1].set_ylabel("Hız kestirim hatası [rad/s]")
finish(ax[1])
ax[1].set_title("Hız kestirim hatası, tüm koşu", fontsize=10)
mz = win(tk, T_H, t[-1])
ax[2].plot(tk[mz], w_err_k[mz], lw=0.6, color="tab:red", label="ω̂m − ω")
ax[2].axhline(0, color="k", lw=0.5)
ax[2].axvspan(*SS, color="tab:green", alpha=0.08, lw=0, label="kararlı hal penceresi")
ax[2].set_xlim(T_H, t[-1])
ax[2].set_ylim(-1, 1)
ax[2].set_ylabel("Hız kestirim hatası [rad/s]")
ax[2].set_title("Yakınlaştırma: kapalı çevrim", fontsize=10)
finish(ax[2])
for a_ in ax:
    a_.set_xlabel("Zaman [s]")
fig.suptitle(f"Hız kestirimi — {SUB}", fontsize=11)
fig.tight_layout(rect=(0, 0, 1, 0.985))
fig.savefig(os.path.join(out, "foc_enkodersiz_hiz.png"), dpi=130)
plt.close(fig)

# ── dq akımları ──
fig, ax = plt.subplots(2, 1, figsize=(11, 8.5))
draw_dq(ax[0])
ax[0].set_xlim(0, t[-1])
finish(ax[0])
ax[0].set_title("dq akımları (gerçek: rotor ekseni; referans: kontrolcünün ekseni, "
                "hizalama/I/f'de açık çevrim açısı)", fontsize=10)
mz, mr = win(tk, th_ - 0.05, th_ + 0.15), win(t, th_ - 0.05, th_ + 0.15)
ax[1].plot(t[mr], i_d[mr], lw=0.6, color="tab:blue", label="i_d (gerçek)")
ax[1].plot(t[mr], i_q[mr], lw=0.6, color="tab:orange", label="i_q (gerçek)")
ax[1].plot(tk[mz], idm_k[mz], lw=1.0, ls="--", color="navy", label="i_d (kontrolcü, θ_kontrol ekseni)")
ax[1].plot(tk[mz], iqm_k[mz], lw=1.0, ls="--", color="saddlebrown", label="i_q (kontrolcü, θ_kontrol ekseni)")
ax[1].plot(t[mr], i_s[mr], lw=1.0, color="k", label="|i_s| (faz akımı genliği)")
ax[1].axvline(th_, color="k", lw=0.6, ls=":")
ax[1].axvspan(th_, th_ + T_BLEND, color="tab:purple", alpha=0.08, lw=0, label="i_d geçişi (id_h → MTPA)")
ax[1].axhline(0, color="k", lw=0.5)
ax[1].set_xlim(th_ - 0.05, th_ + 0.15)
ax[1].set_ylabel("Akım [A]")
ax[1].set_title(f"Yakınlaştırma: devir teslim ({th_:.2f} s)", fontsize=10)
finish(ax[1])
for a_ in ax:
    a_.set_xlabel("Zaman [s]")
fig.suptitle(f"dq akımları — {SUB}", fontsize=11)
fig.tight_layout(rect=(0, 0, 1, 0.985))
fig.savefig(os.path.join(out, "foc_enkodersiz_dq_akim.png"), dpi=130)
plt.close(fig)

# ── tork ve hız ──
fig, ax = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
draw_torque(ax[0])
finish(ax[0], "upper left")
draw_speed(ax[1])
finish(ax[1], "lower right")
ax[1].set_xlim(0, t[-1])
ax[1].set_xlabel("Zaman [s]")
fig.suptitle(f"Tork ve hız — {SUB}", fontsize=11)
fig.tight_layout(rect=(0, 0, 1, 0.985))
fig.savefig(os.path.join(out, "foc_enkodersiz_tork_hiz.png"), dpi=130)
plt.close(fig)

# ── genel ──
fig, ax = plt.subplots(6, 1, figsize=(11, 17), sharex=True)
draw_speed(ax[0])
finish(ax[0], "lower right")
draw_angle_err(ax[1])
ax[1].set_yticks(np.arange(-180, 181, 60))
finish(ax[1], "lower right")
draw_dq(ax[2])
finish(ax[2])
draw_torque(ax[3])
finish(ax[3], "upper left")
shade(ax[4], True)
ax[4].plot(tk, psi_hat_k * 1e3, lw=0.8, color="tab:purple", label="|η̂| (gözlemci aktif akısı)")
ax[4].plot(tk, psi_ref_k * 1e3, "--", lw=0.8, color="k", label="ψa_ref = ψm + (Ld − Lq)·îd")
ax[4].set_ylabel("Aktif akı [mWb]")
finish(ax[4], "lower right")
shade(ax[5], True)
ax[5].plot(tk, fr_k, lw=0.8, color="tab:purple", label="|η̂| / ψa_ref")
ax[5].plot(tk, np.abs(pll_e_k), lw=0.6, color="tab:blue", label="|ε| = |sin(θ_obs − θ̂)|")
ax[5].plot(tk, fault_k, lw=1.2, color="tab:red", label="gözlemci kayıp bayrağı (yalnız kapalı çevrimde)")
for y_ in (K_LO, K_HI):
    ax[5].axhline(y_, color="tab:purple", lw=0.6, ls="--")
ax[5].axhline(EPS_LIM, color="tab:blue", lw=0.6, ls="--")
ax[5].set_ylim(-0.05, 1.7)
ax[5].set_ylabel("İzleyici")
finish(ax[5], "upper right")
ax[-1].set_xlabel("Zaman [s]")
ax[-1].set_xlim(0, t[-1])
fig.suptitle(f"IPMSM enkodersiz FOC — {SUB}", fontsize=11)
fig.tight_layout(rect=(0, 0, 1, 0.985))
fig.savefig(os.path.join(out, "foc_enkodersiz_genel.png"), dpi=130)
plt.close(fig)

say()
say("kaydedildi: foc_enkodersiz_{aci,hiz,dq_akim,tork_hiz,genel}.png -> " + out)
