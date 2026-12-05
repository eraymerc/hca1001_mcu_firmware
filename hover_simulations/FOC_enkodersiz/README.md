# FOC_enkodersiz: sensorless IPMSM FOC (active-flux Ortega observer + PLL), stage 1

This folder holds the encoder FOC of `../FOC/foc.hvr` with the encoder removed. The plant is the
same: IPMSM, 310 V bus, ideal bridge, 15 kHz min-max SVPWM, and the controller on the 30 kHz
`mcu` clock. The controller follows the firmware FOC design (see "Firmware mapping" below).

* The rotor angle and speed come from an active-flux Ortega observer followed by a PLL.
* The observer's inputs are the phase currents sampled at each tick and the αβ voltage commanded
  at the previous tick.
* Start-up is a two-step current-controlled alignment, then I/f on the speed ramp, then a
  bumpless handover to θ̂ at 300 rpm.
* Only nominal parameters are used: the observer's model equals the motor. There are no dead time
  and no robustness runs; those are stage 2.

## Files

| File | What it is |
|---|---|
| `foc_enkodersiz.hvr` | The deck. Its header documents the controller, start-up, timeline and cost. |
| `observer/afo_pll.hvr` | `ActiveFluxObserverPLL`: the observer and the PLL. Self-contained, with ports and template parameters only. The model values `Rs_hat, Ld_hat, Lq_hat, psim_hat` are separate template parameters. |
| `observer/monitor.hvr` | `ObserverMonitor`: the "observer lost" check. It is logged only and never stops the run. |
| `plot.py` | Metrics and figures, with Turkish labels. Its console output is `metrics.txt`. |
| `metrics.txt` | Output of `plot.py` for the run below. |
| `foc_enkodersiz_aci.png` | True vs. estimated angle and the angle error. Zooms on alignment, I/f and the handover. |
| `foc_enkodersiz_hiz.png` | True, estimated and reference speed, and the speed-estimate error. |
| `foc_enkodersiz_dq_akim.png` | id/iq: true, references, and as the controller measures them. Zoom on the handover. |
| `foc_enkodersiz_tork_hiz.png` | Electromagnetic torque, load torque and speed. |
| `foc_enkodersiz_genel.png` | Overview: speed, angle error, dq currents, torque, active flux, and the monitor. |

`observer/` holds only modules, because Hover imports whole directories:
`from "./observer" import ActiveFluxObserverPLL, ObserverMonitor;`. Stage 2 can import the same
folder unchanged.

## How to run

```sh
SIMS=/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-3faz/hover_simulations
RUN=/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad/sensorless_run/full
mkdir -p $RUN && cd $RUN
$SIMS/hover_v0.9.0/hover $SIMS/FOC_enkodersiz/foc_enkodersiz.hvr           # ~75 s, 605 MB CSV
python3 $SIMS/FOC_enkodersiz/plot.py $RUN/simulation_output.csv > $SIMS/FOC_enkodersiz/metrics.txt
```

* Hover writes `sim.cpp`, `sim` and `simulation_output.csv` into the current directory.
* `plot.py` writes the PNGs next to itself unless a second argument names another folder. It
  needs numpy, pandas and matplotlib, and takes about 15 s.

## Observer

The equations, the discretisation and the port contract are in the header of
`observer/afo_pll.hvr`. In short:

```
i_αβ  = Clarke(i_a, i_b, i_c)                    sampled at tick k (PWM peak/valley)
x̂_k   = x̂_{k-1} + Ts·[ v*_{k-1} − Rs·(i_{k-1}+i_k)/2 + (γ/2)·η̂_{k-1}·(ψa_ref² − |η̂_{k-1}|²) ]
η̂_k   = x̂_k − Lq·i_k                             active flux, |η| = ψa = ψm + (Ld−Lq)·id
ψa_ref = ψm + (Ld − Lq)·îd_{k-1}                  îd from the previous tick, Park with θ̂
θ_obs = atan2(η̂β, η̂α)
x̂(0)  = (ψm, 0) + Lq·i(0)                         initial guess θ = 0, never reset
```

* **Timing.** `v*_{k-1}` is the αβ voltage the controller commanded at the previous tick. The
  carrier's valley and peak fall exactly on the ticks (`triangle_carrier` in `carrier_pwm.hvr`),
  so the volt-seconds applied over [t_{k-1}, t_k] are exactly `v*_{k-1}·Ts`, as long as |v| stays
  ≤ Vdc/√3.
* **Voltage limit.** The controller's voltage limit is exactly that linear limit, so the commanded
  voltage the observer integrates is always the applied one.
* **Resistive drop.** It uses the trapezoid of the two current samples.
* **Correction term.** It is explicit (forward Euler) with λ·Ts = 0.008.
* **Tick order.** The observer reads the controller's previous-tick output through the loop
  observer → controller → observer. Hover breaks that loop in declaration order (checked with a
  probe deck), and `sim.cpp` of the run has `main.afo` before `main.ctl` in
  `phase_clock_mcu`. So the observer sees the command still held from the previous tick, and the
  controller uses this tick's θ̂.
* **Validation.** In a shadow probe the observer ran passively on the encoder FOC. Its error at
  constant speed was −0.012° mean, 0.09° peak-to-peak. A half-tick or one-tick mispairing of v*
  and i would show up as a 0.6° or 1.2° offset at 1500 rpm.

### γ = 2.5e4 Wb⁻²s⁻¹ (λ = γ·ψm² = 245 rad/s)

* **Linearised error dynamics.** About the true flux, the error obeys `de/dt = −λ·(n·nᵀ)·e`, with
  n rotating at ωe.
* **Error poles.** In rotor coordinates the poles solve `s² + λ·s + ωe² = 0`:
  * The slowest rate is λ/2 when ωe > λ/2.
  * Below that it is ωe²/λ. A larger γ makes the angle converge more slowly at low speed.
* **Choice.** λ = 2·ωe at 300 rpm (ωe = 125.7 rad/s) makes the poles critically damped at the
  handover, with τ ≈ 8 ms. Above that speed the rate stays at λ/2 = 123 /s.
* **Checks.**
  * Shadow sweep on the encoder FOC at 300 rpm, from a 143° initial error. The time to reach
    |θ_obs error| < 1° was:

    | γ | 1e4 | 2.5e4 | 5e4 | 1e5 | 3e5 |
    |---|---|---|---|---|---|
    | time to < 1° | 137 ms | 124 ms | 163 ms | never (2.7°) | never (5.6°) |

    "Never" means the error was still at that value at 0.2 s.
  * A linearised ramp check found that at 1500 rpm/s, γ = 2.5e4 leaves 0.11° of a 30° initial
    error at 300 rpm, and γ = 5e4 leaves 1.4°.

## PLL

```
ε  = (η̂β·cos θ̂ − η̂α·sin θ̂)/|η̂| = sin(θ_obs − θ̂)
ω̂e = Kp·ε + Ki·Σε·Ts,   θ̂_{k+1} = wrap(θ̂_k + Ts·ω̂e,k),   ω̂m = ω̂e/p
```

* **Gains.** ωn = 2π·40 Hz = 251.3 rad/s and ζ = 1, so **Kp = 502.65 rad/s** and
  **Ki = 63165 rad/s²**.
* **Bandwidth.** The closed-loop −3 dB bandwidth is 2.48·ωn = **99 Hz**, 6× below the 600 Hz 6·fe
  at 1500 rpm. |H(600 Hz)| = 0.13 (−17.5 dB).
* **Ramp lag.** During a ramp the error is α_e/Ki:
  * 0.57° at 1500 rpm/s, predicted. The run shows −0.58°.
  * The observer angle itself has no lag: −0.01°.
* **Speed estimate.** ω̂m is the PLL's PI output, which drives θ̂. It is not filtered further.

## Controller (SensorlessFOC, in the deck)

* **Current PIs.**
  * Parallel PI, `u = Kp·e + I`, `I += Ts·Ki·e`. The integrator is kept in volts.
  * MATLAB rule at Ts = 1/30 kHz: BW = 2π·30000/25 = 7539.8 rad/s.
  * Kp_d = Ld·BW = **118.375**, Kp_q = Lq·BW = **148.535**, Ki = Rs·BW = **23373.45** on both axes.
* **Decoupling feed-forward.**
  * Closed loop only: `vd_ff = −ω̂e·Lq·iq`, `vq_ff = ω̂e·(Ld·id + ψm)`.
  * It uses ω̂e from the PLL and the **measured** currents in the θ̂ frame.
  * `ff_ref = 1` switches it to the references. That setting is not exercised.
  * It is off in alignment and I/f, because the frame there is not the rotor frame and the ψm
    term would point the wrong way.
* **Voltage-vector limit.**
  * |v_dq| ≤ v_max = M·Vdc/√3 = **178.979 V** (M = 1), applied to v = u + ff.
  * **`lim_mode = 0` (used): proportional**, i.e. the whole vector is scaled.
  * `lim_mode = 1`: d priority (vd clamped to ±v_max, vq limited to √(v_max² − vd²)). It
    compiles but was **not exercised** in any run.
  * In this run the limit is active only on 6 ticks, at the alignment angle jump. It never acts in
    I/f or closed loop.
  * So the limit and the anti-windup below are implemented but **not stress-tested** by the
    nominal run.
* **Current-PI anti-windup: clamping** (conditional integration). While the limit is active, an
  axis integrator is held when Ki·e has the same sign as that axis's unlimited output.
* **Speed PI.**
  * FOC_HCA form: `u = Kp·e + I`, clamp ±**6.5 A**, back-calculation
    `I += Ts·(Ki·e + Kb·(u_sat − u))` with Kb = **12.2** (the slx value), e = ω_ref − ω̂m.
  * Gains: see the next section.
* **MTPA.** `id = k − √(k² + iq²)`, k = ψm/(2(Lq − Ld)).

### Speed-loop gains: the FOC_HCA values do not work sensorless

FOC_HCA uses the symmetric optimum, a = 4, `Kp = J/(a·σ)`, `Ki = Kp/(a²·σ)` with
σ = 1/BW_i + Ts. That gives Kp = 2.10891 and Ki = 794.20.

* **Why it fails.**
  * The formula leaves out 1/Kt, so the real crossover is about 900 rad/s.
  * With the encoder that is fine. Sensorless, the 40 Hz PLL sits inside the loop.
  * A loop calculation (PI, current loop, one-tick delay, J, and the PLL transfer
    (Kp s + Ki)/(s² + Kp s + Ki)) gives **−5° phase margin**.
* **Checked in Hover.** These were scratch runs, read with the throwaway script
  `/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad/sensorless_run/ana2.py`
  (25–50 ms window min/max). The reproduction commands are under "Reproducing the variants".
  * *FOC_HCA gains + 40 Hz PLL.*
    * Limit cycle as soon as the loop closes: iq bangs between ±6.5 A.
    * The speed swings by ±5 rad/s at 0.5 s, growing to ±17 rad/s by 0.9 s, around the ramp, and the PLL error reaches ±7°.
  * *FOC_HCA gains + PLL at ωn = 1005 rad/s (−3 dB ≈ 400 Hz).*
    * Predicted phase margin 32°.
    * Unloaded it tracks: θ̂ error 0.04°.
    * Under the 3 N·m load it limit-cycles: iq −2…+6.6 A, speed −7…+5 rad/s, the voltage limit
      active on 15–28 % of the ticks.
    * That PLL also passes 6·fe at −6 dB, which would carry the stage-2 dead-time ripple straight
      into the speed loop.
* **Used here.** The same rule with 1/Kt included and the PLL counted in σ:
  * σ = 1/BW_i + Ts + 1/ωn,PLL = 0.1326 + 0.0333 + 3.979 ms = 4.145 ms.
  * Kt = 1.5·p·ψm = 0.594 N·m/A.
  * **Kp_s = J/(a·σ·Kt) = 0.14206 A·s/rad** and **Ki_s = Kp_s/(a²·σ) = 2.1430 A/rad**.
  * Crossover ≈ 65 rad/s, phase margin ≈ 75° (gain margin 37 dB).
  * This is close to the encoder FOC's own 0.1727 / 6.108.
* **Cost of the slower loop.** The 3 N·m load (50 ms raised cosine) pulls the speed down by
  23 rad/s (−223 rpm), and it is back within ±0.5 rad/s after 0.26 s.

## Start-up and handover

| mode | time in the sim | firmware | what |
|---|---|---|---|
| 0 | 0 – 0.15 s | 0.5 s | Align 1: d-axis current PI at θ = −90°. id_ref ramps 0 → I_ALIGN = 3 A over 20 ms. |
| 1 | 0.15 – 0.30 s | 1.5 s | Align 2: the same at θ = 0 (angle step). |
| 2 | 0.30 – 0.50 s | | I/f: I_IF = 3 A on the q axis of the open-loop angle θ_f. |
| 3 | from 0.50 s | | Closed loop on θ̂, ω̂. |

* **Alignment.**
  * The times are shortened for run cost; the firmware uses 0.5 s and 1.5 s.
  * **`align_q_open = 1`: vq = 0 during alignment** (only the d axis is regulated).
  * The short-circuited q winding then damps the rotor swing electrically. A hand estimate gives
    ζ ≈ 0.3, from D ≈ 1.5·p²·ψm²/Rs against K = 1.5·p²·ψm·I_ALIGN; it was not measured. Without
    it nothing damps the swing, because B = 50 µN·m·s/rad gives ζ ≈ 2.5e-4.
  * Over the last 50 ms of each step, from θe(0) = 143°, the rotor angle minus the target was:

    | | end of align 1 | end of align 2 | at the handover |
    |---|---|---|---|
    | `align_q_open = 1` (used) | −24…+10° | −10…+6° | ω − ω_ref −2.8…+3.1 rad/s |
    | `align_q_open = 0` (scratch probe, both axes regulated) | −120…+8° | −171…+174°: the rotor swings through full turns | ω − ω_ref −48…−28 rad/s: I/f has lost synchronism |

  * A real shaft has more friction, but this should be decided for the firmware.
* **I/f.**
  * θ_f starts at −90°, so its q axis lies on the 0° alignment axis and the vector does not jump.
  * θ_f advances at p·ω_ref, and ω_ref is the speed ramp: **1500 rpm/s** (157.08 rad/s²) from 0.30 s.
  * The current-PI integrators are rotated into the θ_f frame at the switch.
  * With 3 A the rotor settles about 4° behind the vector, so the current is almost all rotor id.
  * I/f has no damping. The rotor oscillates about its equilibrium at about 10–12 Hz: ω − ω_ref
    swings by ±3 rad/s and Te by about ±0.3 N·m. This is visible in the figures.
  * The ramp rate is limited by the observer, not by torque. At low speed it converges at rate
    ωe²/λ. At 3000 rpm/s, 300 rpm comes after only 0.1 s, and the linearised check leaves about 2°
    there.
* **Handover.** It happens on the first tick with ω_ref ≥ **N_HANDOVER_RPM = 300 rpm** (t = 0.500 s).
  * Δ = θ_f − θ̂.
  * References, measurements and both current-PI integrators are rotated by Δ into the θ̂ frame.
    This is exact because the integrators are in volts and Ki_d = Ki_q.
  * The feed-forward that switches on is subtracted from the integrators.
  * Result: the αβ current reference and the αβ voltage are continuous.
  * The speed-PI integrator is set so its output equals **iq_h = I_IF·cos Δ**: the q component of
    the I/f current vector in the θ̂ frame. That is the I/f iq in the frame the speed loop now
    works in.
  * id blends from id_h = −I_IF·sin Δ to MTPA over **T_HANDOVER_S = 50 ms** (raised cosine).
  * ω_ref keeps ramping.
  * The firmware note says "initialise the speed-PI integrator from the I/f iq". Taken literally
    as the open-loop-frame iq = I_IF = 3 A, that would be a 15× torque step: Δ = −86°, so the
    rotor-frame iq is only 0.2 A.
* **Handover result.**

  | quantity | value |
  |---|---|
  | Δ | −86.19° (load angle 3.8°) |
  | θ̂ error on the switching tick | −0.015° |
  | v_αβ step on the switching tick | 0.195 V (the normal tick-to-tick change is 0.08 V) |
  | |i_s| peak in the next 100 ms | 3.007 A, i.e. +7 mA over I_IF |
  | true iq | 0.193 → 0.216 A over 1 ms |
  | Te | stays within 0.10–0.29 N·m |

  * There is no current or torque spike.
  * The speed is below ω_ref at the switch (−3.5 rad/s) because of the I/f oscillation in
    progress, not because of the switch. The closed loop removes it and holds |ω − ω_ref| < 0.5
    rad/s from 0.63 s.
  * This is one oscillation phase and one θe(0); in this run the oscillation did not disturb the
    handover.
  * The handover is triggered by speed (ω_ref ≥ 300 rpm), **not gated on observer lock**. A gate
    such as |ε| small for N ms would make it robust to slow convergence.

## Results (nominal parameters; full output in `metrics.txt`)

The steady-state window is 1.75–1.95 s (1500 rpm, 3 N·m, fe = 100 Hz). Errors are taken at the
tick, against the true angle.

| | θ̂ (PLL, used by the controller) | θ_obs (observer) |
|---|---|---|
| mean | +0.85 m° | +1.30 m° |
| peak-to-peak | 2.28 m° | 0.73 m° |
| 6·fe (600 Hz) amplitude | 0.005 m° | 0.080 m° |

* **Speed estimate ω̂m − ω, steady state.** Mean −0.015 mrad/s, peak-to-peak 1.34 mrad/s, std
  0.37 mrad/s.
* **Speed estimate ω̂m − ω, transients.**
  * Speed ramp: +0.003 rad/s.
  * Ramp end and load: −0.63 … +0.48 rad/s.
  * I/f: −0.69 … +0.13 rad/s.
* **No 6·fe source.** The ideal bridge and sinusoidal EMF give no physical 6·fe; the residuals are
  numerical. Stage 2 (dead time) is where this metric matters.
* **Angle error over the run.**
  * Speed ramp: −0.58° (the α_e/Ki lag).
  * Load transient: max 2.74°.
  * After the handover: max 2.74° for θ̂, 0.19° for θ_obs.
* **Convergence from t = 0.** The rotor starts at 143°; the observer's initial guess is 0°.
  * The flux angle cannot be observed at standstill:
    * end of align 1: 34° error;
    * end of align 2: 15° error.
  * During I/f:
    * |θ̂ error| < 5° from 406 ms (131 rpm);
    * < 2° from 429 ms (182 rpm);
    * < 1° from 438 ms (211 rpm).
    * These hold until the load. The load transient alone breaks the < 2° and < 1° bands.
  * Observer alone: < 1° from 452 ms (254 rpm), permanently.
  * At the handover the error is 0.07°.
* **Speed loop.**
  * Ramp-end overshoot +1.18 %.
  * Load dip −23.4 rad/s.
  * Steady state within −0.004 rad/s of ω_ref (still settling with Ti = 66 ms).
* **Observer monitor** (closed loop). |η̂|/ψa_ref stays within 0.996–1.007 and |ε| ≤ 0.045. The
  flag never set.

## Firmware tuning block

These are the values used in this run. **sim** marks an item the simulation shortened or added.

```
// ── Observer (ActiveFluxObserverPLL) ──────────────────────────────────────
RS_HAT          3.1        Ohm
LD_HAT          15.7e-3    H
LQ_HAT          19.7e-3    H
PSIM_HAT        0.099      Wb
OBS_GAMMA       2.5e4      1/(Wb²·s)    λ = γ·ψm² = 245 rad/s
OBS_X0          (PSIM_HAT, 0) + LQ_HAT·i_αβ(0)          initial guess θ = 0
// inputs: i_abc sampled at the PWM peak/valley ISR (30 kHz), v*_αβ of the PREVIOUS ISR (post-limit)
// ── PLL ──────────────────────────────────────────────────────────────────
PLL_KP          502.6548   rad/s        (2·ζ·ωn, ωn = 2π·40 Hz, ζ = 1)
PLL_KI          63165.47   rad/s²       (ωn²)
// ω̂e = PLL_KP·ε + Σ PLL_KI·ε·Ts ; θ̂ += Ts·ω̂e ; ω̂m = ω̂e/4 ; ε = cross(η̂, e^{jθ̂})/|η̂|
// ── Observer-lost monitor (closed loop only) ─────────────────────────────
OBS_FLUX_LO     0.5        × ψa_ref
OBS_FLUX_HI     1.5        × ψa_ref
OBS_EPS_LIM     0.5        |sin(θ_obs − θ̂)|
OBS_T_PERSIST   0.020      s
// ── Current loop (Ts = 1/30 kHz) ─────────────────────────────────────────
KP_D            118.375    V/A
KP_Q            148.535    V/A
KI_D = KI_Q     23373.45   V/(A·s)      integrator in volts, forward Euler
V_MAX           178.979    V            M·Vdc/√3, M = 1, Vdc = 310
LIMIT_MODE      proportional (vector scaling); d-priority available (lim_mode = 1)
ANTI_WINDUP     clamping: hold axis integrator if limited and Ki·e·v_unlim > 0
DECOUPLING      closed loop only, ω̂e, measured id/iq in the θ̂ frame
// ── Speed loop ───────────────────────────────────────────────────────────
KP_S            0.14206    A·s/rad      SO a = 4, σ = 1/BW_i + Ts + 1/ωn_PLL, incl. 1/Kt
KI_S            2.1430     A/rad
KB_S            12.2       1/s          back-calculation
I_MAX           6.5        A
SPEED_RAMP      157.08     rad/s²       (1500 rpm/s), also drives the I/f frequency
// ── Start-up ─────────────────────────────────────────────────────────────
I_ALIGN         3.0        A            ramp 0 → I_ALIGN in 20 ms (sim)
T_ALIGN1        0.5 s at −90° (sim 0.15 s)
T_ALIGN2        1.5 s at 0°   (sim 0.15 s)
ALIGN_Q_OPEN    1          vq = 0 during alignment (sim: damping; decide for HW)
I_IF            3.0        A            on q of θ_f; θ_f(0) = −90°, dθ_f/dt = p·ω_ref
N_HANDOVER_RPM  300        rpm          (ω_ref ≥ this)
T_HANDOVER_S    0.050      s            id blend id_h → MTPA (raised cosine)
HANDOVER        rotate refs + current-PI integrators by Δ = θ_f − θ̂, subtract FF,
                speed-PI integrator = I_IF·cos Δ − KP_S·(ω_ref − ω̂m)
```

## Firmware mapping and open points

1. **Speed-PI gains.** FOC_HCA's symmetric-optimum values are unstable with this PLL; see above.
   * The firmware should use the PLL-aware values, or another rule that keeps the speed crossover
     well below ωn,PLL.
   * Raising the PLL bandwidth instead would conflict with rejecting 6·fe in stage 2.
2. **Alignment q axis.** `align_q_open` must be decided. With both axes current-regulated
   (`align_q_open = 0`) and little shaft friction, the alignment swing does not decay.
3. **Voltage-limit strategy.** Proportional is used. With the ideal bridge and these speeds, the
   limit only matters at the alignment angle step, so the choice is open for field weakening.
4. **Feed-forward source.** Measured currents are used (`ff_ref = 0`); references are one
   parameter away.
5. **Handover initialisation.** The speed-PI integrator is initialised from the I/f current
   expressed in θ̂ (= I_IF·cos Δ), not from the raw I/f-frame iq. See "Start-up and handover".
6. **I/f damping.** The I/f oscillation (±3 rad/s at about 10–12 Hz) is undamped. A slower ramp, a
   larger I_IF, or a damping term would reduce it. It did not disturb the handover in this run,
   which covers one oscillation phase.
7. **Ideal sensing.** The phase currents are taken ideally at the PWM peak/valley, with no offset,
   gain error, quantisation or filter.
8. **Run cost.** About 75 s and 1.8 M steps, a little over the 20–60 s target. The slow I/f ramp
   (observer convergence) and the slow speed loop (load recovery) set the 1.95 s timeline.

## Reproducing the variants (scratch only)

Each variant is the deck with one or two template values changed and a shorter `.tran`. Run it
from its own scratch directory, with a copy of `observer/` beside the edited deck:

```sh
SIMS=/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-3faz/hover_simulations
V=<scratch dir>; mkdir -p $V && cd $V && cp -r $SIMS/FOC_enkodersiz/observer .
# FOC_HCA speed gains + 40 Hz PLL (limit cycle), 0.9 s:
sed -e 's/.tran(0, 1950m, 2u);/.tran(0, 900m, 2u);/' \
    -e 's/Kp_s=0.14206, Ki_s=2.1430,/Kp_s=2.10891, Ki_s=794.1972,/' \
    $SIMS/FOC_enkodersiz/foc_enkodersiz.hvr > deck.hvr
# FOC_HCA speed gains + PLL ωn = 1005 rad/s (stable unloaded, limit cycle under load), full length:
sed -e 's/Kp_s=0.14206, Ki_s=2.1430,/Kp_s=2.10891, Ki_s=794.1972,/' \
    -e 's/4, 2.5e4, 502.6548, 63165.47>/4, 2.5e4, 2010.6193, 1010647.6>/' \
    $SIMS/FOC_enkodersiz/foc_enkodersiz.hvr > deck.hvr
# both axes regulated during alignment, 0.6 s:
sed -e 's/.tran(0, 1950m, 2u);/.tran(0, 600m, 2u);/' -e 's/align_q_open=1,/align_q_open=0,/' \
    $SIMS/FOC_enkodersiz/foc_enkodersiz.hvr > deck.hvr
$SIMS/hover_v0.9.0/hover deck.hvr
```

The γ sweep ran on a shadow copy of `../FOC/foc.hvr`. There, the observer listened passively
through a unit delay on v*, and control stayed on the true angle. Its generator is
`/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad/sensorless_run/shadow/gen.py`
(usage: `python3 gen.py <γ> <ω_final> <t_end>`).
