# firmware_vf: our IGBT inverter + firmware V/f (Hover)

This model is the open-loop V/f mode of our STM32 firmware
(`CONTROL_TYPE_OPENLOOP` in `Core/Src/main.c`), driving our own IGBT inverter:
a 310 V bus, the 15 kHz TIM8 carrier, 2 µs dead time, and the control ISR at
30 kHz. The motor is the IPMSM used in FOC_HCA. The aim was steady-state
harmonic and loss metrics at 1500 rpm and 3 N·m, so that the results can be
compared with FOC_HCA.

The files in `../` (`pmsm_open_loop.hvr` and the rest) are an obsolete earlier
model, made for an ABB drive that is no longer part of the setup. They are not
used here and were left untouched.

## Summary of the findings

1. **It does not start (deck A).** The firmware runs exactly as written, but
   the dead-time voltage band swallows both V_ALIGN = 10 V and the low-speed
   V/f voltage.
   * On the DC alignment vector, the dead time takes (4/3)·9.3 = 12.4 V from
     phase A. The current stays at 0.6 mA and the rotor does not align.
   * Current only appears once the commanded amplitude leaves the band. That
     happens at t = 0.99 s, with the reference at 276 rpm and V at 11.55 V.
     By then the rotor is at rest and cannot pull in.
   * The same deck with `DeadTime<0>` aligns at 3.22 A and follows the ramp
     with δ ≈ 3°.
2. **No steady state at 1500 rpm under load (decks B).** For these decks a
   dyno brings the rotor to speed and is then released. The pure V/f drive
   **hunts**: the speed and the load angle δ oscillate, and the oscillation
   grows. The frequency is about 5 Hz at no load and 9–10 Hz under load. Pole
   slip (δ > 180°) happens at every load tried:

   | Deck | Load | Slip at | T_load at slip |
   |---|---|---|---|
   | `openloop_fw_ss_3Nm.hvr` | 3 N·m, 50 ms ramp (the requested point) | 0.803 s | 3.00 N·m (during the ramp) |
   | `openloop_fw_ss_1Nm.hvr` | 1 N·m, 50 ms ramp | 1.061 s | 1.00 N·m |
   | `openloop_fw_ss_rampa.hvr` | 0 → 2 N·m over 2 s | 1.801 s | **1.08 N·m** |
   | `openloop_fw_ss_0Nm.hvr` | none | 3.048 s | 0 (the hunting alone) |

   * Static pull-out torque, from the fundamental model in
     `analysis/pullout.py`: 2.42 N·m without dead time and ≈ 1.74 N·m with it.
     The hunting swing makes the rotor slip well below that.
   * The V/f law commands 60.5 V at 1500 rpm. For 3 N·m:
     * The static pull-out first reaches 3 N·m at 71 V without dead time and
       82 V with it (`analysis/pullout.py`). That is the stall edge
       (δ ≈ 90°), not an operating point.
     * FOC's MTPA point needs about 93 V, plus about 12 V for the dead time.
3. **The cause of the hunting is the V/f law itself, not the dead time.** Two
   scratch-only twins with `DeadTime<0>` show this:
   * At 0 N·m the swing still grows, from 8 to 58 rpm p-p between 0.8 and
     2.4 s. That is a growth rate of 1.33 s⁻¹ at 13.9 Hz.
   * The linearised averaged model (`analysis/small_signal.py`, no dead time)
     predicts +1.32 s⁻¹ at 13.95 Hz. The agreement shows that the hunting is
     physical, not numerical.
   * At 1 N·m the twin still slips, at about 1.8 s instead of 1.06 s.
   * With the 2 µs dead time, the measured growth at 0 N·m is 1.71 s⁻¹
     (22 → 536 rpm p-p over about 2 s).
   * The dead-time band lowers the hunting frequency, to 5 Hz at no load and
     9–10 Hz under load, and it lowers the slip torque.
   * The averaged model's +5 s⁻¹ with dead time comes from a crude
     constant-voltage dead-time model and is not borne out.
   * The firmware's V/f has no stabilising feedback: no current or power term
     acts on the frequency or the voltage.
4. **Dead-time check.**
   * At 1 N·m, before the slip, the per-period fundamental is
     ΔV1 = V_applied − V_commanded = 11.73 V (10.8–12.0 V), at
     −177.7° to the current.
   * Theory: (4/π)·Vdc·td·fsw = (4/π)·9.3 V = **11.84 V, opposing the
     current**.
   * The applied fundamental there is 49.2 V against the 60.5 V commanded.
   * At light load, ΔV1 is smaller, because the current is often inside the
     ripple band: 0.84 V at 0 N·m, 5.7–7.9 V at 0.25–0.75 N·m.
5. **Loss effect.**
   * The low-order harmonics (5, 7, 11, 13, …) are not where the extra
     copper loss is. P_cu(2..40) is ≤ 0.06 % of the copper loss in every
     V/f window, and 0.003 % in FOC.
   * In the quasi-static V/f windows about **57 % of the copper loss is in
     inter-harmonic and side-band current** (the hunting), on top of the
     fundamental. At ≈ 0.75 N·m that is 52.9 W out of 92.9 W.
   * The current per torque is 3.1–4.2 A/(N·m) for V/f, against 1.65 A/(N·m)
     for FOC.
   * At the same torque, FOC's copper loss would be 1.5·Rs·(1.652·T)².
     V/f's measured loss is a multiple of that:

     | Load | V/f copper loss | FOC at the same torque | Ratio |
     |---|---|---|---|
     | ≈ 0.25 N·m | 8.5 W | 0.88 W | 9.6× |
     | ≈ 0.50 N·m | 24.1 W | 3.0 W | 8.0× |
     | ≈ 0.75 N·m | 92.9 W | 6.4 W | 14.6× |

     Copper loss grows as T², so W/(N·m) understates the gap.

These are results **of this model**:
* The bridge has a hard dead time of exactly 2.00 µs, Coss = 0, a 10 mΩ
  switch and a 0.8 V diode.
* There are no IGBT turn-on or turn-off delays.
* The motor has no iron loss, no load damping and no cogging.

The repository history says "working open loop", so see
[Open points](#open-points) for how hardware could differ.

## Files

| File | What it is |
|---|---|
| `model/vf_drive.hvr` | Shared modules: `FirmwareVf` (the firmware mirror), `LoadRamp`, `Monitor` (δ, w_dev), `DynoProfile` + `Dyno` (test-bench speed source behind a clutch), `BusAndPhaseProbe` (DC link ammeter, phase-to-neutral voltages), `Drive`. |
| `openloop_fw.hvr` | **Deck A**: start from standstill, firmware only, the requested scenario (1500 rpm, then 3 N·m). It stops at 1.6 s, see below. |
| `openloop_fw_ss_3Nm.hvr` | Deck B, 3 N·m (the requested load), dyno start. |
| `openloop_fw_ss_1Nm.hvr` | Deck B, 1 N·m. |
| `openloop_fw_ss_0Nm.hvr` | Deck B, no load, 4 s (hunting growth). |
| `openloop_fw_ss_rampa.hvr` | Deck B, slow load ramp 0 → 2 N·m over 2 s (slip torque, quasi-static points). |
| `plot.py` | Metrics (same definitions as `FOC_HCA/plot.py` and `FOC_HCA_varyant2/plot.py`) and the PNGs. Labels are in Turkish. |
| `metrics.txt` | `plot.py` console output for the runs below. |
| `fw_vf_baslatma.png` | Deck A: speed, phase currents (with the dead-time-free twin), commanded amplitude against the dead-time band, δ. |
| `fw_vf_hiz_tork.png` | All B decks up to 30 ms after the slip: speed, torque and load, δ. |
| `fw_vf_avlanma.png` | Hunting: 0 N·m over 3 s and the slow load ramp; per-period Î1. |
| `fw_vf_faz_akimi.png` | Phase currents over 3 periods: V/f at 0 N·m, V/f at ≈ 0.75 N·m, FOC (HCA off) at 3 N·m. |
| `fw_vf_fft.png` | Phase-A FFT to 2.5 kHz, harmonic bars, all bins, 6k±1 markers. |
| `fw_vf_kayip.png` | Copper-loss breakdown (fundamental / inter-harmonic / harmonic 2..40 / PWM band) and inverter loss, V/f vs FOC. |
| `fw_vf_genel.png` | Overview of the slow-ramp run up to the slip: speed, δ, dq currents, torque, bus power. |
| `analysis/small_signal.py`, `analysis/pullout.py`, `analysis/startup_ode.py` | Averaged dq model: equilibrium, eigenvalues and static pull-out of the firmware V/f law (with and without a fundamental dead-time model), the voltage at which pull-out reaches 3 N·m, and a time-domain start-up used to choose the deck-A ramp rate. |

## Firmware → model mapping

The `Core/` sources were read only. Only the open-loop parts were used.

| Firmware (`Core/Src/main.c`) | Model (`model/vf_drive.hvr`) |
|---|---|
| ADC-triggered ISR at every TIM8 update event (center-aligned mode 3, RCR = 0: peak and valley), `CONTROL_RATE = 2·SWITCH_RATE` | `FirmwareVf` clocked on `.clock(mcu, 33.333333333333333u)`. Tick 0 is at t = 0, the carrier valley. |
| `motor_step()`: ALIGN → RAMP/RUN. `state_time_s += CONTROL_DT`; at `≥ T_ALIGN_S` the tick still aligns, `speed_applied = 0`, `ramp_reanchor = true` | Same, with `state int st` and `state_time_s`. The controller sees the state at the start of the tick. |
| `ramp_step()`: `anchor ± rate·(ticks·CONTROL_DT)`, snaps onto the target, RUN when `spd == target` | Same (anchor, tick counter, snap). Target and rate never change in a deck. |
| `Execute_OpenLoop_Control()`, ALIGN: `ol_ctrl_theta = 0`; θ = `THETA_ALIGN1` (−π/2) while `ol_align_ticks < T_ALIGN1_TICKS = (uint32)(T_ALIGN1_S·rate + 0.5)`, else 0; Vd = `V_ALIGN`, Vq = 0 | Same: `lround(t_align1/dt)`, Vd = 10 V. |
| RAMP/RUN: `ω = spd·RPM_TO_RAD_S`, `θ += POLE_PAIRS·ω·CONTROL_DT`, wrap to [0, 2π) | Same. An unwrapped copy is kept for the δ monitor only. |
| `v_amp = K_VF·|ωe| + V_BOOST`, `≤ V_MAX`; Vd = 0, Vq = v_amp | Same: 0.0955, 0.5 V, 300 V. |
| `svpwm_write()`: inverse Park, inverse Clarke, min-max zero sequence `−(max+min)/2`, `m = (ref + off)·MODULATION_INDEX/(VDC/2)` | Same: M = 1.0, VDC = 310. |
| `leg_compare()`: clamp to ±1, `CCR = (uint32)((ARR/2)·(1 + m))` | Same: clamp, `floor(5666/2·(1+m))`. The comparator level is `2·CCR/ARR − 1`, because with PWM mode 1 up/down the duty is CCR/ARR. |
| TIM8 CCR preload (`HAL_TIM_PWM_ConfigChannel` sets OCxPE): the CCR written in ISR k is loaded at the next update event | The compare computed in tick k is output in tick k+1. Measured: CCR phasor = controller phasor −1.20° = −ωe·T. |
| TIM8 up/down counter compared with the CCRs | `Spwm3<15k>`, a plain comparator. Its carrier is −1 at t = 0, and output is high when `m > carrier`, which matches CNT < CCR. |
| BDTR `DeadTime = 149`, `CKD = DIV2` → (64+21)·2·t_DTS = 170 × 11.76 ns = 2.00 µs | `DeadTime<2u>` on each leg, unclocked, as in FOC_HCA. |
| IGBT bridge, 310 V | `SwitchedThreePhaseBridge<>` (Ron 10 mΩ, diode Vf 0.8 V, Coss 0) + 310 V source with an ammeter. |
| Motor | `IPMSM<3.1, 15.7m, 19.7m, 99m, 4, 1.4e-3, 50u, 0>` (Rs, Ld, Lq, ψm, p, J, B, θ0). |

### Not mirrored, or simplified

* **Spwm3 instead of Spwm3MinMax.** The firmware already adds the zero
  sequence and clamps, and the timer is a plain comparator. `Spwm3MinMax`
  would recompute `−(max+min)/2` from the clamped and quantised compares,
  which is not what TIM8 does. In the linear region it would add only ≤ ½ LSB.
* **Arithmetic.** The model uses double precision; the firmware uses float32.
  The firmware's float θ accumulator has about 5e-7 rad resolution near 2π
  against a 0.021 rad step at 1500 rpm, which is negligible.
* **Tick timing.**
  * The firmware uses `CONTROL_DT = 1/(2·170 MHz/(2·5667)) = 33.335 µs`.
  * A center-aligned period is 2·ARR = 11332 counts, so the real tick is
    5666/170 MHz = 33.329 µs.
  * On hardware the electrical frequency therefore runs 0.018 % fast:
    1500.27 rpm for a 1500 rpm command.
  * The model uses exactly 1/30 kHz for both, so it shows no such offset.
* **Firmware state not modelled.** STOPPING/STOPPED/FAULT, MOE handling,
  offset calibration, overcurrent trip (25 A, never reached), telemetry and
  `Control_Reset` (the model starts in ALIGN with zeroed state). The ADC
  current samples are not modelled either, since open loop does not use them.
* **Before the first tick output (0–33 µs).** The model drives 50 % duty on
  every leg; the firmware has MOE off.
* **Bridge.** Ron 10 mΩ, as in FOC_HCA, not an IGBT Vce(sat). There are no
  switching delays.

## Timeline (compressed)

The firmware's own timing takes 2 s of alignment plus 75 s of ramp at the
default 20 rpm/s. That is far too long to simulate at a 2 µs step, so it is
compressed. **The 1500 rpm operating point is what matters.**

**Deck A** (`openloop_fw.hvr`, start from standstill, firmware only):

| Phase | Model | Firmware default |
|---|---|---|
| ALIGN step 1, θ = −90°, Vd = 10 V | 0 – 0.1 s | 0.5 s |
| ALIGN step 2, θ = 0, Vd = 10 V | 0.1 – 0.3 s | 1.5 s |
| RAMP 0 → 1500 rpm | 400 rpm/s, would reach 1500 rpm at 4.05 s | 20 rpm/s, 75 s |
| 3 N·m load, raised cosine | 4.25 – 4.30 s, never reached | — |
| End of run | **1.6 s** (reference 520 rpm) | — |

Why these values:
* The 0.1 s / 0.2 s steps are enough. With an ideal inverter the rotor
  settles in about 0.25 s: 3.2 A gives a stiffness with f_n ≈ 12 Hz,
  ζ ≈ 0.35.
* **400 rpm/s is about the fastest ramp this V/f law can follow at all.**
  * With V_BOOST = 0.5 V and K_VF ≈ ψm, the pull-out torque below 100 rpm is
    only about 0.08 N·m, even with an ideal inverter.
  * J·α at 400 rpm/s is 0.059 N·m.
  * The averaged model (`analysis/startup_ode.py`) loses the rotor at
    ≥ 1500 rpm/s even without dead time, so a faster ramp would add a failure
    the firmware does not have.
* The run stops at 1.6 s because the start has clearly failed by then.
  Continuing to the load phase would only show the **active** load torque (a
  current source on the shaft) spinning the stalled rotor backwards.

**Decks B** (`openloop_fw_ss_*.hvr`, dyno start):

| Phase | Time |
|---|---|
| ALIGN (as A; no current flows) | 0 – 0.3 s |
| RAMP 0 → 1500 rpm at 5000 rpm/s. A stiff speed-controlled dyno, behind a clutch, follows the same ramp from the end of ALIGN, so δ stays ≈ 1°. | 0.3 – 0.6 s |
| Dyno declutched; from here only the V/f drive holds the shaft | 0.70 s |
| Load: 3 or 1 N·m over 50 ms (raised cosine, as FOC_HCA), or 0 → 2 N·m over 2 s | from 0.75 s |
| End | 0.9 s (3 N·m), 1.1 s (1 N·m), 3.0 s (ramp), 4.0 s (0 N·m) |

The dyno is test-bench equipment, not part of the firmware. The control law
is unchanged. It is needed only because the firmware cannot start the motor
through the dead time (finding 1).

## How to run

Run each deck from its own scratch directory. Hover writes `sim.cpp`, `sim`
and `simulation_output.csv` into the current directory.

```sh
SIMS=/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-3faz/hover_simulations
D=$SIMS/open_loop/firmware_vf
RUN=/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad/openloop_fw_run
mkdir -p $RUN/A $RUN/ss_0Nm $RUN/ss_1Nm $RUN/ss_3Nm $RUN/ss_rampa
(cd $RUN/A && $SIMS/hover_v0.9.0/hover $D/openloop_fw.hvr) &
for n in 0Nm 1Nm 3Nm rampa; do
  (cd $RUN/ss_$n && $SIMS/hover_v0.9.0/hover $D/openloop_fw_ss_$n.hvr) &
done
wait
# optional: the deck-A twin without dead time (diagnostic only, for --a-td0)
mkdir -p $RUN/A_td0 && sed -e "s|from \"./model\"|from \"$D/model\"|" \
  -e "s/50m,   2u,    0,   0>/50m,   0,     0,   0>/" $D/openloop_fw.hvr > $RUN/A_td0/a_td0.hvr
(cd $RUN/A_td0 && $SIMS/hover_v0.9.0/hover a_td0.hvr)
cd $RUN && python3 $D/plot.py --a A/simulation_output.csv --a-td0 A_td0/simulation_output.csv \
  --ss0 ss_0Nm/simulation_output.csv --ss1 ss_1Nm/simulation_output.csv \
  --ss3 ss_3Nm/simulation_output.csv --rampa ss_rampa/simulation_output.csv \
  --foc-off ../foc_hca_run/off/simulation_output.csv --foc-on ../foc_hca_run/on/simulation_output.csv \
  --v2-metrics $SIMS/FOC_HCA_varyant2/metrics.txt
```

Notes on the command:
* `--a-td0` is optional; leave it out to skip the twin.
* `plot.py` needs numpy, pandas and matplotlib. It takes about 1 minute.

Run cost (simulation wall time; the runs were made 4–5 at a time in parallel):

| Deck | Steps | Wall time | CSV |
|---|---|---|---|
| A, 1.6 s | 3.78 M | 206 s | 0.72 GB |
| 0 N·m, 4 s | 5.79 M | 359 s | 1.6 GB |
| 0 → 2 N·m ramp, 3 s | 4.63 M | 298 s | 1.3 GB |
| 1 N·m, 1.1 s | 2.11 M | 150 s | 0.56 GB |
| 3 N·m, 0.9 s | 1.86 M | 150 s | 0.50 GB |

The near-zero current in the dead-time band makes the diodes commutate
often, so these decks take more steps per simulated second than FOC_HCA
(1.2 M steps/s, 46 s for 0.7 s).

## Results

All numbers are from `metrics.txt`.
* Fundamental fe = 100 Hz, 1 MHz grid, amplitude 2|Y|/N.
* THD definitions are as in FOC_HCA_varyant2: THD(3..13), THD(2..40), and
  THD(≤2 kHz) = harmonics 2..20.
* "All bins ≤ 2 kHz" also counts the inter-harmonic and hunting side-band
  bins.

### Deck A (start from standstill)

| Interval | max \|i\| | Rotor |
|---|---|---|
| ALIGN step 1 (θ = −90°) | 0.62 mA | −0.21 … 0 rpm |
| ALIGN step 2 (θ = 0) | 0.62 mA | −0.2 rpm |
| RAMP 0.3–0.85 s (V = 0.5 → 9.3 V) | 0.62 mA | ≈ 0 |
| RAMP 0.85–1.6 s | 2.31 A | rocks ±43 rpm, mean +3 rpm |

* The current first exceeds 0.1 A at t = 0.991 s (reference 276 rpm,
  V = 11.55 V).
* Dead-time-free twin: i_d = 3.224 A at the end of ALIGN (V_ALIGN/Rs =
  3.226 A), and 500.0 rpm at 1.6 s with δ = 2.9…3.3°.

### Decks B: hunting and slip

Speed p-p per 0.1 s slice after the release:

| Deck | Speed p-p per 0.1 s slice [rpm] |
|---|---|
| 0 N·m | 10 20 14 26 14 12 30 23 35 34 43 45 54 70 90 104 135 173 244 300 367 466 536 → slip at 3.05 s |
| 0 → 2 N·m ramp | 10 20 39 58 82 112 148 191 244 234 459 → slip at 1.80 s (1.08 N·m) |
| 1 N·m | 76 185 246 251 → slip at 1.06 s |
| 3 N·m | 360 → slip at 0.80 s |

* Hunting frequency:
  * 0 N·m: 5.0 Hz over 0.9–1.9 s, rising as the swing grows (about 9 Hz near
    2.5 s).
  * Under load: 9–10 Hz.
  * Without dead time: 13.9 Hz, the linear-model value.
  * The dead band makes the swing nonlinear.
* Growth rate (ln of the speed p-p): 1.71 s⁻¹ at 0 N·m; 1.33 s⁻¹ in the
  dead-time-free twin.
* The current flows in bursts, once per hunting cycle (`fw_vf_avlanma.png`).
  In between, |V − E| stays inside the dead-time band and the current is
  ripple only.

### Metrics, V/f (quasi-static) vs FOC_HCA (steady state, 3 N·m)

**There is no V/f steady state at 3 N·m.** The V/f columns are
quasi-static:
* 0 N·m: the 1.50–1.90 s window, 40 periods ≈ 2 hunting cycles. The
  preceding window, 1.10–1.50 s, gives different numbers (Î1 0.042 vs
  0.10 A, speed p-p 30 vs 48 rpm), so this is not stationary.
* ≈ 0.25 / 0.50 / 0.75 N·m: 200 ms windows of the slow load ramp. Each
  holds about two hunting cycles: 10.5, 10.4 and 9.4 Hz, measured per window.

FOC columns:
* FOC HCA off and FOC HCA 5/7: computed with the same code from the
  FOC_HCA CSVs, window 0.6–0.7 s.
* Varyant 2: from `FOC_HCA_varyant2/metrics.txt`, since its CSV is not
  available. Another agent was updating that file; these values are its
  09:21 version. `plot.py` reads the file as it stands when it runs.

| | V/f 0 N·m | V/f ≈0.25 | V/f ≈0.50 | V/f ≈0.75 | FOC HCA off | FOC HCA 5/7 | FOC varyant 2 |
|---|---|---|---|---|---|---|---|
| T_em mean [N·m] | 0.003 | 0.264 | 0.489 | 0.708 | 3.008 | 3.008 | 3.008 |
| Î1 [A] | 0.102 | 0.886 | 1.501 | 2.950 | 4.968 | 4.968 | 4.968 |
| Î1/T [A/(N·m)] | — | 3.36 | 3.07 | 4.16 | 1.65 | 1.65 | 1.65 |
| Î5 / Î7 [mA] | 5.95 / 2.39 | 7.63 / 3.45 | 9.17 / 2.74 | 20.0 / 13.4 | 18.25 / 13.72 | 0.093 / 0.139 | 0.061 / 0.031 |
| Î11 / Î13 [mA] | 0.59 / 0.94 | 1.69 / 0.54 | 0.87 / 0.39 | 5.90 / 5.93 | 6.96 / 5.74 | 6.99 / 5.75 | 0.022 / 0.021 |
| Î17 / Î19 [mA] | 0.19 / 0.23 | 0.11 / 0.34 | 0.33 / 0.10 | 5.33 / 4.31 | 3.61 / 3.11 | 3.63 / 3.12 | 0.024 / 0.026 |
| Î23 / Î25 [mA] | 0.08 / 0.13 | 0.10 / 0.11 | 0.08 / 0.13 | 3.25 / 2.95 | 2.15 / 1.91 | 2.17 / 1.92 | 2.21 / 1.96 |
| THD(3..13) [%] | 6.45 | 0.98 | 0.65 | 1.41 | 0.494 | 0.182 | 0.002 |
| THD(2..40) [%] | 6.70 | 0.99 | 0.77 | 3.07 | 0.510 | 0.220 | 0.078 |
| THD(≤2 kHz) [%] | 6.69 | 0.99 | 0.77 | 3.04 | 0.504 | 0.206 | 0.014 |
| all bins ≤2 kHz [%] | 385 | 115 | 114 | 115 | 0.50 | 0.21 | — |
| P_cu fund. 1.5·Rs·Î1² [W] | 0.048 | 3.65 | 10.47 | 40.47 | 114.78 | 114.78 | 114.78 |
| P_cu harm. 2..40 [mW] | 0.215 | 0.358 | 0.628 | 38.1 | 2.98 | 0.555 | 0.070 |
| P_cu total Rs·mean(Σi²) [W] | 0.760 | 8.48 | 24.14 | 92.89 | 114.78 | 114.78 | — |
| — fundamental share [%] | 6.4 | 43.0 | 43.3 | 42.9 | 99.99 | 100.00 | — |
| — harmonic 2..40 share [%] | 0.030 | 0.004 | 0.003 | 0.055 | 0.0026 | 0.0005 | 0.0001 (of fund.) |
| — inter-harmonic / hunting share [%] | 93.3 | 57.0 | 56.7 | 57.0 | 0.000 | 0.000 | — |
| — PWM band (> 4.05 kHz) share [%] | 0.31 | 0.026 | 0.009 | 0.025 | 0.004 | 0.004 | — |
| P_cu / T [W/(N·m)] | — | 32.1 | 49.4 | 131 | 38.2 | 38.2 | — |
| FOC P_cu at the same T, 1.5·Rs·(1.652·T)² [W] | — | 0.88 | 3.03 | 6.37 | 114.78 | 114.78 | — |
| V/f P_cu / FOC at the same T | — | 9.6× | 8.0× | 14.6× | 1 | 1 | — |
| Hunting frequency [Hz] | 5.4 | 10.5 | 10.4 | 9.4 | — | — | — |
| P_em = T·ω [W] | 0.53 | 41.6 | 77.0 | 109.4 | 472.5 | 472.5 | — |
| Bus power [W] | 1.70 | 50.7 | 102.1 | 208.3 | — | — | — |
| Inverter loss (bus − motor input) [W] | 0.49 | 0.36 | 0.35 | 1.26 | — | — | — |
| Torque p-p / std, 30 kHz samples [mN·m] | 563 / 97 | 1025 / 334 | 1586 / 564 | 2091 / 729 | 9.1 / 2.8 | 3.3 / 0.79 | 1.3 / 0.21 |
| Torque 6·fe / 12·fe [mN·m] | 5.29 / 0.78 | 4.13 / 0.97 | 7.03 / 0.73 | 8.30 / 1.76 | 3.77 / 0.98 | 0.004 / 0.99 | 0.003 / 0.003 |
| Speed p-p / std [rpm] | 48 / 16.4 | 112 / 31.7 | 191 / 55.6 | 274 / 77.4 | 0.016 / 0.0049 | 0.004 / 0.0009 | 0.0025 / 0.00055 |

How to read the table:
* **Copper loss.**
  * P_cu = 1.5·Rs·Σ Î_h² is phase A's spectrum used for all three phases.
    Its fundamental and harmonic parts match the I₁²(1 + THD²) route to the
    mW: for example 40.468 W + 38.1 mW against 40.506 W at ≈ 0.75 N·m.
  * The share rows come from a three-phase Parseval split of
    Rs·mean(ia² + ib² + ic²) into the fundamental bin, the harmonic bins
    2..40, all other bins ≤ 40.5·fe (inter-harmonics and DC: the hunting),
    and > 40.5·fe (PWM).
  * In FOC the split is 99.99 % fundamental. In V/f, **57 % of the copper
    loss is hunting current**. The 2..40 harmonics are a few hundredths of a
    percent in both.
* **Absolute harmonic currents.** At ≈ 0.75 N·m, V/f has the same order of
  5th/7th as FOC with HCA off (20/13 mA vs 18/14 mA) at 40 % of the torque.
  It has larger 17th…25th components, because V/f has no current loop to
  reject them.
  * The even and triple orders and the broad skirt in `fw_vf_fft.png` are
    leakage from the hunting modulation and the ramping load, not
    harmonics. THD(2..40) = 3.07 % at 0.75 N·m is inflated by this.
  * THD(3..13) = 1.41 % is the more meaningful figure there.
* **0 N·m.** The fundamental current, 0.1 A, is below the hunting current,
  so its THD is not comparable with FOC.
* **Power balance.**
  * Motor input − P_cu − P_em comes to −0.08, +0.29, +0.59 and +4.8 W in
    the V/f windows. The residual is the change in kinetic energy inside a
    window that is not exactly one hunting cycle.
  * The inverter loss (Ron plus diodes) is 0.35–1.3 W.
  * The FOC CSVs have no bus current, so FOC is compared on copper loss and
    T·ω only.

### Current phase and the dead-time voltage

| Point | \|V_cmd\| | \|V_applied\| | ΔV1, ∠ to I1 | φ = ∠I1 − ∠V_applied |
|---|---|---|---|---|
| 0 N·m (1.5–1.9 s) | 60.50 V | 60.34 V | 0.84 V, −155° | +54.4° (cos φ 0.58) |
| ≈ 0.25 N·m | 60.50 | 57.04 | 7.94 V, −154° | +41.5° (0.75) |
| ≈ 0.50 N·m | 60.50 | 55.72 | 5.68 V, −168° | +21.7° (0.93) |
| ≈ 0.75 N·m | 60.50 | 54.72 | 5.85 V, −180° | −9.6° (0.99) |
| 1 N·m, per period 0.82–0.95 s (min..median..max) | 60.50 | 48.6..49.2..60.0 | **10.8..11.7..12.0 V, −177.7° (median)** | −11..+16..+91° |

* Theory: ΔV1 = (4/π)·Vdc·td·fsw = (4/π)·310·2 µs·15 kHz = **11.84 V,
  opposing the current**. It is reached once the current is well outside
  the ripple band: 1 N·m in the table, ≈ 20 % of the 60.5 V command.
* Under hunting the current spends part of each cycle near zero, so the
  window-average ΔV1 is smaller.
* The one-tick CCR preload is seen as exactly −1.20° (ωe·T) between the
  controller phasor and the CCR phasor.

## Open points

1. **Hardware vs. model at start-up.**
   * The repository log mentions a working open loop. In this model the start
     fails only because of the hard 2 µs dead band.
   * On a real IGBT bridge, the effective voltage error is td plus the
     turn-on delay, minus the turn-off delay, minus the node slewing through
     Coss at low current. All of these shrink the band at small currents.
   * A scratch twin at 1 µs aligned at 1.22 A but still lost the rotor at
     ramp start. At 0 µs it starts.
   * Worth measuring on the bench: the phase-A current during ALIGN at
     V_ALIGN = 10 V. 3.2 A means no band; about 0 A means the band is as
     modelled.
   * An optional check not done here: the deck with Coss > 0 in the bridge.
2. **Hunting.**
   * The firmware V/f has no stabilising feedback. Even with an ideal
     inverter the 1500 rpm operating point is unstable in this model.
   * The real motor's iron loss, the real load's damping, and friction other
     than B = 5e-5 could damp it. These are not in the model.
3. **3 N·m at 1500 rpm needs a different V/f law.** It needs about 93 V of
   phase voltage plus about 12 V for the dead time, against the 60.5 V the
   law commands. A higher K_VF and boost, dead-time compensation and
   stabilisation would be needed. None of this was simulated, because the
   brief forbids changing the control law.
4. **No V/f steady state exists.** The V/f metrics are quasi-static. Windows
   of whole fundamental periods and about one hunting period were used, and
   two consecutive windows at 0 N·m differ.
5. **Tick period.** The firmware's `CONTROL_DT` and the real tick period
   differ by 0.018 % (see above). Not modelled.
6. **CSV precision.**
   * `delta_deg` and `w_dev` are logged by unclocked monitors, as in
     FOC_HCA.
   * `theta_cmd` is wrapped in the CSV; `plot.py` unwraps it before
     resampling.
