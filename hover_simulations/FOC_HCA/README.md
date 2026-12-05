# FOC_HCA: IPMSM FOC + HCA dead-time compensation (Hover)

This is a Hover port of the MATLAB/Simulink project `../old matlab/ipmsm_foc_hca`
(FOC + Harmonic Control Array). It is retargeted to our hardware: a 310 V bus,
15 kHz PWM, the controller on the 30 kHz `mcu` clock (twice per PWM period),
and 2 µs dead time.
The HCA is not re-implemented. It is the firmware's own C library (`hca_lib.c`),
called through a thin C++ wrapper using Hover's `importc` and `extern func`.

## Files

| File | What it is |
|---|---|
| `foc_hca.hvr` | Deck with HCA **on**. Header: system description, run timeline, cost. |
| `foc_hca_off.hvr` | Deck with HCA **off** (baseline). It is the same `Drive` with `hca_on = 0`. |
| `model/drive.hvr` | All modules shared by both decks: speed ramp, load, speed PI, MTPA, HCA controller, current PIs with decoupling, inverse Park/Clarke, SVPWM, `DeadTime`, switched bridge, IPMSM. Hover imports whole directories, which is why this file sits in its own folder. |
| `hca_wrapper.hpp` | Flat C ABI (`int`/`double` only) for Hover's `extern func`. |
| `hca_wrapper.cpp` | Wrapper implementation. It `#include`s the unmodified `hca_lib.c`. |
| `hca_lib.c`, `hca_lib.h` | **Unmodified** copies from the single-phase firmware (see below). |
| `plot.py` | Metrics (same definitions as MATLAB `foc_hca_comparison.m`) and the PNGs. Labels are in Turkish. |
| `metrics.txt` | `plot.py` console output for the runs below. |
| `foc_hca_*.png` | Figures: phase current, FFT, dq ripple, torque/speed ripple, HCA outputs, overview. |

### Copied C files (not edited)

| Copy | Source | sha256 (first 16 hex) |
|---|---|---|
| `hca_lib.c` | `/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-1faz/Core/Src/hca_lib.c` (commit 2b1b37c) | `e9f6ea3b7de49cba` |
| `hca_lib.h` | `/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-1faz/Core/Inc/hca_lib.h` | `66ed367075966a93` |

The library has no STM32/CMSIS dependency, so it needed no stub header and no
edit.

**Library v2 (2026-12).** The copies in this folder have since been replaced
by HCA library v2: `hca_lib.c` `a3e3e1bbbb245f32`, `hca_lib.h` `48649f5466239104`, plus the new
generated `hca_sin_table.h` `8c63961806b864cb` (the same files as both firmwares and
`FOC_HCA_varyant2`). The wrapper is unchanged. **The results, `metrics.txt`
and PNGs in this folder are still from the v1 library above and were not
rerun with v2**, since the encoder simulations are going to be rebuilt with
the firmware's FOC controller. For the v1 → v2 effect see "Kütüphane v2" in
`../FOC_HCA_varyant2/README.md`. In this deck v1's 7th-harmonic residual
was that DDS floor.

## How to run

Run each deck from its own scratch directory. Hover writes `sim.cpp`, `sim` and
`simulation_output.csv` into the current directory, and each CSV is about
240 MB. The two decks take about 46 s each and can run in parallel.

```sh
SIMS=/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-3faz/hover_simulations
RUN=/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad/foc_hca_run
mkdir -p $RUN/on $RUN/off
(cd $RUN/on  && $SIMS/hover_v0.9.0/hover $SIMS/FOC_HCA/foc_hca.hvr)     &
(cd $RUN/off && $SIMS/hover_v0.9.0/hover $SIMS/FOC_HCA/foc_hca_off.hvr) &
wait
python3 $SIMS/FOC_HCA/plot.py $RUN/off/simulation_output.csv $RUN/on/simulation_output.csv
```

`plot.py` needs numpy, pandas and matplotlib. scipy is optional and only makes
the 2 kHz filter faster.

## How the C library is linked (importc)

* `model/drive.hvr` contains `importc "hca_wrapper.hpp";` followed by
  `extern func ...` declarations for every wrapper function.
* Hover resolves a quoted `importc` header relative to the **entry deck's**
  directory, which is `FOC_HCA/`. It puts that directory on the include path
  (`-I`) and links any **sibling source** with the same base name
  (`hca_wrapper.cpp`) into the `zig c++ -std=c++20 -O3 -ffp-contract=off …`
  command (`main.go`, "FFI: resolve importc headers"). The log prints
  `[Compile] Linking FFI sources: …/FOC_HCA/hca_wrapper.cpp`. No Makefile is
  needed.
* `hca_wrapper.cpp` includes `<stdint.h> <string.h> <math.h>` (and the C++
  equivalents) first, then `extern "C" { #include "hca_lib.c" }`. The C file
  is therefore compiled once, as C++ with C linkage, in the wrapper's
  translation unit. `hca_lib.c` itself is never passed to the compiler. Two
  C-only constructs build as clang extensions: `_Static_assert`, and the
  compound literals in the unused `HCA_POLAR_*_C` macros. The library's
  `#ifdef __FAST_MATH__ #error` guard holds, because Hover does not use
  `-ffast-math`.

## What the wrapper does

`hca_wrapper.cpp` holds `static HCA_Handle_t g_hca[4]`, addressed by an
integer id. `hca_wrapper.hpp` declares the flat functions. Together they follow
the firmware's `main.c` call sequence:

| Wrapper | Library call (as in `hca1001-stm32g474re-1faz/Core/Src/main.c`) |
|---|---|
| `hca_init(id, fe, f_pwm, oversample, limit)` | `HCA_Init(&hca, fe, SWITCH_RATE, 2, limit)` |
| `hca_add_channel[_polar](id, order, kp, ki)` | `HCA_Add_Channel(&hca, order, kp, ki)` (gains as re/im or mag/rad) |
| `hca_step(id, tick, error)` | `HCA_Process(&hca, error)` once per 30 kHz ISR |
| `hca_reset(id)` | `HCA_reset_accumulators(&hca)` |
| `hca_integ`, `hca_disp`, `hca_calls`, `hca_repeats` | read-only diagnostics |

**Tick guard.** The manual's `.clock` section says a rejected step rolls the
clocked module's `state` back and runs the tick again. Hover evaluates a
clocked module more than once per tick, but the HCA state lives in C and is
not rolled back. `hca_step` therefore takes the module's tick counter (a
`state int`, which is rolled back):

* A new tick snapshots the handle.
* A repeated tick restores the snapshot first.

Without the guard, the DDS phase, delay line and integrators would advance
about 4× too fast. What was observed in these runs:

* `HCA_Process` was called 84,695 times for 21,000 distinct ticks. That is
  63,695 repeats, about 4 calls on every tick. The distinct count equals the
  number of ticks k/30 kHz ≤ 0.7 s exactly.
* The same check at the previous 40 kHz clock gave 28,001 distinct ticks,
  also exact.
* A 400 ms debug run of the drive (at the previous 40 kHz timing) compared every repeat against the
  first call of its tick. It found 0 repeats with a different input, and at
  most 4 repeats on any tick.
* So the repeats are the same tick re-evaluated with identical inputs. The
  rollback rule above is the likely mechanism, but the regularity suggests
  Hover's own multi-pass step logic rather than sporadic rejections.

## The MATLAB application (summary)

* **FOC** (`scripts/foc_matlab.m`, `models/foc_hca_simulink.slx`):
  * Speed PI → MTPA → dq current PIs → feed-forward decoupling → inverse Park
    → inverse Clarke → SVPWM (10 kHz) → Simscape "Converter (Three-Phase)"
    (IGBT, `equivalent_pwm`) → PMSM.
  * **MTPA** (`MTPA_Only`): `id = k − √(k² + iq²)` with `k = ψ/(2(Lq−Ld))`,
    clamped to [−20, 0] A. iq is limited by `√(20² − id²)`.
  * **Decoupling**: `Vd_ff = −ωe·Lq·Iq_ref` and
    `Vq_ff = ωe·(Ld·Id_ref + ψ)`, using the previous sample's ω, Id_ref and
    Iq_ref (Unit Delays).
  * **Current PI** (pole-zero cancellation): `BW = 2π·(1/T_ctrl)/25`,
    `Kp = L·BW`, `Ki = Rs·BW`. Discrete parallel PI, forward Euler, output
    ±Vdc/√3, clamping anti-windup.
  * **Speed PI** (symmetric optimum, a = 4): `σ = 1/BW + T_ctrl`,
    `Kp = J/(a·σ)`, `Ti = a²·σ`, `Ki = Kp/Ti`. Output ±I_max = 6.5 A,
    back-calculation anti-windup with Kb = 12.2.
  * The current feedback is the phase currents passed through a 2 kHz
    first-order LPF ("Low-Pass Filter 1").
* **HCA** (`scripts/foc_hca.m`, subsystems "HCA", "HCA1"):
  * **Frame.** There are two scalar HCAs, one per stationary axis. Their
    inputs are `−iα·hca_control` and `−iβ·hca_control`, so the harmonic
    current reference is zero.
  * **Disperser.** A sliding-window DFT over Ns samples:
    `(1/Ns)·Σ e·e^{−j2πkn/Ns}`, built as an integrator minus a z^−Ns delay.
    The phasors are indexed by a free-running counter, not by the rotor angle.
    `Ns = (1/T_ctrl)/Fe = 50`, with `Fe = rpm·p/60` fixed from the target
    speed.
  * **Complex PI** per order: `U = Kp·E + Ki·Ts·ΣE`. The gain arrays are
    indexed by order 0…H with H = 7:
    * 3rd: Kp 0.05, Ki 0.5 ∠1.53 rad.
    * 5th: Kp 0.5375, Ki 5.375 ∠1.7563.
    * 7th: Kp 0.5, Ki 5.0 ∠1.75.
    * All other orders are 0.
    * `run_hca_4d_optimization.m` tunes the magnitudes and angles of the
      5th/7th Ki to minimise phase-A THD, with Kp = 0.1·Ki.
  * **Assembler.** `Re(Σ g_k·U_k·e^{+j2πkn/Ns})`, with g = 1 for DC and 2
    otherwise. The output is saturated to ±8 V, multiplied by `hca_control`,
    and **added to vα/vβ after the inverse Park**.
  * **Enable.** `rpm_ref ≥ rpm` AND `|rpm error| ≤ 100` must hold
    continuously for 0.05 s. A 20 /s rate limiter then ramps `hca_control`
    from 0 to 1.
  * Some of the enable settings are not stored in the slx, so they are
    Simulink block defaults rather than values read from the model:
    * the `≥` operator;
    * the integrator input `Constant5` = 1;
    * the rate limiter's falling slew of −1 /s.
* **Dead time is not modelled physically.** `voltage_harmonic_injection(theta_e,
  enable)` adds 15 V of 5th harmonic (negative sequence) and 10 V of 7th
  (positive sequence) to Vabc ahead of the SVPWM. It is enabled by a Step block
  whose time is not stored in the slx, so it takes the Simulink default
  t = 1 s.
* **Case 1 machine:** Rs 3.1 Ω, Ld 15.7 mH, Lq 19.7 mH, ψ 99 mWb, p = 4,
  J 1.4e-3, B 5e-5. Other settings:
  * Vdc 310 V, I_max 6.5 A.
  * T_ctrl 100 µs (10 kHz control and 10 kHz SVPWM).
  * Solver ode3 with a fixed 1 µs step.
  * Stop time 1.5 s.
* **Trajectories** (`data/*.mat`). These are MCOS Signal Editor datasets,
  decoded from the raw payload:
  * `3krpm_forward_reverse`: rpm at t = [0, 0.5, 0.7, 1.7, 2.0, 2.5] s is
    [0, 3000, 3000, −3000, −3000, 0].
  * `torque_load_unload`: a 3 N·m step on at 0.8 s and off at 1.2 s. In the
    slx, the load torque comes from this file.
  * The HCA model uses a soft start of 0 → 3000 rpm in 0.5 s, plus this load
    profile.
  * The metrics window is 1.05–1.15 s: 3000 rpm and 3 N·m, just 50 ms after
    the disturbance steps on.
* **Logged signals** for the metrics:
  * `Iabc`: the phase currents after the 2 kHz LPF.
  * `Te`: computed from the controller's dq currents, then a first-order LPF
    at 1.5·Current_BW = 3.77 kHz.
  * `rpm`: unfiltered.

## Design mapping (MATLAB block → Hover)

| MATLAB / Simulink | Hover (`model/drive.hvr`) |
|---|---|
| Soft Start (Ramp, sat.) | `SpeedRamp` @mcu |
| Speed PI Controller | `SpeedPI` @mcu (back-calculation anti-windup, Kb = 12.2, ±6.5 A; never saturates in this run, iq_ref ≤ 4.9 A) |
| MTPA (`MTPA_Only`) | `MTPA` @mcu |
| Clarke + Park on filtered Iabc | motor's `id`, `iq` sampled at the tick (ideal, PWM-synchronous sensing, no LPF) |
| D/Q Current PI + Feed-Forward Decoupling + Unit Delays | `CurrentController` @mcu |
| Inverse Park, Sum3/Sum4 (+hca α/β), Inverse Clarke | `CurrentController` @mcu |
| Gain −1 on α/β, × hca_control | `HCA_Controller` @mcu: `e = −iα·ctl`, `−iβ·ctl` |
| HCA / HCA1 subsystems (Disperser, HCA_PI, Assembler) | `hca_step(0/1, tick, e)` → `HCA_Process` in `hca_lib.c` |
| Saturation ±8, × hca_control | `HCA_Controller` (and the library's own ±8 V limit) |
| Enable logic (Relational, AND, NOT, Discrete-Time Integrator, Rate Limiter) | `HCA_Controller` (+ `t ≥ 0.25 s` and `hca_on`) |
| `voltage_harmonic_injection` (equivalent dead time) | **real dead time**: `DeadTime<2u>` ×3 + `SwitchedThreePhaseBridge` |
| SVPWM 10 kHz | `VoltsToRef` @mcu + `Spwm3MinMax<15k>` (unclocked) |
| Converter (Three-Phase) | `SwitchedThreePhaseBridge` (Ron 10 mΩ, diodes Vf 0.8 V, Coss 0) |
| Arçelik IPMSM, torque source | `IPMSM` (stdlib), `LoadRamp` + current source on the shaft |

## Parameters: MATLAB Case 1 vs. this model

| | MATLAB Case 1 | FOC_HCA (Hover) |
|---|---|---|
| Rs, Ld, Lq, ψm, p | 3.1 Ω, 15.7 mH, 19.7 mH, 99 mWb, 4 | **same** |
| J, B | 1.4e-3 kg·m², 5e-5 | **same** |
| Vdc | 310 V | 310 V |
| Control rate / PWM | 10 kHz / 10 kHz SVM | 30 kHz (`.clock(mcu, 33.333333333333333u)`) / 15 kHz min-max SVPWM |
| Current BW = 2π·f_ctrl/25 | 400 Hz (2513 rad/s) | 1200 Hz (7540 rad/s) |
| Kp_d, Kp_q, Ki_d = Ki_q | 39.46, 49.51, 7791 | 118.38, 148.53, 23373 |
| Kp_spd, Ki_spd (SO, a = 4) | 0.703, 88.24 | 2.109, 794.2 |
| I_max (speed PI limit) | 6.5 A | 6.5 A |
| Dead time | not modelled; 15 V 5th + 10 V 7th injected | 2 µs, switched bridge with diodes |
| Current feedback | 2 kHz LPF of Iabc | sampled id/iq at the PWM peak/valley ticks |
| Test point | 3000 rpm, 3 N·m (window 1.05–1.15 s) | 1500 rpm, 3 N·m (window 0.6–0.7 s) |
| HCA fe, window | 200 Hz, Ns = 50 | 100 Hz, N = 300 |
| HCA orders | 3, 5, 7 | 5, 7 |
| HCA Ki (5th / 7th) | 5.375∠100.6° / 5.0∠100.3° | 3505∠19.65° / 3692∠28.91° |
| HCA Kp (5th / 7th) | 0.5375 / 0.5 (same angles) | 14.02 / 14.77 (same angles) |

The motor parameters already **are** MATLAB Case 1. Every gain difference
comes from the faster control clock.

### Notes on the retuned FOC gains

* The FOC gains apply the MATLAB rules literally, with `T_ctrl = 1/30 kHz = 33.33 µs`.
* The symmetric-optimum formula `Kp = J/(a·σ)` gives a torque gain
  (N·m·s/rad). MATLAB uses it directly as an A·s/rad current gain, which
  leaves out 1/Kt (Kt ≈ 1.5·p·ψ = 0.594 N·m/A). As a result the real speed
  crossover is Kt × the design value: about 900 rad/s here, 300 rad/s in
  MATLAB. That is kept, to mirror MATLAB.

### Why 1500 rpm

* At 3000 rpm and 3 N·m the steady-state dq voltage the motor needs is about
  177 V, by a hand calculation from the dq equations with the MTPA
  id = −0.97 A. The linear SVPWM limit is Vdc/√3 = 179 V, and the dead time
  takes away roughly another 12 V of fundamental. The modulator would saturate,
  which would contaminate the dead-time comparison.
* At 1500 rpm the need is about 95 V.
* ω_ref is exactly 50π rad/s, so fe = 100 Hz and the HCA window
  fs/fe = 30000/100 = 300 samples is a whole number. The library truncates N to an
  integer, and the window only nulls the fundamental when it covers exactly
  one period.

### HCA gains

The MATLAB gain angles (≈ 100°) were optimised for MATLAB's plant: a 400 Hz
current loop, a 10 kHz delay and the 2 kHz feedback LPF. For our loop:

* **Plant.** The α-current response to an α-voltage at k·fe, with the
  1.2 kHz current loop closed and a half-tick delay (16.7 µs), is
  `X5 = 0.00713∠−19.65°` A/V and `X7 = 0.00677∠−28.91°` A/V at 1500 rpm. This
  comes from the dq model with the PI in the loop, by harmonic balance.
* **Gain rule.** With `U̇ = Ki·E` and `E = −X·U`, choosing `Ki = 1/(τ·X)`
  makes each harmonic phasor decay with time constant τ = 40 ms (about four
  fundamental windows). Kp is `0.1/|X|` at the same angle.
* **Check.** `2|U5|` and `2|U7|` in the run settle at 2.38 V and 1.68 V. A
  log-linear fit over 0.37–0.5 s gives τ = 35 ms and 34 ms (designed: 40 ms;
  the Kp path speeds it up a little). Theory for the dead-time error,
  `(4/π)·Vdc·td·fsw / k` with `Vdc·td·fsw = 310·2 µs·15 kHz = 9.3 V`, gives
  2.37 V and 1.69 V.
* **MATLAB's gains here.** `Ki·X` would sit at +81° (5th) and +71° (7th). The
  predicted time constants are about 170 s and 90 s, so the HCA would do
  essentially nothing. The scratch run below confirms this.

## Results (steady-state window 0.6–0.7 s, 1500 rpm, 3 N·m)

HCA off = `foc_hca_off.hvr`, HCA on = `foc_hca.hvr`. The definitions are those of
`foc_hca_comparison.m`: 1 MHz grid, harmonic amplitude 2|Y|/N, THD over the
3rd to 13th harmonics, ripple factor = (peak-to-peak or std) / mean. The full
output is in `metrics.txt`.

| Metric | HCA off | HCA on | Change |
|---|---|---|---|
| Phase A fundamental (raw) | 4.968 A | 4.968 A | 0 |
| 5th harmonic, raw / 2 kHz LPF | 18.25 / 17.71 mA | 0.093 / 0.090 mA | −99.5 % |
| 7th harmonic, raw / 2 kHz LPF | 13.72 / 12.95 mA | 0.139 / 0.131 mA | −99.0 % |
| 11th / 13th (not targeted), raw | 6.96 / 5.74 mA | 6.99 / 5.75 mA | ≈ 0 |
| **THD (3..13), raw** | **0.494 %** | **0.182 %** | **−63.1 %** |
| **THD (3..13), 2 kHz LPF (as MATLAB logs it)** | **0.469 %** | **0.157 %** | **−66.5 %** |
| Torque, mean | 3.0105 N·m | 3.0105 N·m | |
| Torque ripple p-p / std, 30 kHz samples | 9.1 / 2.78 mN·m | 3.3 / 0.78 mN·m | −63 % / −72 % |
| Torque ripple factor p-p / RMS, 30 kHz samples | 0.303 % / 0.092 % | 0.111 % / 0.026 % | |
| Torque 6·fe (600 Hz) component | 3.77 mN·m | 0.00 mN·m | −99.9 % |
| Torque ripple p-p / std, raw (15 kHz PWM dominated) | 56.7 / 13.9 mN·m | 53.3 / 13.7 mN·m | −6 % / −2 % |
| Speed, mean | 1500.000 rpm | 1500.000 rpm | |
| Speed ripple p-p / std, raw | 0.0157 / 0.0049 rpm | 0.0041 / 0.00086 rpm | −74 % / −83 % |
| Speed ripple factor p-p / RMS | 1.05e-3 % / 3.3e-4 % | 2.7e-4 % / 5.7e-5 % | |
| i_d ripple p-p / std (30 kHz samples) | 80.6 / 25.1 mA | 52.2 / 10.9 mA | −35 % / −57 % |
| i_q ripple p-p / std (30 kHz samples) | 12.7 / 3.9 mA | 7.0 / 1.6 mA | −45 % / −59 % |
| HCA injection 2|U5| / 2|U7| (α) | — | 2.38 / 1.68 V | |

How to read these numbers:

* The current loop runs at 1.2 kHz bandwidth and has 6·fe = 600 Hz inside
  its band, so it already rejects most of the dead-time distortion. The
  absolute harmonic currents are therefore small, about 18 mA against a 5 A
  fundamental.
* The HCA removes the targeted 5th/7th harmonics almost completely. What
  remains is the untargeted 11th/13th.
* The raw torque ripple is set by the 15 kHz PWM current ripple, which no
  low-order compensator can touch.

**MATLAB gains in this loop** (scratch-only run). This is the same deck with
MATLAB's Kp/Ki for the 5th/7th: 5.375∠1.7563 and 5.0∠1.75, Kp = 0.1·Ki.

* 2|U5| reaches only 0.031 V by 0.6 s, against the 2.4 V needed.
* The 5th harmonic goes from 18.25 to 18.22 mA, and the THD from 0.494 % to
  0.493 %.
* This matches the predicted time constants of about 170 s and 90 s.

**Run statistics.**

* Each deck takes about 46 s native, with 0.82 M steps at a 2 µs ceiling and
  a 240 MB CSV.
* `HCA_Process` was called 84,695 times: 63,695 repeats and 21,000 distinct
  ticks. That is exactly the expected count of ticks k·T ≤ 0.7 s. The tick
  at k = 21000 lands at 0.70000000000000007 s in double precision, just past
  the stop time, so it does not run.

### Previous configuration (20 kHz PWM, 1.5 µs, 40 kHz control), for reference

| | 20 kHz / 1.5 µs / 40 kHz | 15 kHz / 2 µs / 30 kHz (current) |
|---|---|---|
| THD (3..13), raw, off → on | 0.389 % → 0.152 % | 0.494 % → 0.182 % |
| 5th / 7th, HCA off | 14.12 / 10.81 mA | 18.25 / 13.72 mA |
| 5th / 7th, HCA on | 0.059 / 0.039 mA | 0.093 / 0.139 mA |
| HCA injection 2|U5| / 2|U7| | 2.40 / 1.69 V | 2.38 / 1.68 V |
| Torque std (control samples), off → on | 2.06 → 0.64 mN·m | 2.78 → 0.78 mN·m |
| Speed std (raw), off → on | 0.0036 → 0.00065 rpm | 0.0049 → 0.00086 rpm |
| HCA τ (fit, 5th / 7th) | 34 / 37 ms | 35 / 34 ms |

## Deviations from the MATLAB model, and open points

1. **Operating point: 1500 rpm instead of MATLAB's (and `foc.hvr`'s)
   3000 rpm**, for voltage headroom (see above). The trajectory is also
   compressed (100 ms ramp, load at 150–200 ms) to keep the run near 1
   minute. The `.mat` profiles were decoded (values above), but no replay
   deck was built.
2. **Dead time is real** (switched bridge, diodes, 2 µs `DeadTime`). MATLAB
   instead injects fixed 15 V 5th and 10 V 7th harmonics. With real dead time
   the 5th/7th errors are about 2.4 V and 1.7 V, and there are 11th/13th
   components that the HCA does not target. They now dominate the residual
   THD.
3. **Gains.**
   * The timing is ours (30 kHz control, 15 kHz PWM), so every FOC gain is
     retuned with the MATLAB rules.
   * The HCA gains are designed for our plant, not taken from MATLAB.
   * The 3rd-order channel is left out. With an isolated neutral there is no
     3rd-harmonic current to act on: it measures about 0.1 mA in both runs.
4. **Current sensing.** Ideal, PWM-synchronous sampling of id/iq at the
   30 kHz tick. MATLAB feeds a 2 kHz-LPF'd Iabc to both the FOC and the HCA.
5. **Enable logic.** The MATLAB rule is used unchanged, plus `t ≥ 0.25 s`, so
   that the HCA starts after the load step has settled.
6. **Multiplying the HCA input by the 0 → 1 ramp (as in MATLAB)
   amplitude-modulates the 5 A fundamental.**
   * During the 50 ms ramp, the logged 2|E5| peaks at 75.4 mA, so |Ki·E| is
     about 132.
   * The library clamps per-sample increments above |Ki·E| = 58.6 at 33.3 µs
     (`hca_lib.h`). From the logged E, the increments were therefore
     **inferred** to be clamped during the ramp; the clamp itself was not
     observed directly.
   * The controller converges anyway.
   * On hardware it would be cleaner to gate the input with a step and ramp
     only the output.
7. **Ripple metrics.**
   * Raw Hover torque and current contain the 15 kHz PWM ripple. MATLAB's
     logged signals are low-pass filtered.
   * Torque and speed ripple are therefore reported both raw and sampled at
     the 30 kHz control instants (PWM peak/valley, ripple-free).
   * Speed ripple is taken from `w_dev = ω − ω_final`, because the CSV keeps
     only 7 significant digits.
8. **Open question.** Do the MATLAB HCA gains (|Ki| ≈ 5) achieve anything in
   MATLAB's own 50 ms window?
   * The same analysis applied to MATLAB's loop gives X5 ≈ 0.012∠−125° before
     the 2 kHz LPF lag. With |Ki| = 5.4, that implies a time constant of tens
     of seconds.
   * The HCA is enabled at about 0.6 s, but the disturbance only switches on
     at 1.0 s (assuming the Step default; see the summary), and the metrics
     window starts at 1.05 s.
   * This is worth checking in MATLAB: log `|U|` of the HCA_PI integrators.
