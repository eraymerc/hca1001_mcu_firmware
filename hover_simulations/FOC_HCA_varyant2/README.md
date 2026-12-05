# FOC_HCA_varyant2: FOC + HCA on the 5th, 7th, 11th, 13th, 17th and 19th

This is a variant of `../FOC_HCA` (encoder-based IPMSM FOC + HCA dead-time
compensation in Hover). The drive, timing, scenario and metric window are
unchanged. The HCA gets four more channels per axis: the 11th, 13th, 17th
and 19th harmonics (1.1, 1.3, 1.7 and 1.9 kHz at fe = 100 Hz). Their gains
come from **the user's scaling rule**, described below. That rule is the
primary result of this variant.

Read `../FOC_HCA/README.md` first. This file only covers what is different.

**Kütüphane v2.** This folder now runs HCA library v2 (`hca_lib.c` v2:
exact Ns-grid harmonic references, see "Kütüphane v2" below). Every number
in this README is from the v2 run unless it is marked v1. The v1 results are
kept in the before/after table in that section.

## What differs from FOC_HCA

| | FOC_HCA | FOC_HCA_varyant2 |
|---|---|---|
| HCA orders (α and β) | 5, 7 | 5, 7, 11, 13, 17, 19 |
| Handles | 2 (id 0 = α, id 1 = β), 2 channels each | the same 2 handles, 6 channels each. `hca_lib.h` has `MAX_HARMONICS 50` per handle, so no extra handles are needed. |
| 5th/7th gains | model-based (see FOC_HCA) | **unchanged** |
| 11/13/17/19 gains | — | user's method (below) |
| Output limit, enable logic, `hca_ctl` ramp | ±8 V, MATLAB rule + `t ≥ 0.25 s` | **unchanged** |
| Logged diagnostics | 2\|U\|, 2\|E\| for 5 and 7 (α) | 2\|U\|, 2\|E\| for all six (α), 8 more CSV columns |
| C files | `hca_lib.c/.h` (+ `hca_sin_table.h` since v2), `hca_wrapper.hpp/.cpp` | **byte-identical copies**. The wrapper did not need a change, neither for 6 channels nor for library v2. |

Everything else in `model/drive.hvr` is the same as in FOC_HCA: speed ramp,
load, speed PI, MTPA, current PIs and decoupling, SVPWM, `DeadTime<2u>`,
switched bridge and IPMSM. That includes the tick guard in `hca_step`. The
diff touches only the `HCA_Controller` module (6 `hca_add_channel_polar`
calls per axis, 16 more gain parameters, 8 more diagnostic outputs), the
`Drive` state list and the `hca` instance line.

## Files

| File | What it is |
|---|---|
| `foc_hca_v2.hvr` | Deck, HCA **on** with 6 harmonics. |
| `foc_hca_v2_off.hvr` | Deck, HCA **off**: the same `Drive` with `hca_on = 0`. |
| `model/drive.hvr` | Copy of `FOC_HCA/model/drive.hvr` with the 6-channel HCA. |
| `hca_lib.c/.h`, `hca_sin_table.h` | HCA library **v2**, the same files as FOC_HCA and both firmwares (see sha256 below). `hca_sin_table.h` is v2's generated, const 4096-entry sine table, included by `hca_lib.c`. |
| `hca_wrapper.hpp/.cpp` | Unmodified copies from FOC_HCA. |
| `gains.py` | Computes the gain table: the user's method, plus the model-based X_k diagnostics. |
| `plot.py` | Metrics and PNGs for off / 5–7 only (FOC_HCA) / 6 harmonics. Labels are in Turkish. |
| `lut_floor.c` | Diagnostic: the residual floor the library's reference phasors set, for v2 here or v1 (see its header and "Kütüphane v2"). |
| `metrics.txt` | `plot.py` console output. |
| `foc_hca_v2_*.png` | FFT, HCA outputs, torque/speed, phase current, dq, overview. |

| Copy (v2) | sha256 (first 16 hex), equal to the FOC_HCA and firmware copies |
|---|---|
| `hca_lib.c` | `a3e3e1bbbb245f32` |
| `hca_lib.h` | `48649f5466239104` |
| `hca_sin_table.h` | `8c63961806b864cb` |

v1 (backup in `mcu_firmware/hca_lib_eski/`): `hca_lib.c` `e9f6ea3b7de49cba`,
`hca_lib.h` `66ed367075966a93`.

## Gain rule (the user's method)

The 5th and 7th keep FOC_HCA's model-based gains. For k = 11, 13, 17 and 19:

* Dead-time voltage harmonic: `V_k = (4/π)·ΔV/k`, where
  `ΔV = 310 V · 2 µs · 15 kHz = 9.3 V`.
* `I_k` is the phase-A current harmonic with the HCA off (raw, 0.6–0.7 s):
  * 11th, 13th: from `FOC_HCA/metrics.txt`.
  * 17th, 19th: from the FOC_HCA HCA-off CSV, with the same FFT. They are
    not in that metrics file.
* Empirical plant magnitude: `|X_k| = I_k / V_k`.
* `|Ki_k| = 1/(τ·|X_k|)` with τ = 40 ms, and `|Kp_k| = 0.1/|X_k|`. This is
  the same design rule FOC_HCA uses.
* **Phase: 28.91° for all four, which is the 7th harmonic's design angle.**
  Amplitudes carry no phase information, so the angle is "proportioned"
  from the existing design.
  **This angle is an assumption of this variant, not a measured or modelled
  value.** The diagnostics below show how far off it is.

`python3 gains.py` prints the table. Optionally pass an HCA-off CSV to take
I_k from it.

### Gain table: user's method vs. diagnostics

The used values are the ones in `model/drive.hvr`. Kp and Ki share the same
angle. The model is FOC_HCA's: the α→α plant, 1.2 kHz dq current PI loop
closed, half-tick (16.7 µs) delay, harmonic balance. `gains.py` reproduces
X5 = 0.00713∠−19.65° and X7 = 0.00677∠−28.91° exactly.

| k | f [Hz] | V_k [V] | I_k off [mA] | \|X\| = I/V | **\|Kp\|** | **\|Ki\|** | **angle used** | model X_k | model-ideal \|Ki\| ∠ | phase error (used − model) | within ±90°? |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 5 | 500 | 2.368 | 18.252 | 0.00771 | 14.02 | 3505.1 | 19.65° (FOC_HCA) | 0.00713∠−19.65° | 3505.1 ∠19.65° | 0° | yes |
| 7 | 700 | 1.692 | 13.718 | 0.00811 | 14.77 | 3691.6 | 28.91° (FOC_HCA) | 0.00677∠−28.91° | 3691.6 ∠28.91° | 0° | yes |
| 11 | 1100 | 1.076 | 6.963 | 0.00647 | **15.46** | **3865.0** | **28.91°** | 0.00594∠−44.01° | 4205.6 ∠44.01° | −15.10° | yes |
| 13 | 1300 | 0.911 | 5.740 | 0.00630 | **15.87** | **3967.1** | **28.91°** | 0.00554∠−50.26° | 4516.4 ∠50.26° | −21.35° | yes |
| 17 | 1700 | 0.697 | 3.606 | 0.00518 | **19.32** | **4829.0** | **28.91°** | 0.00479∠−60.79° | 5213.9 ∠60.79° | −31.88° | yes |
| 19 | 1900 | 0.623 | 3.109 | 0.00499 | **20.05** | **5011.4** | **28.91°** | 0.00447∠−65.26° | 5591.2 ∠65.26° | −36.35° | yes |

* The **5th/7th rows** are a calibration of the user's method. I/V comes out
  8 % and 20 % above the model magnitude even where the model gains are
  known to work. For 11–19 the excess is 8–14 %. So the user's method gives
  |Ki| roughly 7–12 % smaller than the model-ideal value for those orders.
* **Data-derived plant** (in `metrics.txt`, diagnostic only). It is computed as
  `X_k = (I_k(on) − I_k(off)) / U_k(on)`, using the k·fe phasors of the
  tick-sampled i_a and the held u_α. Off: I = X·d; on: I = X·(d + U). This is
  the sample-to-sample plant the HCA actually sees. It was obtained after the
  runs, from the runs, and was not used for any gain.

  | k | data X_k (v2 run) | phase error of the used angle vs. data | same formula on the 5/7-only run (v1) |
  |---|---|---|---|
  | 5 | 0.00768∠−13.71° | +5.9° | 0.00768∠−15.45° |
  | 7 | 0.00806∠−29.22° | −0.3° | 0.00808∠−31.71° |
  | 11 | 0.00643∠−35.49° | −6.6° | |
  | 13 | 0.00625∠−45.42° | −16.5° | |
  | 17 | 0.00515∠−48.76° | −19.9° | |
  | 19 | 0.00494∠−56.46° | −27.6° | |

  (The v1 run gave the same values within 0.6 % in magnitude and 0.7° in
  phase, e.g. 19th 0.00491∠−57.19°.)

  * The two runs give the same 5th/7th magnitude and phases within about
    2°. That is roughly the uncertainty of this estimate.
  * The data magnitudes agree with the user's I/V to within 2 %. That is
    expected, because both divide the same off-current by nearly the same
    voltage, so it does not independently validate the user's magnitudes.
  * The independent check is convergence speed. The τ predicted from the
    data plant, `1/Re(Ki·X)`, matches the fitted τ to within 3 ms for all
    six orders (table below). The model plant predicts τ 10–30 % too slow.
  * Against the data, the model underestimates |X| by 8–19 %. It also
    over-predicts the phase lag at 11–19 by 5–12°, so the 28.91° assumption
    is closer to the truth than the model suggests.
  * Both comparisons keep every harmonic far inside ±90°.

## How to run

The HCA-off run is physically identical to `FOC_HCA/foc_hca_off.hvr`. The
v2 off deck was nevertheless rerun, because its CSV has the extra diagnostic
columns. All 22 columns the two off CSVs share are **bit-identical** (823,076
rows, max |diff| = 0). The 5/7-only comparison column is FOC_HCA's own
HCA-on CSV, run by `FOC_HCA/README.md`. `plot.py` reproduces its 5th/7th
residuals, 0.093 / 0.139 mA.

For library v2 both decks were rerun (in `$SCR/varyant2_newlib`). The v2
HCA-off CSV is **byte-identical** to the v1 one (`cmp`), as it must be, since
the HCA output is not applied with `hca_on = 0`. **The 5/7-only column is
still FOC_HCA's v1 HCA-on CSV**: FOC_HCA was not rerun with v2, because the
encoder simulations are going to be rebuilt with the firmware's FOC
controller. That column is a v1 reference only.

```sh
SIMS=/home/eray/Desktop/projeler/HCA/mcu_firmware/hca1001-stm32g474re-3faz/hover_simulations
SCR=/tmp/claude-1000/-home-eray-Desktop-projeler-HCA-mcu-firmware-hca1001-stm32g474re-3faz/13167c0c-a58b-4186-87a9-a9d024beb9ac/scratchpad
RUN=$SCR/varyant2_newlib            # v1 run: $SCR/varyant2_run
mkdir -p $RUN/on $RUN/off
(cd $RUN/on  && $SIMS/hover_v0.9.0/hover $SIMS/FOC_HCA_varyant2/foc_hca_v2.hvr)     &
(cd $RUN/off && $SIMS/hover_v0.9.0/hover $SIMS/FOC_HCA_varyant2/foc_hca_v2_off.hvr) &
wait
# 5/7-only comparison: FOC_HCA's HCA-on CSV ($SCR/foc_hca_run/on, v1, see FOC_HCA/README.md)
python3 $SIMS/FOC_HCA_varyant2/plot.py $RUN/off/simulation_output.csv \
        $SCR/foc_hca_run/on/simulation_output.csv $RUN/on/simulation_output.csv
python3 $SIMS/FOC_HCA_varyant2/gains.py            # gain table
gcc -O2 -I$SIMS/FOC_HCA_varyant2 -o $RUN/lut_floor $SIMS/FOC_HCA_varyant2/lut_floor.c -lm && $RUN/lut_floor
# the same harness on v1 (it must be built outside this folder, see its header):
mkdir -p $RUN/v1lf && cp $SIMS/FOC_HCA_varyant2/lut_floor.c $RUN/v1lf/
gcc -O2 -I$SIMS/../../hca_lib_eski -o $RUN/lut_floor_v1 $RUN/v1lf/lut_floor.c -lm && $RUN/lut_floor_v1
```

Each deck takes about 48 s (0.82 M steps) and writes a CSV of about 330 MB
(30 columns). `plot.py` needs numpy, pandas and matplotlib, and takes about
20 s. It imports `gains.py` from its own folder.

## Results (window 0.6–0.7 s, 1500 rpm, 3 N·m), library v2

Full output: `metrics.txt`. The columns are: off | 5/7 only (FOC_HCA, v1
library) | 6 harmonics (this variant, v2 library).

| Metric | HCA off | 5/7 only (FOC_HCA, v1) | **6 harmonics (v2)** |
|---|---|---|---|
| Fundamental, raw | 4.968 A | 4.968 A | 4.968 A |
| 5th, raw | 18.252 mA | 0.093 mA | **0.061 mA** (−99.7 %) |
| 7th, raw | 13.718 mA | 0.139 mA | **0.031 mA** (−99.8 %) |
| 11th, raw | 6.963 mA | 6.992 mA | **0.022 mA** (−99.7 %) |
| 13th, raw | 5.740 mA | 5.752 mA | **0.021 mA** (−99.6 %) |
| 17th, raw | 3.606 mA | 3.627 mA | **0.024 mA** (−99.3 %) |
| 19th, raw | 3.109 mA | 3.118 mA | **0.026 mA** (−99.2 %) |
| 23rd / 25th (not targeted), raw | 2.150 / 1.909 mA | 2.170 / 1.917 mA | 2.207 / 1.957 mA |
| THD(3..13), raw / 2 kHz LPF | 0.494 / 0.469 % | 0.182 / 0.157 % | **0.002 / 0.001 %** |
| THD(2..40), raw / LPF | 0.510 / 0.477 % | 0.220 / 0.179 % | **0.078 / 0.048 %** |
| THD(≤ 2 kHz = 2..20), raw / LPF | 0.504 / 0.475 % | 0.206 / 0.173 % | **0.014 / 0.013 %** |
| Torque p-p / std, 30 kHz samples | 9.1 / 2.78 mN·m | 3.3 / 0.78 mN·m | **1.3 / 0.21 mN·m** |
| Torque 6·fe (600 Hz) | 3.771 mN·m | 0.004 | 0.003 |
| Torque 12·fe (1200 Hz) | 0.978 mN·m | 0.992 | **0.003** (−99.7 %) |
| Torque 18·fe (1800 Hz) | 0.395 mN·m | 0.403 | **0.003** (−99.3 %) |
| Torque p-p / std, raw (15 kHz PWM dominated) | 56.7 / 13.9 mN·m | 53.3 / 13.7 | 53.1 / 13.6 |
| Speed p-p / std, raw | 0.0157 / 0.0049 rpm | 0.0041 / 0.00086 | **0.0025 / 0.00055** |
| i_d p-p / std, 30 kHz samples | 80.6 / 25.1 mA | 52.2 / 10.9 | **28.3 / 4.3** |
| i_q p-p / std, 30 kHz samples | 12.7 / 3.9 mA | 7.0 / 1.6 | **4.3 / 0.6** |
| HCA output peak \|u_α\| / \|u_β\|, whole run | — | 3.92 / 3.95 V | **5.71 / 5.53 V** (limit ±8 V; 0 samples at the limit) |

THD definitions: THD(3..13) is FOC_HCA's definition, the odd orders 3–13.
THD(2..40) and THD(≤ 2 kHz) use **all** orders 2..40 and 2..20, even orders
included. The even orders are about 0.2–0.7 mA and come from the drive,
not the HCA.

## Kütüphane v2: exact harmonic references

### What changed in the library

v1 generated each channel's e^{jkωt} with DDS: a 32-bit phase accumulator,
whose top 12 bits index a 4096-entry sine LUT. The index was **truncated**,
so the reference angle had a one-sided error of 0 to −1.53 mrad, with a
pattern that repeats every 75 ticks here. Through that error the 5 A
fundamental leaked into the harmonic channels (details in "The v1 DDS floor"
below).

v2 (`hca_lib.c` header has the changelog):

* With N = fs/fe an integer Ns (here 30 kHz / 100 Hz = 300), harmonic k is
  only ever needed at the phases 2π·k·n/Ns. `HCA_Init` builds one table
  e^{j·2π·m/Ns} per handle, and each channel keeps an integer index
  (k·n) mod Ns into it. The angle is exact. Only the float32 rounding of the
  table values remains: at most 1.1·10⁻⁷ over every Ns = 2..4096.
* The table stores half a period (m = 0..Ns/2, cos and sin), and the other
  half is read as the complex conjugate. That is exact for every Ns, also
  when Ns is not a multiple of 4, and costs ~16 KB per handle.
* If fs/fe is not an integer (relative tolerance 10⁻⁵), the handle falls
  back to v1's DDS path, with the LUT index now rounded.
  `HCA_GetRefMode()`/`HCA_GetRefNs()` report the active path. This deck
  runs the Ns-grid path (Ns = 300).
* The 4096-entry sine table is now a compile-time `const` table in flash
  (`hca_sin_table.h`).
* The API is unchanged, and the wrapper needed no change. The tick guard
  still works: the index counters live in the handle, so the `memcpy`
  snapshot captures them. A unit test checks 30000 ticks with 0–3 repeats
  each against a run without repeats, bit for bit.

### Before / after (v1 → v2, same deck, same gains)

Phase-A current residuals at the targeted orders, in mA. The off column is
the same for both: the off CSV is byte-identical.

| k | off | v1 raw | **v2 raw** | v1 sampled (30 kHz) | **v2 sampled** | v1 lut_floor 2\|E_k\| | **v2 lut_floor 2\|E_k\|** |
|---|---|---|---|---|---|---|---|
| 5 | 18.252 | 0.058 | **0.061** | 0.005 | **0.004** | 0.000 | **0.00002** |
| 7 | 13.718 | 0.117 | **0.031** | 0.093 | **0.003** | 0.092 | **0.00003** |
| 11 | 6.963 | 0.040 | **0.022** | 0.057 | **0.001** | 0.056 | **0.00005** |
| 13 | 5.740 | 0.215 | **0.021** | 0.196 | **0.005** | 0.203 | **0.00003** |
| 17 | 3.606 | 0.058 | **0.024** | 0.047 | **0.001** | 0.049 | **0.00003** |
| 19 | 3.109 | 0.232 | **0.026** | 0.246 | **0.006** | 0.245 | **0.00002** |

The lut_floor columns are maxima over the phase of the fundamental (`lut_floor.c`, 4.97 A).

| Other metric | v1 | **v2** |
|---|---|---|
| THD(3..13), raw / LPF | 0.005 / 0.004 % | **0.002 / 0.001 %** |
| THD(≤ 2 kHz), raw / LPF | 0.016 / 0.014 % | **0.014 / 0.013 %** |
| Torque p-p / std, 30 kHz samples | 1.5 / 0.25 mN·m | **1.3 / 0.21 mN·m** |
| Torque 12·fe (1200 Hz) | 0.134 mN·m | **0.003 mN·m** |
| Torque lines at 800 / 2000 Hz | 0.053 / 0.141 mN·m | **0.0002 / 0.0012 mN·m** |
| 2\|U_13\| / 2\|U_19\| (theory 0.911 / 0.623 V) | 0.883 / 0.677 V | **0.914 / 0.623 V** |
| HCA output peak \|u_α\| / \|u_β\| | 5.68 / 5.47 V | 5.71 / 5.53 V |
| τ_k fit (5/7/11/13/17/19), ms | 36.5 / 33.5 / 38.8 / 42.2 / 39.8 / 47.6 | 36.5 / 33.4 / 38.7 / 42.2 / 39.9 / 47.0 |

* **In the samples the HCA sees, the residuals drop 30–60×** at 7, 11, 13,
  17 and 19, to 1–6 µA. The 5th had no v1 floor (its LUT pattern cannot
  move 100 Hz onto 500 Hz) and stays at 4–5 µA.
* The HCA injection now matches the dead-time theory to within 0.4 % at
  every order. In v1 the 13th and 19th were off by −3 % and +9 %, because
  they also had to cancel the spurious term.
* The small torque lines at 800 Hz and 2000 Hz disappear. The v1 README
  had attributed them to the negative-sequence part of the DDS-floor
  residuals, and this confirms it. The 12·fe line falls from 0.134 to
  0.003 mN·m.
* Convergence (τ, R²), the stability picture, the overshoots and the ±8 V
  margin are unchanged, so the gain-rule conclusions below still hold.

### The next floor

There are three levels:

1. **The library itself**: 0.02–0.05 µA (`lut_floor.c`, pure 4.97 A
   fundamental, max over phase). This is float32 rounding in the table
   values and in the sliding sum. It is 2–4 orders of magnitude below
   anything in the run.
2. **Convergence**: the tick-sampled residuals (1–6 µA) equal the HCA's own
   error 2|E_k|, whose window means are 2–7 µA. That error is still
   decaying with τ ≈ 33–47 ms at the end of the run (2|E_k| at 0.70 s:
   2.2 / 0.7 / 0.7 / 2.2 / 1.5 / 3.3 µA). A longer run would lower it
   further. It is not a resolution limit.
3. **Raw current between the samples**: the raw (1 MHz) FFT keeps
   0.021–0.031 mA at 7–19 and 0.061 mA at the 5th. That is 4–24× the
   sampled residual. It is the part of the continuous current that is not
   visible in the PWM-synchronous samples, which are all the HCA can act
   on. This was already visible in v1 at the 5th (0.058 raw vs. 0.005 mA
   sampled). It is now the dominant floor in the raw spectrum. The raw 5th
   is 0.058 → 0.061 mA (+5 %) and the untargeted 3rd 0.005 → 0.010 mA. Both
   are within this sampling gap, and neither was targeted at the sample
   level.

### HCA injection vs. dead-time theory, and convergence

The injection is 2|U_k| on α, as a window mean. The fitted τ comes from
ln(2|E_k|) over 0.37–0.50 s, after the ramp ends at 0.35 s. The predicted τ
is `1/Re(Ki·X)` without the Kp path; the τ = 40 ms design applies only for an
exact plant.

| k | theory (4/π)·9.3/k | 2\|U_k\| 5/7 (v1) | 2\|U_k\| 6h | τ 5/7 (v1) | **τ 6h** (R²) | τ predicted, model / data X | 2\|E_k\| at 0.60 → 0.70 s |
|---|---|---|---|---|---|---|---|
| 5 | 2.368 V | 2.376 | 2.379 | 36.4 ms | 36.5 (1.000) | 40.0 / 37.4 | 12.8 → 2.2 µA |
| 7 | 1.692 V | 1.682 | 1.699 | 34.0 ms | 33.4 (0.998) | 40.0 / 33.6 | 9.8 → 0.7 µA |
| 11 | 1.076 V | — | 1.080 | — | 38.7 (0.999) | 45.1 / 40.5 | 6.8 → 0.7 µA |
| 13 | 0.911 V | — | 0.914 | — | 42.2 (0.999) | 48.9 / 42.1 | 12.3 → 2.2 µA |
| 17 | 0.697 V | — | 0.698 | — | 39.9 (0.999) | 50.9 / 42.8 | 4.7 → 1.5 µA |
| 19 | 0.623 V | — | 0.623 | — | 47.0 (0.998) | 55.4 / 45.5 | 13.4 → 3.3 µA |

* **Stability of the user's method: stable for every harmonic.**
  * All six 2|E_k| decay monotonically and log-linearly (R² ≥ 0.998), with
    no oscillation (see `foc_hca_v2_cikis.png`).
  * The 2|U_k| trajectories settle without ringing. Because the phase error
    makes the phasor spiral in, the magnitudes overshoot their final values
    slightly: the 19th by 3.0 % (peak 0.642 V at 0.475 s, final 0.623 V),
    the 17th by 0.5 % and the 13th by 0.3 %. The 5th/7th/11th show no
    overshoot (< 0.02 %). The overshoots are the same as with v1, so they
    come from the phase error, not from the library.
  * The measured τ (39–47 ms for 11–19) matches the prediction from the
    data plant to within 3 ms.
  * No harmonic diverged or oscillated, so the optional extra run with
    model-based phase for some harmonics was **not** done.
* The 19th is the slowest. Its HCA error 2|E19| is still falling inside
  the window (13.4 → 3.3 µA). Its output has settled.
* **Increment clamp** (`hca_lib.h`). One increment must satisfy
  `|Ki·E·Ts| < 2⁻⁹`, i.e. |Ki·E| < 58.6 per component at 33.3 µs.
  * From the logged E, the peak of |Ki|·|E| during the 0.30–0.37 s ramp
    is 132 (5th), 97 (7th), 63 (11th), 55 (13th), 50 (17th) and 47 (19th).
  * So the 5th/7th (as in FOC_HCA) and the 11th may have been clamped
    briefly during the ramp. This is inferred from E; the clamp was not
    observed directly.
  * The cause is the fundamental being amplitude-modulated by the input
    ramp (FOC_HCA open point 6). Convergence is unaffected.
* **±8 V limit.** The total output peaks at 5.71 V (α) and 5.53 V (β)
  over the whole run, and no sample reaches 8 V. Σ 2|U_k| = 7.39 V would
  be the worst case if all peaks lined up; they do not.

### The v1 DDS floor (history: why the 13th/19th stayed at about 0.2 mA)

With v1, the HCA's own errors 2|E_k| reached the µA level, yet the real
phase current kept 0.04–0.25 mA at the targeted orders. In the
tick-sampled current these residuals were 0.005 / 0.093 / 0.057 / 0.196 /
0.047 / 0.246 mA for 5/7/11/13/17/19.

`lut_floor.c` runs the library with zero gains on a pure 4.968 A, 100 Hz
sine (no harmonics), gated by the deck's `hca_ctl` ramp, for 0.7 s. It
gives the spurious disperser outputs 2|E_k|. With v1 these matched the
residuals:

| k | 5 | 7 | 11 | 13 | 17 | 19 |
|---|---|---|---|---|---|---|
| v1: spurious 2\|E_k\| from a pure fundamental | 0.000 mA | 0.092 | 0.056 | 0.200 | 0.048 | 0.244 |
| v1: residual in the sampled current, 6 harmonics | 0.005 mA | 0.093 | 0.057 | 0.196 | 0.047 | 0.246 |
| **v2**: spurious 2\|E_k\| from a pure fundamental | 0.00001 mA | 0.00002 | 0.00003 | 0.00001 | 0.00004 | 0.00002 |

The v1 cross-check fed the harness the run's own tick-sampled
`−i_a·hca_ctl`. It reproduced the logged final 2|E_k| (13th/17th/19th:
2.2 / 1.2 / 3.3 µA against 2.1 / 1.5 / 3.6 µA logged). Without the
`hca_ctl` gate it did not, because the disperser's running sum keeps a
small trace of inputs older than one window.

* The cause was v1's DDS phasor: `HCA_getPhasor` read the 4096-entry sine
  LUT with a **truncated** index and no interpolation.
* The LUT index advances k·4096/300 = k·1024/75 entries per tick, so its
  truncation error repeats every 75/gcd(k, 75) ticks:
  * every 15 ticks (2 kHz) for the 5th. A 2 kHz pattern cannot move the
    100 Hz fundamental onto 500 Hz, so there was no leakage;
  * every 75 ticks (400 Hz) for 7, 11, 13, 17 and 19. 100 Hz ± m·400 Hz
    lands on each of those orders, so the 5 A fundamental leaked into the
    channel.
* The HCA drives the total E_k (true harmonic plus spurious term) to zero,
  so the true current kept a k-th harmonic equal to the spurious one.
* Rounding the v1 index alone would not have fixed it. v2's DDS fallback
  rounds the index (forced with `-DHCA_ENABLE_NS_GRID=0`), and it gives
  0.007 / 0.092 / 0.032 / 0.204 / 0.015 / 0.243 mA (max over phase). That
  removes the mean offset but not the 75-tick pattern. Only the exact Ns
  grid does.

### Other observations

* The 23rd/25th are not targeted and rise by about 3 % against HCA off.
  They dominate THD(2..40): 2.2 and 2.0 mA.
* With v1 there were small torque lines at 800 Hz (~0.05 mN·m) and
  2000 Hz (~0.14 mN·m). With v2 they are gone (0.0002 / 0.0012 mN·m, see
  the before/after table). That confirms they were the negative-sequence
  part of the DDS-floor residuals: the α and β HCAs left independent
  spurious residuals, e.g. 19th negative sequence → 20·fe in dq.

## Open points

1. **The phase is still an assumption.** It works here because every phase
   error is under ±40° (model) or ±30° (data). At other operating points
   (speed, current-loop bandwidth, delay) the plant phase at high orders
   moves quickly: the model phase changes by about 2–3.5° per harmonic
   order here (−44° at the 11th, −65° at the 19th).
   Use the 28.91° rule only after checking that the phase error stays well
   inside ±90°. Logging the complex E_k/U_k, or the data-plant method used
   above, would give the phase directly.
2. ~~Residual floor from `hca_lib.c`'s DDS LUT~~: **resolved by library
   v2** (see "Kütüphane v2"). The v2 exactness needs fs/fe to be an integer.
   At a non-integer ratio the library falls back to the rounded DDS path
   and the v1-sized floor returns. The window then also no longer spans a
   whole period.
3. Against the data plant, the model underestimates |X| by 8–19 % and
   over-predicts the phase lag at 11–19 by 5–12°. **The cause has not been
   identified.** One observation: the data |X| is nearly equal within the
   11/13 pair (0.0064 / 0.0063), which shares a dq frequency (12·fe). That
   hints that a sequence (dq) view of the plant may fit better than the
   α→α model, but this was not tested. FOC_HCA's 5th gain is also about
   6° off against the data, which is harmless.
4. The increment clamp may act on the 5th, 7th and 11th during the ramp.
   FOC_HCA's suggestion to gate the input with a step and ramp only the
   output still applies.
5. Same scenario limits as FOC_HCA: 1500 rpm, ideal PWM-synchronous current
   sensing, and the compressed trajectory.
6. The 5/7-only comparison column is still FOC_HCA's v1 run (see "How to
   run").
