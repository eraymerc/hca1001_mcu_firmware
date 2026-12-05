// ─────────────────────────────────────────────────────────────────────────────
//  hca_wrapper.hpp — flat C-ABI wrapper around the firmware's HCA library
//
//  Hover's `extern func` only passes primitive types (double, float, int,
//  unsigned, pointers), while hca_lib.c works on an HCA_Handle_t struct and
//  Complex_t gains. This header exposes the library as a handful of plain
//  functions keyed by an integer instance id, so foc_hca.hvr can declare them
//  with `extern func` and call them from its clocked (40 kHz) controller.
//
//  The implementation is in hca_wrapper.cpp, which #includes the UNMODIFIED
//  hca_lib.c copied from the single-phase STM32 firmware
//  (hca1001-stm32g474re-1faz/Core/Src/hca_lib.c). Hover's compile step links
//  hca_wrapper.cpp automatically because it sits next to this header
//  (`importc "hca_wrapper.hpp"` -> sibling hca_wrapper.cpp is added to the
//  zig c++ command line, and this directory goes on the include path).
//
//  The call sequence mirrors the firmware's main.c:
//      HCA_Init(&hca, fundamental_freq, switching_freq, oversample_ratio,
//               output_limit);
//      HCA_Add_Channel(&hca, order, kp, ki);      // once per harmonic
//      ... every control-ISR sample:  u = HCA_Process(&hca, error);
//      HCA_reset_accumulators(&hca);              // on a reset command
//
//  One instance per scalar signal: the MATLAB model runs one HCA block on the
//  alpha-axis current error and one on the beta-axis error, so foc_hca.hvr
//  uses id 0 (alpha) and id 1 (beta).
// ─────────────────────────────────────────────────────────────────────────────
#ifndef HCA_WRAPPER_HPP
#define HCA_WRAPPER_HPP

#ifdef __cplusplus
extern "C" {
#endif

/** Number of independent HCA instances the wrapper holds (ids 0..N-1). */
#define HCA_WRAP_MAX_INSTANCES 4

/**
 * HCA_Init on instance `id`. Same arguments as the firmware:
 *   fund_freq    fundamental (electrical) frequency the DDS and the window
 *                lock to, Hz
 *   switch_freq  PWM frequency, Hz
 *   oversample   control samples per PWM period (2 = 40 kHz at 20 kHz PWM)
 *   out_limit    symmetric output / integrator limit (here: volts)
 * Clears all channels. Returns the disperser window length in samples
 * (fs / fund_freq, truncated as the library does), or -1 for a bad id.
 */
int hca_init(int id, double fund_freq, double switch_freq, int oversample,
             double out_limit);

/** HCA_Add_Channel with rectangular complex gains. Returns the channel index,
 *  -1 for a bad id or when the instance is full. */
int hca_add_channel(int id, int order,
                    double kp_re, double kp_im, double ki_re, double ki_im);

/** Same, gains given as magnitude and angle in radians (HCA_POLAR_RAD). */
int hca_add_channel_polar(int id, int order,
                          double kp_mag, double kp_rad,
                          double ki_mag, double ki_rad);

/** One control sample: HCA_Process(&hca[id], error).
 *
 *  `tick` is the caller's sample counter (a Hover `state int` that advances by
 *  one per clock tick). Hover rolls a clocked module's `state` back when the
 *  solver rejects a step and then runs the same tick again; the HCA handle
 *  lives in C and would otherwise advance twice (DDS phase, delay line,
 *  integrators). So: a NEW tick value snapshots the handle and then
 *  processes; a REPEATED tick value first restores the snapshot, i.e. the
 *  retry recomputes the sample from the same state, exactly once in effect.
 *  Pass a tick that grows by one per call; it must not go backwards. */
double hca_step(int id, int tick, double error);

/** Bookkeeping for the run log: total HCA_Process calls on `id`, and how many
 *  of them were repeats of an already-processed tick (rolled back). */
int hca_calls(int id);
int hca_repeats(int id);

/** HCA_reset_accumulators: integrators, disperser sums and delay line. */
int hca_reset(int id);

/** Diagnostics (read-only), channel `ch` = index returned by add_channel.
 *  part 0/1 = real/imag.
 *    hca_integ: PI integrator state (the slowly converging harmonic phasor)
 *    hca_disp : disperser output E (sliding-DFT phasor of the error) */
double hca_integ(int id, int ch, int part);
double hca_disp(int id, int ch, int part);

#ifdef __cplusplus
}
#endif

#endif /* HCA_WRAPPER_HPP */
