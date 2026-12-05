/**
 * @file hca_lib.c
 *
 * @par Version history
 * - v2 (2026-12): exact Ns-grid harmonic references. When fs/fe is an integer
 *   Ns, HCA_Init builds one half-period table e^{j*2*pi*m/Ns} per handle and
 *   every channel indexes it with an integer counter (k*n) mod Ns, so the
 *   reference angle is exact (only float32 rounding of the table values is
 *   left). Non-integer fs/fe falls back to the v1 DDS path with a ROUNDED LUT
 *   index; HCA_GetRefMode() reports the active path. The 4096-entry sine LUT
 *   is a compile-time const table in flash (hca_sin_table.h, needs to sit next
 *   to hca_lib.h); HCA_CreateLUTs() is now a no-op. Public API unchanged
 *   apart from the two new query functions.
 *   Why: the truncated 12-bit LUT index of v1 has a one-sided phase error of
 *   0 .. -1.53 mrad, through which a large fundamental leaks into the harmonic
 *   channels (~0.05-0.24 mA from 5 A at the 7/11/13/17/19th in the FOC
 *   simulations).
 * - v1: DDS with a 32-bit phase accumulator and a truncated 12-bit LUT index
 *   into a 4096-float RAM table. Backup: mcu_firmware/hca_lib_eski/.
 *
 * @brief
 * High-performance C implementation of the Harmonic Control Array (HCA)
 * controller using parallel complex PI controllers.
 *
 * @details
 * This library implements the Harmonic Control Array (HCA) control structure
 * using LUT-based trigonometric evaluation (exact Ns-grid table, or DDS
 * fallback) for deterministic real-time execution.
 *
 * The implementation focuses on clarity, numerical robustness, and suitability
 * for embedded real-time systems, while remaining portable to desktop platforms.
 *
 * @author
 * Eray Mercan
 *
 * @par Algorithm attribution
 * The control algorithm implemented in this file is based on:
 *
 * Murat Doğruel and Hasan Hüseyin Çelik,
 * "Harmonic Control Arrays Method With a Real Time Application to Periodic Position Control,"
 * IEEE Transactions on Control Systems Technology,
 * vol. 19, Issue: 3, May 2011.
 * DOI: 10.1109/TCST.2010.2048110
 *
 * ---
 * License:
 *
 * This project is licensed under the MIT License.
 * See the LICENSE file in the repository root for full license text.
 *
 */

#include "hca_lib.h"
#include <string.h>
#include <stdint.h>
#include <math.h>

/*
 * static const float HCA_sin_table[LUT_SIZE]: sin(2*pi*i/LUT_SIZE), generated
 * at build time (see the generator in the file), stored in flash. Used by the
 * DDS fallback path and HCA_getPhasor/HCA_fastSin/HCA_fastCos.
 */
#include "hca_sin_table.h"

_Static_assert(HCA_SIN_TABLE_BITS == LUT_BITS,
               "hca_sin_table.h does not match LUT_BITS; regenerate it");
_Static_assert(MAX_WINDOW_SIZE >= 2 && MAX_WINDOW_SIZE <= 32768,
               "Ns-grid indices are uint16_t and Ns + step must fit");

/** pi/4 as float, for the table build */
#define HCA_PI_4_F 0.785398163397448309616f

// ============================================================
// Internal complex math helper functions
// ============================================================

/**
 * @brief Add two complex numbers
 */
static inline Complex_t Complex_Add(Complex_t a, Complex_t b) {
    Complex_t res;
    res.real = a.real + b.real;
    res.imag = a.imag + b.imag;
    return res;
}

/**
 * @brief Multiply two complex numbers
 *
 * (a_r + j a_i) * (b_r + j b_i)
 */
static inline Complex_t Complex_Mult(Complex_t a, Complex_t b) {
    Complex_t res;
    res.real = (a.real * b.real) - (a.imag * b.imag);
    res.imag = (a.real * b.imag) + (a.imag * b.real);
    return res;
}

/**
 * @brief Scale a complex number by a real scalar
 */
static inline Complex_t Complex_Scale(Complex_t a, float scalar) {
    Complex_t res;
    res.real = a.real * scalar;
    res.imag = a.imag * scalar;
    return res;
}

// ============================================================
// Fixed-point integrator helpers (format: see HCA_INTEG_FRAC_BITS)
// ============================================================

_Static_assert(31 + HCA_INTEG_OUT_SHIFT - HCA_INTEG_FRAC_BITS >= 1,
               "integrator read-back word cannot hold +-1.0");

/** 1.0 in integrator units; a power of two, so exact as a float */
#define HCA_INTEG_ONE        ((float)(1ULL << HCA_INTEG_FRAC_BITS))

/** Weight of one LSB of the int32 read-back word */
#define HCA_INTEG_OUT_LSB    (1.0f / (float)(1UL << (HCA_INTEG_FRAC_BITS - HCA_INTEG_OUT_SHIFT)))

/** Largest |output_limit| whose fixed-point value still fits the read-back word */
#define HCA_INTEG_LIMIT_MAX  ((float)(1UL << (31 + HCA_INTEG_OUT_SHIFT - HCA_INTEG_FRAC_BITS)) - 1.0f)

/** Largest float below 2^31, the bound for a defined float -> int32 cast */
#define HCA_INT32_MAX_F      2147483520.0f

/**
 * @brief Float increment (already in integrator units) -> int32.
 *
 * Saturates first, since an out-of-range float -> int cast is undefined in C.
 * The cast truncates toward zero; the resulting bias is at most one LSB
 * (9e-13) per sample, i.e. ~4e-8 per second at 40kHz -- negligible.
 */
static inline int32_t Integ_Increment(float x) {
    if (x >  HCA_INT32_MAX_F) return  INT32_MAX;
    if (x < -HCA_INT32_MAX_F) return -INT32_MAX;
    return (int32_t)x;
}

static inline int64_t Integ_Clamp(int64_t v, int64_t limit) {
    if (v >  limit) return  limit;
    if (v < -limit) return -limit;
    return v;
}

/**
 * @brief Fixed-point integrator -> float.
 *
 * Goes through an int32 so the conversion is a single VCVT instead of a
 * soft-float int64 library call. |v| <= integ_limit_fx < 2^47, so the shifted
 * value always fits. Right-shifting a negative int64 is arithmetic on GCC.
 */
static inline float Integ_ToFloat(int64_t v) {
    return (float)(int32_t)(v >> HCA_INTEG_OUT_SHIFT) * HCA_INTEG_OUT_LSB;
}

static inline void Integ_Reset(HCA_Channel_t *ch) {
    ch->integ_fx_real = 0;
    ch->integ_fx_imag = 0;
    ch->integrator_state.real = 0.0f;
    ch->integrator_state.imag = 0.0f;
}

// ============================================================
// Kahan (compensated) summation for the disperser sum
// ============================================================

/*
 * Kahan summation only works if the compiler evaluates (t - s) - y literally.
 * -ffast-math / -Ofast let it "simplify" that to 0, which silently turns this
 * back into a plain float sum, so refuse to build that way.
 * FMA contraction (-ffp-contract=fast) is harmless here: it can only fuse the
 * product feeding x into y = x - comp, and y is then used consistently.
 */
#ifdef __FAST_MATH__
#error "hca_lib.c: Kahan summation is broken by -ffast-math / -Ofast"
#endif

/**
 * @brief *sum += x, carrying the rounding loss in *comp to the next call.
 *
 * The error of the running sum stays at a few ulp no matter how many terms
 * are added, instead of growing with the number of samples.
 */
static inline void Kahan_Add(float *sum, float *comp, float x) {
    float y = x - *comp;        // new term, plus what the last addition lost
    float t = *sum + y;         // rounded sum
    *comp = (t - *sum) - y;     // (what was really added) - (what we wanted)
    *sum = t;
}

static inline void Disperser_Reset(HCA_Channel_t *ch) {
    ch->current_val.real = 0.0f;
    ch->current_val.imag = 0.0f;
    ch->current_val_comp.real = 0.0f;
    ch->current_val_comp.imag = 0.0f;
}

// ============================================================
// Lookup table (DDS path)
// ============================================================

void HCA_CreateLUTs(void) {
    // Nothing to do since v2: HCA_sin_table is a const table generated at
    // build time (hca_sin_table.h). Kept so existing callers still compile.
}

// ============================================================
// DDS-based trigonometric helpers (fallback path, public helpers)
// ============================================================

/**
 * @brief 32-bit phase -> nearest LUT index (rounded, not truncated).
 *
 * Adding half an LUT step before the shift rounds to the nearest entry. The
 * add wraps modulo 2^32 like the phase itself, so a phase just below 2*pi
 * rounds to index 0 and the result is always in [0, LUT_SIZE).
 */
static inline uint32_t Dds_Index(uint32_t phase) {
    // The sum must be formed in uint32_t: with a 64-bit unsigned long (host
    // builds) "phase + 1UL" would not wrap and could yield LUT_SIZE.
    const uint32_t rounded = phase + (uint32_t)(1UL << (31 - LUT_BITS));
    return rounded >> (32 - LUT_BITS);
}

void HCA_getPhasor(uint32_t phase, Complex_t* complex) {
    // 1. Reduce 32-bit phase accumulator to the nearest LUT index
    uint32_t idx_sin = Dds_Index(phase);

    // 2. Cosine is sine shifted by +90 degrees
    uint32_t idx_cos = (idx_sin + (LUT_SIZE >> 2)) & LUT_MASK;

    complex->real = HCA_sin_table[idx_cos]; // cos(theta)
    complex->imag = HCA_sin_table[idx_sin]; // sin(theta)
}

float HCA_fastSin(uint32_t phase) {
    return HCA_sin_table[Dds_Index(phase)];
}

float HCA_fastCos(uint32_t phase) {
    uint32_t idx_cos = (Dds_Index(phase) + (LUT_SIZE >> 2)) & LUT_MASK;
    return HCA_sin_table[idx_cos];
}

// ============================================================
// Ns-grid reference phasors
// ============================================================

/**
 * @brief Fill ref_table[m] = e^{j*2*pi*m/ns}, m = 0..ns/2.
 *
 * Runs in HCA_Init only. The angle 2*pi*m/ns = (pi/4)*(8m/ns) is split into
 * an octant o = floor(8m/ns) and an exact integer remainder r, so sinf/cosf
 * only ever see an argument in [0, pi/4]. The argument error is then
 * ~1e-7 rad at most and the multiples of pi/4 (0, pi/4, pi/2, 3pi/4, pi)
 * come out exact or correctly placed, independent of how large m is.
 */
static void Ref_BuildTable(HCA_Handle_t *hca, uint32_t ns) {
    const uint32_t half = ns / 2u;
    const float inv_ns = 1.0f / (float)ns;

    for (uint32_t m = 0; m <= half; m++) {
        const uint32_t t = 8u * m;          // <= 4*ns
        const uint32_t o = t / ns;          // octant 0..4
        const uint32_t r = t - (o * ns);    // [0, ns)
        const float phi = ((float)r * inv_ns) * HCA_PI_4_F;        // theta - o*pi/4
        const float psi = ((float)(ns - r) * inv_ns) * HCA_PI_4_F; // (o+1)*pi/4 - theta
        float c, s;

        switch (o) {
        case 0:  c =  cosf(phi); s = sinf(phi); break;   // theta = phi
        case 1:  c =  sinf(psi); s = cosf(psi); break;   // theta = pi/2 - psi
        case 2:  c = -sinf(phi); s = cosf(phi); break;   // theta = pi/2 + phi
        case 3:  c = -cosf(psi); s = sinf(psi); break;   // theta = pi - psi
        default: c = -1.0f;      s = 0.0f;      break;   // theta = pi (m = ns/2, r = 0)
        }
        hca->ref_table[m].real = c;
        hca->ref_table[m].imag = s;
    }
}

/**
 * @brief Advance a channel's grid index by one sample and return its phasor.
 *
 * i <- (i + k mod Ns) mod Ns with a single conditional subtract (both terms
 * are < Ns). Entries past Ns/2 are the conjugates of the stored half:
 * e^{j*2*pi*i/Ns} = conj(e^{j*2*pi*(Ns-i)/Ns}).
 */
static inline Complex_t Ref_NextGrid(const HCA_Handle_t *hca, HCA_Channel_t *ch) {
    const uint32_t ns = hca->ref_ns;
    uint32_t i = (uint32_t)ch->ref_idx + ch->ref_step;
    if (i >= ns) i -= ns;
    ch->ref_idx = (uint16_t)i;

    const uint32_t half = hca->ref_half;
    const uint32_t j = (i <= half) ? i : (ns - i);
    Complex_t r = hca->ref_table[j];
    if (i > half) r.imag = -r.imag;
    return r;
}

/**
 * @brief Advance a channel's DDS accumulator by one sample and return its phasor.
 */
static inline Complex_t Ref_NextDds(HCA_Channel_t *ch) {
    ch->current_angle += ch->angle_step;
    Complex_t r;
    HCA_getPhasor(ch->current_angle + ch->dds_comp, &r);
    return r;
}

/** Delay compensation rounded to whole samples (Ns-grid path) */
static int32_t Delay_Samples(void) {
    return (int32_t)lroundf(HCA_DELAY_COMPENSATION_MULTIPLIER);
}

// ============================================================
// HCA core functions
// ============================================================

void HCA_Init(HCA_Handle_t *hca,
              float fund_freq,
              float switch_freq,
              uint8_t oversample_ratio,
              float out_limit) {

    if (oversample_ratio < 1) oversample_ratio = 1;

    hca->fundamental_freq = fund_freq;

    // Effective control loop frequency
    float loop_freq = switch_freq * (float)oversample_ratio;
    hca->sampling_time = 1.0f / loop_freq;

    hca->active_channel_count = 0;
    hca->output_limit = out_limit;

    // Fixed-point integrator scaling, computed once here (the float -> int64
    // cast is a library call, fine at init, avoided in the ISR)
    hca->integ_step_scale = hca->sampling_time * HCA_INTEG_ONE;
    float integ_limit = fabsf(out_limit);
    if (integ_limit > HCA_INTEG_LIMIT_MAX) integ_limit = HCA_INTEG_LIMIT_MAX;
    hca->integ_limit_fx = (int64_t)(integ_limit * HCA_INTEG_ONE);

    // Disperser
    float N = loop_freq / fund_freq; // N = T/T_s = f_s / f

    // Reference path: exact Ns grid if N is (within tolerance) an integer
    uint32_t ns = 0;
#if HCA_ENABLE_NS_GRID
    if ((N >= 1.5f) && (N < ((float)MAX_WINDOW_SIZE + 0.5f))) {   // false for NaN
        uint32_t n_round = (uint32_t)(N + 0.5f);
        if (fabsf(N - (float)n_round) <= (HCA_NS_INT_TOL * (float)n_round)) {
            ns = n_round;
        }
    }
#endif

    if (ns != 0u) {
        hca->ref_mode = HCA_REF_MODE_NS_GRID;
        hca->ref_ns = (uint16_t)ns;
        hca->ref_half = (uint16_t)(ns / 2u);
        hca->window_len = (uint16_t)ns;
        hca->inv_window_len = 1.0f / (float)ns;
        Ref_BuildTable(hca, ns);
    } else {
        // v1 behaviour: truncated window, reciprocal of the exact N
        hca->ref_mode = HCA_REF_MODE_DDS;
        hca->ref_ns = 0;
        hca->ref_half = 0;
        hca->window_len = (uint16_t)N;
        hca->inv_window_len = 1.0f / (float)N;
    }
    hca->buf_head = 0;

    // Clear circular buffer
    memset(hca->buffer, 0, sizeof(hca->buffer));

    // Reset all channels
    for (int i = 0; i < MAX_HARMONICS; i++) {

        hca->channels[i].harmonic_order = 0;

        Disperser_Reset(&hca->channels[i]);

        // PI integrator reset
        Integ_Reset(&hca->channels[i]);
    }
}

void HCA_Add_Channel(HCA_Handle_t *hca,
                     uint8_t order,
                     Complex_t kp,
                     Complex_t ki) {

    if (hca->active_channel_count >= MAX_HARMONICS) return;

    int idx = hca->active_channel_count;
    HCA_Channel_t *ch = &hca->channels[idx];

    ch->harmonic_order = order;
    ch->Kp = kp;
    ch->Ki = ki;

    // Harmonic frequency = order * fundamental
    float harmonic_freq = hca->fundamental_freq * (float)order;

    // DDS phase increment: phase += omega * Ts * 2^32
    // For 0th harmonic (DC), harmonic_freq is 0, so angle_step becomes 0 (constant phase).
    // Used only in HCA_REF_MODE_DDS.
    ch->angle_step = (uint32_t)((harmonic_freq * hca->sampling_time)
                                * 4294967296.0f);
    ch->current_angle = 0;
    // Delay compensation as a phase offset, wrapped modulo 2^32 in integer
    ch->dds_comp = (uint32_t)(int64_t)llroundf((float)ch->angle_step
                                               * HCA_DELAY_COMPENSATION_MULTIPLIER);

    // Ns-grid index: harmonic k advances k mod Ns table entries per sample.
    // The delay compensation (rounded to whole samples) is folded into the
    // starting index. Like current_angle, the index starts at "sample 0" and
    // is advanced before use, so the first HCA_Process call uses phase k*1.
    // DC (order 0): step 0, index 0, phasor 1 + j0.
    if (hca->ref_mode == HCA_REF_MODE_NS_GRID) {
        const int64_t ns = (int64_t)hca->ref_ns;
        const int64_t step = (int64_t)order % ns;
        int64_t start = (step * (int64_t)Delay_Samples()) % ns;
        if (start < 0) start += ns;
        ch->ref_step = (uint16_t)step;
        ch->ref_idx = (uint16_t)start;
    } else {
        ch->ref_step = 0;
        ch->ref_idx = 0;
    }

    // Disperser window: one fundamental period for every order (also DC),
    // hca->window_len, set in HCA_Init.

    // Reset PI integrator
    Integ_Reset(ch);

    hca->active_channel_count++;
}

/**
 * @brief Disperser + complex PI + assembler for one channel and one sample.
 *
 * @param rot_pos  the channel's reference phasor e^{j*k*w*t} for this sample
 * @return         the channel's contribution to the output
 */
static inline float Channel_Step(const HCA_Handle_t *hca, HCA_Channel_t *ch,
                                 float harmonic_step, Complex_t rot_pos) {

    // ====================================================
    // DISPERSER
    // ====================================================
    // Input -> Step -> Modulation

    // 1. Modulation: x * e^{-jωt}
    Complex_t modulated_val;
    modulated_val.real = harmonic_step * rot_pos.real;
    modulated_val.imag = harmonic_step * (-rot_pos.imag);

    // 2. Sliding-window sum, Kahan-compensated: the sum never decays,
    //    so plain float addition would let rounding error pile up.
    Kahan_Add(&ch->current_val.real, &ch->current_val_comp.real, modulated_val.real);
    Kahan_Add(&ch->current_val.imag, &ch->current_val_comp.imag, modulated_val.imag);

    // ====================================================
    // COMPLEX PI CONTROLLER
    // ====================================================
    // error_dq -> PI -> output_dq

    Complex_t error_dq = ch->current_val;

    // Proportional term
    Complex_t prop_term = Complex_Mult(ch->Kp, error_dq);

    // Integral term, fixed point: integrator += Ki*e*Ts
    // Ki*e*Ts is formed directly in integrator units (Ts*2^40 folded into
    // integ_step_scale) and accumulated in int64, where the sum is exact.
    Complex_t ki_term = Complex_Mult(ch->Ki, error_dq);
    float step_scale = hca->integ_step_scale;
    int64_t limit_fx = hca->integ_limit_fx;

    // Anti-windup saturation. No overflow possible before the clamp:
    // |state| <= 2^47 and |increment| < 2^31.
    ch->integ_fx_real = Integ_Clamp(
        ch->integ_fx_real + Integ_Increment(ki_term.real * step_scale),
        limit_fx);
    ch->integ_fx_imag = Integ_Clamp(
        ch->integ_fx_imag + Integ_Increment(ki_term.imag * step_scale),
        limit_fx);

    ch->integrator_state.real = Integ_ToFloat(ch->integ_fx_real);
    ch->integrator_state.imag = Integ_ToFloat(ch->integ_fx_imag);

    Complex_t output_dq =
        Complex_Add(prop_term, ch->integrator_state);

    // ====================================================
    // ASSEMBLER
    // ====================================================
    // Inverse modulation and harmonic reconstruction

    // 1. Rotate back: output_dq * e^{+jωt}
    Complex_t rotated_val =
        Complex_Mult(output_dq, rot_pos);

    // 2. Take real part and scale
    // SPECIAL CASE FOR DC (Order 0):
    // For AC harmonics, the complex phasor representation splits amplitude into
    // two counter-rotating vectors (Euler's formula), requiring a gain of 2.0
    // to reconstruct the original amplitude.
    // For DC (Order 0), there is no splitting (cos(0)=1), so the gain must be 1.0.
    float current_gain = (ch->harmonic_order == 0) ? 1.0f : 2.0f;

    return rotated_val.real * current_gain;
}

float HCA_Process(HCA_Handle_t *hca, float input_signal) {

    float total_u_t = 0.0f;

    // Disperser - harmonic step
    // e[n]-e[n-N]*(1/N)
    int32_t read_index = (hca->buf_head - hca->window_len) & WINDOW_MASK;
    float delayed_val = hca->buffer[read_index];
    float harmonic_step = (input_signal - delayed_val)*hca->inv_window_len;

    // Update circular buffer
    hca->buffer[hca->buf_head] = input_signal;
    hca->buf_head = (hca->buf_head + 1) & WINDOW_MASK;

    // The mode is fixed per handle, so test it once, outside the channel loop
    if (hca->ref_mode == HCA_REF_MODE_NS_GRID) {
        for (int i = 0; i < hca->active_channel_count; i++) {
            HCA_Channel_t *ch = &hca->channels[i];
            total_u_t += Channel_Step(hca, ch, harmonic_step, Ref_NextGrid(hca, ch));
        }
    } else {
        for (int i = 0; i < hca->active_channel_count; i++) {
            HCA_Channel_t *ch = &hca->channels[i];
            total_u_t += Channel_Step(hca, ch, harmonic_step, Ref_NextDds(ch));
        }
    }

    // Output saturation
    if (total_u_t > hca->output_limit)
        total_u_t = hca->output_limit;
    if (total_u_t < -hca->output_limit)
        total_u_t = -hca->output_limit;

    return total_u_t;
}

uint8_t HCA_GetRefMode(const HCA_Handle_t *hca) {
    if (!hca) return HCA_REF_MODE_DDS;
    return hca->ref_mode;
}

uint16_t HCA_GetRefNs(const HCA_Handle_t *hca) {
    if (!hca || (hca->ref_mode != HCA_REF_MODE_NS_GRID)) return 0;
    return hca->ref_ns;
}

void HCA_UpdateChannel(HCA_Handle_t *hca,
                       uint8_t       order,
                       Complex_t     kp,
                       Complex_t     ki)
{
    for (int i = 0; i < hca->active_channel_count; i++) {
        if (hca->channels[i].harmonic_order == order) {
            /*
             * Write Kp first, then Ki.  The ISR may read between these two
             * writes — see header note.  For tuning purposes this is fine.
             */
            hca->channels[i].Kp = kp;
            hca->channels[i].Ki = ki;
            return;
        }
    }
    /* order not found — silently ignore */
}

void HCA_reset_accumulators(HCA_Handle_t* hca) {
    if (!hca) return;

    hca->buf_head = 0;
        
    // Clear the entire sliding window buffer
    memset(hca->buffer, 0, sizeof(float) * MAX_WINDOW_SIZE);

    for (uint8_t i = 0; i < hca->active_channel_count; i++) {
        HCA_Channel_t* ch = &hca->channels[i];
        
        // 1. Reset Integrators
        Integ_Reset(ch);
        
        // 2. Reset Disperser State (Full Clear)
        Disperser_Reset(ch);

        //ch->current_angle = (uint32_t)0;
    }
}

void HCA_reset_accumulators_fast(HCA_Handle_t* hca) {
    if (!hca) return;
    hca->buf_head = 0;

    for (uint8_t i = 0; i < hca->active_channel_count; i++) {
        HCA_Channel_t* ch = &hca->channels[i];
        
        // 1. Reset Integrators
        Integ_Reset(ch);

        // 2. Reset Disperser Sum and Head
        // We reset the sum and head, but leave the buffer data as-is.
        // It will be overwritten as the head advances.
        Disperser_Reset(ch);

        //ch->current_angle = (uint32_t)0;

    }
}
