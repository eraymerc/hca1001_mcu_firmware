/**
 * @file hca_lib.h
 * @author Eray Mercan
 *
 * @brief High-performance C implementation of the Harmonic Control Arrays (HCA) method.
 *
 * This library implements the Harmonic Control Arrays (HCA) controller using
 * parallel complex PI controllers operating in rotating reference frames.
 * The implementation is optimized for real-time embedded systems using
 * lookup-table-based phasor generation: an exact per-handle table on the
 * sample grid when fs/fe is an integer (v2), and a DDS + sine LUT fallback
 * otherwise. See hca_lib.c for the version history.
 *
 * ---
 * Algorithm attribution:
 *
 * The Harmonic Control Arrays (HCA) method implemented in this library is based on:
 *
 * Murat Doğruel and Hasan Hüseyin Çelik,
 * "Harmonic Control Arrays Method With a Real Time Application to Periodic Position Control,"
 * IEEE Transactions on Control Systems Technology, vol. 19, Issue: 3, May 2011.
 * DOI: 10.1109/TCST.2010.2048110
 *
 * ---
 * License:
 *
 * This project is licensed under the MIT License.
 * See the LICENSE file in the repository root for full license text.
 *
 */

#ifndef INC_HCA_LIB_H_
#define INC_HCA_LIB_H_

#include <stdint.h>
#include <math.h>

/* ============================================================================
 * CONFIGURATION
 * ============================================================================
 */

/**
 * @brief Maximum number of harmonic channels processed in parallel.
 *
 * Raised so orders up to the 50th can be given their own channel. Slots are
 * statically reserved (80 bytes each) but only become active when main()
 * registers them with HCA_Add_Channel, so this is purely a ceiling: the
 * per-sample cost tracks active_channel_count, not this number.
 *
 * That per-sample cost is the real constraint. HCA_Process walks every active
 * channel inside the 40kHz control ISR, which has roughly 4250 cycles at
 * 170MHz, so registering many orders eats the budget quickly. The set of
 * channels is deliberately fixed at boot -- the host can retune gains over the
 * link, but never add a channel and change the ISR's workload at runtime.
 */
#define MAX_HARMONICS 50

/**
 * @brief DDS sine lookup table resolution in bits.
 *
 * The table (HCA_sin_table, 2^LUT_BITS floats) is generated at build time in
 * hca_sin_table.h and is const, i.e. it lives in flash. It is used by the DDS
 * fallback path and by HCA_getPhasor / HCA_fastSin / HCA_fastCos. Changing
 * LUT_BITS requires regenerating hca_sin_table.h (a _Static_assert checks it).
 */
#define LUT_BITS 12

/** @brief Lookup table size (2^LUT_BITS) */
#define LUT_SIZE  (1 << LUT_BITS)

/** @brief Mask for LUT index wrapping */
#define LUT_MASK  (LUT_SIZE - 1)

/**
 * @brief Maximum disperser window size.
 *
 * This buffer implements the z^-d delay line used in the disperser block.
 * Must be a power of two to enable efficient modulo indexing.
 */
#define MAX_WINDOW_SIZE 4096

/** @brief Mask for disperser circular buffer indexing */
#define WINDOW_MASK     (MAX_WINDOW_SIZE - 1)

/**
 * @brief Phase lead compensation multiplier, in samples.
 *
 * Advances every channel's reference phasor by this many samples
 * (k * multiplier * 2*pi/N for harmonic k). It applies to the disperser and
 * the assembler alike, since both use the same phasor.
 * On the Ns-grid path (HCA_REF_MODE_NS_GRID) it is rounded to a whole number
 * of samples, because only grid phases are exact there.
 */
#define HCA_DELAY_COMPENSATION_MULTIPLIER 0.0f

/* ----------------------------------------------------------------------------
 * Reference phasor generation (v2)
 * ----------------------------------------------------------------------------
 *
 * With N = fs/fe an integer Ns, harmonic k is only ever needed at the phases
 * 2*pi*k*n/Ns. HCA_Init then builds one table of e^{j*2*pi*m/Ns}, shared by all
 * channels of the handle, and each channel keeps an integer index
 * (k*n) mod Ns into it. The reference angle is exact; only the float32
 * rounding of the table values remains (|error| ~1e-7). This is
 * HCA_REF_MODE_NS_GRID.
 *
 * Storage covers half a period, m = 0..Ns/2 (cos in .real, sin in .imag).
 * The other half is the complex conjugate, e^{-j*theta} = conj(e^{j*theta}),
 * so the table is exact for EVERY Ns, including Ns that are not a
 * multiple of 4 (where cos cannot be read from the sine table at +Ns/4).
 * That costs HCA_REF_TABLE_LEN * 8 bytes = ~16 KB per handle, the same as a
 * single full-period sine table.
 *
 * If N is not an integer (see HCA_NS_INT_TOL), or HCA_ENABLE_NS_GRID is 0,
 * the handle falls back to the v1 DDS path (32-bit phase accumulator into
 * HCA_sin_table), with the LUT index now ROUNDED instead of truncated. This is
 * HCA_REF_MODE_DDS. HCA_GetRefMode() / HCA_GetRefNs() tell which is active.
 */

/** @brief Reference mode: DDS phase accumulator + rounded 4096-entry LUT (fallback) */
#define HCA_REF_MODE_DDS      0U
/** @brief Reference mode: exact table on the sample grid, Ns = fs/fe integer */
#define HCA_REF_MODE_NS_GRID  1U

/**
 * @brief Set to 0 to force the DDS fallback path for every handle.
 */
#ifndef HCA_ENABLE_NS_GRID
#define HCA_ENABLE_NS_GRID 1
#endif

/**
 * @brief Relative tolerance for treating N = fs/fe as the integer Ns.
 *
 * The grid path is used when |N - Ns| <= HCA_NS_INT_TOL * Ns, Ns = round(N),
 * 2 <= Ns <= MAX_WINDOW_SIZE. N is computed in float32 (loop_freq / fund_freq),
 * so even an fe chosen as fs/Ns lands a few ulp (~1e-7 relative) away from Ns;
 * 1e-5 accepts that with a wide margin. The reference then runs at exactly
 * fs/Ns, which differs from the requested fe by at most 10 ppm.
 */
#ifndef HCA_NS_INT_TOL
#define HCA_NS_INT_TOL 1.0e-5f
#endif

/** @brief Entries of the per-handle half-period phasor table (m = 0..MAX_WINDOW_SIZE/2) */
#define HCA_REF_TABLE_LEN ((MAX_WINDOW_SIZE / 2) + 1)

/**
 * @brief Fixed-point PI integrator format.
 *
 * The integrator is held in int64 with HCA_INTEG_FRAC_BITS fractional bits,
 * LSB = 2^-40 ~ 9.1e-13. A float integrator sitting near 1.0 has an ulp of
 * ~6e-8, so any per-sample increment Ki*e*Ts below ~3e-8 was rounded away and
 * the integrator stalled -- a dead band whose exact resting point depended on
 * how the compiler fused the multiply-adds. Integer addition is exact, so the
 * integrator now keeps every increment and gives the same result with any
 * compiler or flag set.
 *
 * Limits that follow from the format:
 *  - one increment |Ki*e*Ts| must stay under 2^31 LSB = 2^-9 ~ 1.95e-3
 *    (at Ts = 25us that is |Ki*e| < 78); anything larger saturates;
 *  - |output_limit| must stay under 2^(31 + OUT_SHIFT - FRAC_BITS) = 128,
 *    because the integrator is read back through an int32 after
 *    >> HCA_INTEG_OUT_SHIFT. HCA_Init clamps it.
 * The read-back resolution is 2^-24 ~ 6e-8, far below one PWM count
 * (1/4250 ~ 2.4e-4), so nothing is lost on the way out.
 */
#define HCA_INTEG_FRAC_BITS 40
#define HCA_INTEG_OUT_SHIFT 16


/* ============================================================================
 * TYPE DEFINITIONS
 * ============================================================================
 */

/**
 * @brief Complex number representation.
 *
 * Used throughout the HCA implementation to represent signals
 * in rotating reference frames (dq-domain).
 */
typedef struct {
    float real; /**< Real component */
    float imag; /**< Imaginary component */
} Complex_t;


/* ============================================================================
 * MAGNITUDE / PHASE GAIN NOTATION
 * ============================================================================
 *
 * Tuning is done in polar form -- "how much gain, at what angle" -- while the
 * controller consumes rectangular Complex_t values.  The macros below let the
 * gains be written the way they are reasoned about and converted to
 * real/imaginary at compile time, so the ISR pays nothing for the notation.
 *
 * On GCC/Clang the __builtin_ trig functions of constant arguments are folded
 * by the front end, even at -O0, which is what makes these usable in static
 * initializers.  On other toolchains they fall back to libm cosf/sinf, which
 * still works for automatic variables but is then a runtime call to cos/sin.
 */

#if defined(__GNUC__) || defined(__clang__)
  #define HCA_COS_(x) __builtin_cos(x)
  #define HCA_SIN_(x) __builtin_sin(x)
#else
  #define HCA_COS_(x) cos(x)
  #define HCA_SIN_(x) sin(x)
#endif

/** @brief Degrees-to-radians conversion factor (double, for compile-time math) */
#define HCA_DEG2RAD 0.017453292519943295

/**
 * @brief Brace initializer for a Complex_t gain given in magnitude and degrees.
 *
 * Example:
 * @code
 * Complex_t kp1 = HCA_POLAR_DEG(0.5010f, -3.43f);   // |Kp| = 0.501, angle -3.43 deg
 * Complex_t ki1 = HCA_POLAR_DEG(0.8433f,  4.47f);
 * @endcode
 *
 * @param mag     Gain magnitude (>= 0)
 * @param deg     Gain phase in degrees
 */
#define HCA_POLAR_DEG(mag, deg)                                                \
    { (float)((double)(mag) * HCA_COS_((double)(deg) * HCA_DEG2RAD)),           \
      (float)((double)(mag) * HCA_SIN_((double)(deg) * HCA_DEG2RAD)) }

/**
 * @brief Brace initializer for a Complex_t gain given in magnitude and radians.
 */
#define HCA_POLAR_RAD(mag, rad)                                                \
    { (float)((double)(mag) * HCA_COS_((double)(rad))),                        \
      (float)((double)(mag) * HCA_SIN_((double)(rad))) }

/**
 * @brief Compound-literal forms, usable directly as function arguments.
 *
 * Example:
 * @code
 * HCA_Add_Channel(&hca, 1, HCA_POLAR_DEG_C(0.501f, -3.43f),
 *                          HCA_POLAR_DEG_C(0.843f,  4.47f));
 * @endcode
 */
#define HCA_POLAR_DEG_C(mag, deg) ((Complex_t)HCA_POLAR_DEG(mag, deg))
#define HCA_POLAR_RAD_C(mag, rad) ((Complex_t)HCA_POLAR_RAD(mag, rad))


/**
 * @brief Per-harmonic HCA channel structure.
 *
 * Each channel corresponds to one harmonic order (k·ω₀) and implements:
 * - Reference phase tracking (Ns-grid index, or DDS fallback)
 * - Disperser (modulation + sliding window integration)
 * - Complex PI controller
 * * @note For 0th harmonic (DC):
 * - Phase is constant (0 rad).
 * - Disperser window length is equal to the fundamental period (to average out AC).
 * - Assembler gain is 1.0 (instead of 2.0).
 */
typedef struct {

    /** Harmonic order (0 = DC, 1 = fundamental, 3 = 3rd harmonic, etc.) */
    uint8_t harmonic_order;

    /**
     * Ns-grid path: current table index, (k*n + delay offset) mod Ns, in
     * [0, Ns). Advanced by ref_step before use, every sample. Part of the
     * handle, so a memcpy snapshot of the handle captures it.
     */
    uint16_t ref_idx;

    /** Current Value */
    Complex_t current_val;

    /**
     * Kahan compensation for current_val: the low-order part that rounding
     * dropped from the last addition, fed back into the next one. Keeps the
     * never-decaying sliding-DFT sum from drifting by accumulated rounding error.
     */
    Complex_t current_val_comp;

    /* ---------------- CONTROL PARAMETERS ---------------- */

    /** Complex proportional gain (Kp) */
    Complex_t Kp;

    /** Complex integral gain (Ki) */
    Complex_t Ki;

    /**
     * Integrator state of the complex PI controller, as float. Read-only view
     * of integ_fx_real/imag, refreshed every sample -- watch this one in the
     * debugger; writing it has no effect on the controller.
     */
    Complex_t integrator_state;

    /** Fixed-point integrator, see HCA_INTEG_FRAC_BITS. This is the real state. */
    int64_t integ_fx_real;
    int64_t integ_fx_imag;

    /* ---------------- DDS PHASE TRACKING (fallback path) ----------------
     * Computed in both modes, but only advanced/used in HCA_REF_MODE_DDS. */

    /** Current DDS phase accumulator (32-bit) */
    uint32_t current_angle;

    /** Phase increment per sample (Δθ = ω·Ts·2^32) */
    uint32_t angle_step;

    /* ---------------- Ns-GRID PHASE TRACKING ---------------- */

    /** Ns-grid path: per-sample index increment, k mod Ns */
    uint16_t ref_step;

    /** DDS path: delay-compensation phase offset, angle_step * multiplier */
    uint32_t dds_comp;

} HCA_Channel_t;


/**
 * @brief Top-level HCA controller handle.
 *
 * Contains global configuration and an array of harmonic channels.
 * The user interacts with the controller exclusively through this handle.
 */
typedef struct {

    /** Array of harmonic control channels */
    HCA_Channel_t channels[MAX_HARMONICS];

    /** Number of active harmonic channels */
    uint8_t active_channel_count;

    /** Fundamental frequency of the periodic signal (Hz) */
    float fundamental_freq;

    /** Sampling period of the control loop (seconds) */
    float sampling_time;

    /** Output saturation limit (symmetric) */
    float output_limit;

    /** Ts * 2^HCA_INTEG_FRAC_BITS: turns Ki*e straight into an integrator increment */
    float integ_step_scale;

    /** Integrator anti-windup limit (= output_limit) in fixed-point units */
    int64_t integ_limit_fx;

    /* ---------------- DISPERSER BLOCK ----------------
     *
     * Implements:
     * - Modulation into rotating frame
     * - Sliding window integration
     * - (1 - z^-d) structure
     */
    
    /** Circular buffer implementing the z^-d delay line */
    float buffer[MAX_WINDOW_SIZE];

    /** Current write index of the circular buffer */
    uint16_t buf_head;

    /** Effective window length (number of samples) */
    uint16_t window_len;

    /**
     * Precomputed reciprocal of window length (1/Ns).
     * Division is significantly slower than multiplication on MCUs,
     * so this value is stored explicitly for performance reasons.
     */
    float inv_window_len;

    /* ---------------- REFERENCE PHASORS (v2) ---------------- */

    /** HCA_REF_MODE_NS_GRID or HCA_REF_MODE_DDS, set by HCA_Init */
    uint8_t ref_mode;

    /** Ns-grid path: Ns = fs/fe (0 in DDS mode) */
    uint16_t ref_ns;

    /** Ns-grid path: Ns/2 (floor), the last stored table entry */
    uint16_t ref_half;

    /**
     * Ns-grid path: ref_table[m] = cos(2*pi*m/Ns) + j*sin(2*pi*m/Ns),
     * m = 0..Ns/2, filled by HCA_Init (sinf/cosf, argument reduced to <= pi/4).
     * Index i > Ns/2 reads conj(ref_table[Ns - i]).
     */
    Complex_t ref_table[HCA_REF_TABLE_LEN];

} HCA_Handle_t;


/* ============================================================================
 * FUNCTION PROTOTYPES
 * ============================================================================
 */

/**
 * @brief Initialize the HCA controller.
 *
 * Selects the reference path from N = (switch_freq * oversample_ratio) / fund_freq:
 * - N within HCA_NS_INT_TOL of an integer Ns in [2, MAX_WINDOW_SIZE]
 *   (and HCA_ENABLE_NS_GRID): HCA_REF_MODE_NS_GRID, window_len = Ns, and the
 *   half-period phasor table is built here (Ns/2+1 sinf/cosf pairs; keep
 *   this call out of the ISR).
 * - otherwise: HCA_REF_MODE_DDS, window_len = (uint16_t)N, as in v1.
 * Query the result with HCA_GetRefMode() / HCA_GetRefNs().
 *
 * @param hca Pointer to HCA handle
 * @param fund_freq Fundamental frequency (Hz)
 * @param switch_freq Base switching / ISR frequency (Hz)
 * @param oversample_ratio Oversampling factor applied to switch_freq
 * @param out_limit Symmetric output saturation limit
 */
void HCA_Init(HCA_Handle_t *hca,
              float fund_freq,
              float switch_freq,
              uint8_t oversample_ratio,
              float out_limit);

/**
 * @brief Kept for source compatibility; does nothing since v2.
 *
 * The DDS sine table is now a compile-time const table in flash
 * (hca_sin_table.h), so there is nothing to build at run time. Calling it is
 * harmless, and HCA_fastSin/HCA_fastCos/HCA_getPhasor work without it.
 */
void HCA_CreateLUTs(void);

/**
 * @brief Generate a complex phasor from a DDS phase accumulator.
 *
 * Since v2 the LUT index is ROUNDED to the nearest of the 2^LUT_BITS entries
 * ((phase + 2^19) >> 20 for 12 bits), so the angle error is within
 * +-pi/4096 (+-0.77 mrad) and has zero mean; v1 truncated (0 .. -1.53 mrad).
 *
 * @param phase 32-bit phase accumulator value
 * @param complex Pointer to output complex phasor (cos + j·sin)
 */
void HCA_getPhasor(uint32_t phase, Complex_t* complex);

/**
 * @brief Fast sine evaluation using DDS LUT (rounded index, see HCA_getPhasor).
 *
 * @param phase 32-bit DDS phase
 * @return Sine of phase angle
 */
float HCA_fastSin(uint32_t phase);

/**
 * @brief Fast cosine evaluation using DDS LUT (rounded index, see HCA_getPhasor).
 *
 * @param phase 32-bit DDS phase
 * @return Cosine of phase angle
 */
float HCA_fastCos(uint32_t phase);

/**
 * @brief Add a harmonic control channel to the HCA controller.
 *
 * @param hca Pointer to HCA handle
 * @param order Harmonic order (1 = fundamental, 3 = 3rd harmonic, etc.)
 * @param kp Complex proportional gain
 * @param ki Complex integral gain
 */
void HCA_Add_Channel(HCA_Handle_t *hca,
                     uint8_t order,
                     Complex_t kp,
                     Complex_t ki);

/**
 * @brief Execute one HCA control step.
 *
 * This function must be called at a fixed sampling rate.
 *
 * @param hca Pointer to HCA handle
 * @param input_signal Real-valued input signal
 * @return Control output (real-valued)
 */
float HCA_Process(HCA_Handle_t *hca, float input_signal);

/**
 * @brief Update Kp and Ki gains of an existing harmonic channel at runtime.
 *
 * Finds the channel whose harmonic_order matches @p order and overwrites
 * its Kp and Ki.  Both components are written together so the channel never
 * runs with a mixed old/new gain set.
 *
 * Thread-safety note: on Cortex-M4 each float write is a single STR
 * instruction (atomic for aligned 32-bit values).  Writing a Complex_t
 * (two floats) is NOT atomic.  The caller must ensure this runs from the
 * main loop, not from the ADC ISR.  At worst one HCA_Process call may see
 * the new Kp with the old Ki — which causes a single glitched output sample.
 * For gain-tuning purposes this is acceptable.
 *
 * @param hca   Pointer to HCA handle
 * @param order Harmonic order to update (must already exist via HCA_Add_Channel)
 * @param kp    New complex proportional gain
 * @param ki    New complex integral gain
 */
void HCA_UpdateChannel(HCA_Handle_t *hca,
                       uint8_t       order,
                       Complex_t     kp,
                       Complex_t     ki);

void HCA_reset_accumulators(HCA_Handle_t* hca);


void HCA_reset_accumulators_fast(HCA_Handle_t* hca);

/**
 * @brief Which reference path HCA_Init selected for this handle.
 *
 * @return HCA_REF_MODE_NS_GRID (exact table, fs/fe integer) or
 *         HCA_REF_MODE_DDS (rounded-LUT fallback). HCA_REF_MODE_DDS for NULL.
 */
uint8_t HCA_GetRefMode(const HCA_Handle_t *hca);

/**
 * @brief Ns = fs/fe of the Ns-grid path, or 0 if the handle uses the DDS path.
 */
uint16_t HCA_GetRefNs(const HCA_Handle_t *hca);

#endif /* INC_HCA_LIB_H_ */