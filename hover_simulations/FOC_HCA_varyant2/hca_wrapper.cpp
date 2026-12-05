// ─────────────────────────────────────────────────────────────────────────────
//  hca_wrapper.cpp — implementation of hca_wrapper.hpp
//
//  Compiled by Hover's `zig c++ -std=c++20 -O3 -ffp-contract=off ...` step as
//  its own translation unit (auto-linked as the sibling of hca_wrapper.hpp).
//
//  hca_lib.c is included verbatim. It is plain C99, so it is compiled here as
//  C++ inside an extern "C" block (C linkage, no name mangling). Its system
//  headers are included first, outside that block, so that the libc++
//  <math.h>/<string.h> wrappers (which contain C++ templates/overloads) are
//  already include-guarded when hca_lib.c pulls them in again — templates
//  cannot be declared inside an extern "C" block.
//
//  Nothing in hca_lib.c/.h is STM32 specific (no HAL/CMSIS includes), so no
//  stub header is needed. Two C-only constructs compile under clang++ as
//  extensions: _Static_assert and the HCA_POLAR_*_C compound-literal macros
//  (the latter are not used here). The library's
//  `#ifdef __FAST_MATH__ #error` guard is satisfied: Hover never passes
//  -ffast-math.
// ─────────────────────────────────────────────────────────────────────────────
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <cstdint>
#include <cstring>
#include <cmath>

#include "hca_wrapper.hpp"

extern "C" {
#include "hca_lib.c"   // unmodified copy of hca1001-stm32g474re-1faz/Core/Src/hca_lib.c
}

// HCA_Handle_t is ~16.5 KB (4096-float delay line); static storage, so it is
// zero-initialised before any Hover static initialiser can run.
static HCA_Handle_t g_hca[HCA_WRAP_MAX_INSTANCES];

// Re-run protection (see hca_step in the header): the handle as it was before
// the last processed tick, and that tick's number.
static HCA_Handle_t g_snap[HCA_WRAP_MAX_INSTANCES];
static long long    g_last_tick[HCA_WRAP_MAX_INSTANCES] = {-1, -1, -1, -1};
static int          g_calls[HCA_WRAP_MAX_INSTANCES];
static int          g_repeats[HCA_WRAP_MAX_INSTANCES];

static inline bool valid_id(int id) { return id >= 0 && id < HCA_WRAP_MAX_INSTANCES; }

extern "C" int hca_init(int id, double fund_freq, double switch_freq, int oversample,
                        double out_limit)
{
    if (!valid_id(id)) return -1;
    if (oversample < 1) oversample = 1;
    if (oversample > 255) oversample = 255;
    HCA_Init(&g_hca[id], (float)fund_freq, (float)switch_freq, (uint8_t)oversample,
             (float)out_limit);
    g_last_tick[id] = -1;
    g_calls[id] = 0;
    g_repeats[id] = 0;
    return (int)g_hca[id].window_len;
}

extern "C" int hca_add_channel(int id, int order,
                               double kp_re, double kp_im, double ki_re, double ki_im)
{
    if (!valid_id(id)) return -1;
    HCA_Handle_t *h = &g_hca[id];
    if (h->active_channel_count >= MAX_HARMONICS) return -1;
    Complex_t kp = {(float)kp_re, (float)kp_im};
    Complex_t ki = {(float)ki_re, (float)ki_im};
    int idx = h->active_channel_count;
    HCA_Add_Channel(h, (uint8_t)order, kp, ki);
    return idx;
}

extern "C" int hca_add_channel_polar(int id, int order,
                                     double kp_mag, double kp_rad,
                                     double ki_mag, double ki_rad)
{
    return hca_add_channel(id, order,
                           kp_mag * std::cos(kp_rad), kp_mag * std::sin(kp_rad),
                           ki_mag * std::cos(ki_rad), ki_mag * std::sin(ki_rad));
}

extern "C" double hca_step(int id, int tick, double error)
{
    if (!valid_id(id)) return 0.0;
    if ((long long)tick == g_last_tick[id]) {
        // same tick again: the solver rejected the step that ran it
        std::memcpy(&g_hca[id], &g_snap[id], sizeof(HCA_Handle_t));
        g_repeats[id]++;
    } else {
        std::memcpy(&g_snap[id], &g_hca[id], sizeof(HCA_Handle_t));
        g_last_tick[id] = (long long)tick;
    }
    g_calls[id]++;
    return (double)HCA_Process(&g_hca[id], (float)error);
}

extern "C" int hca_calls(int id)   { return valid_id(id) ? g_calls[id] : -1; }
extern "C" int hca_repeats(int id) { return valid_id(id) ? g_repeats[id] : -1; }

extern "C" int hca_reset(int id)
{
    if (!valid_id(id)) return -1;
    HCA_reset_accumulators(&g_hca[id]);
    g_last_tick[id] = -1;
    return 0;
}

extern "C" double hca_integ(int id, int ch, int part)
{
    if (!valid_id(id) || ch < 0 || ch >= g_hca[id].active_channel_count) return 0.0;
    const Complex_t &c = g_hca[id].channels[ch].integrator_state;
    return part ? (double)c.imag : (double)c.real;
}

extern "C" double hca_disp(int id, int ch, int part)
{
    if (!valid_id(id) || ch < 0 || ch >= g_hca[id].active_channel_count) return 0.0;
    const Complex_t &c = g_hca[id].channels[ch].current_val;
    return part ? (double)c.imag : (double)c.real;
}
