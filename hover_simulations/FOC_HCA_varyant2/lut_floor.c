/*
 * lut_floor.c — how much of a pure fundamental leaks into the HCA disperser's
 * harmonic channels because of the library's reference phasors. Diagnostic
 * only; not part of the deck.
 *
 *   gcc -O2 -I. -o /tmp/lut_floor lut_floor.c -lm
 *   /tmp/lut_floor [amp_A] [phase_deg]        # defaults: 4.97 A, phase sweep
 *
 * Builds against whichever hca_lib.c is on the include path:
 *   - v2 (this folder since "kütüphane v2"): exact Ns-grid references, N = 300
 *     here. Add -DHCA_ENABLE_NS_GRID=0 to force v2's DDS fallback (rounded
 *     LUT index) at the same N.
 *   - v1 (mcu_firmware/hca_lib_eski): DDS, 12-bit sine LUT, truncated index.
 *     #include "hca_lib.c" searches this file's own folder first, so for v1
 *     copy lut_floor.c to an empty folder and build it there with
 *     -I.../hca_lib_eski; that reproduces the v1 numbers in the README.
 *
 * It runs hca_lib.c exactly as the deck does (HCA_Init(100 Hz, 15 kHz,
 * oversample 2) → 30 kHz, N = 300; channels 5, 7, 11, 13, 17, 19) with ZERO
 * gains, feeds x[n] = ctl(t)·amp·cos(2π·100·n/30000 + φ) for 21000 ticks
 * (0.7 s, like the run) and prints 2|E_k| at the end. ctl is the deck's input
 * gate: 0 before 0.30 s, linear 0 → 1 until 0.35 s, then 1 (the same hca_ctl
 * as in the HCA-on run). With an ideal DFT every E_k would be 0, since the
 * input has no harmonics.
 *
 * In the closed loop the HCA drives E_k to zero, so the real current keeps a
 * k-th harmonic of the same size as this spurious E_k: a resolution floor of
 * the library, independent of the gains.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "hca_lib.c"

static HCA_Handle_t h;
static const int ord[6] = {5, 7, 11, 13, 17, 19};
static double worst[6];

static void run(double amp, double ph_deg)
{
    Complex_t z = {0.0f, 0.0f};
    HCA_Init(&h, 100.0f, 15000.0f, 2, 8.0f);
    for (int i = 0; i < 6; i++) HCA_Add_Channel(&h, (uint8_t)ord[i], z, z);
    for (long n = 0; n < 21000; n++) {
        double t = (double)n / 30000.0;
        double ctl = t < 0.30 ? 0.0 : (t < 0.35 ? (t - 0.30) / 0.05 : 1.0);
        double x = ctl * amp * cos(2.0 * M_PI * 100.0 * t + ph_deg * M_PI / 180.0);
        HCA_Process(&h, (float)x);
    }
    printf("amp %.3f A, phase %6.1f deg: 2|E_k| [uA]", amp, ph_deg);
    for (int i = 0; i < 6; i++) {
        Complex_t c = h.channels[i].current_val;
        double e = 2e6 * sqrt((double)c.real * c.real + (double)c.imag * c.imag);
        if (e > worst[i]) worst[i] = e;
        printf("  %d: %8.3f", ord[i], e);
    }
    printf("\n");
}

int main(int argc, char **argv)
{
    double amp = argc > 1 ? atof(argv[1]) : 4.97;
#ifdef HCA_REF_MODE_NS_GRID
    HCA_Init(&h, 100.0f, 15000.0f, 2, 8.0f);
    printf("hca_lib v2, reference path: %s (Ns = %u)\n",
           HCA_GetRefMode(&h) == HCA_REF_MODE_NS_GRID ? "Ns grid (exact)" : "DDS fallback, rounded LUT index",
           (unsigned)HCA_GetRefNs(&h));
#else
    printf("hca_lib v1, reference path: DDS, truncated LUT index\n");
#endif
    if (argc > 2) {
        run(amp, atof(argv[2]));
    } else {
        for (int p = 0; p < 360; p += 30) run(amp, (double)p);
        printf("max over phase       : 2|E_k| [uA]");
        for (int i = 0; i < 6; i++) printf("  %d: %8.3f", ord[i], worst[i]);
        printf("\n");
    }
    return 0;
}
