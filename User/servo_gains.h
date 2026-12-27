#ifndef IOEXT_SERVO_GAINS_H
#define IOEXT_SERVO_GAINS_H

#include <stdint.h>
#include <math.h>
#include "PLL.h"

enum { G_POS, G_KP, G_KI, G_KD, G_FF, G_ACC, G_COUNT };
enum { TAU_POS, TAU_SPEED, TAU_FF, TAU_COUNT };

#define GAIN_DEFAULTS {10.0f, 0.1f, 1.0f, -2.0f, 1.0f, 0.0f}
#define GAIN_HOLD_TICKS ((uint16_t)(0.1f * ENC_PLL_SAMPLE_HZ + 0.5f))

typedef struct {
    float target[G_COUNT];
    float active[G_COUNT];
    uint16_t smoothing;
    uint16_t tau_ms[TAU_COUNT];
    float alpha[TAU_COUNT];
    uint16_t quiet_ticks;
    int32_t hold_target;
    int8_t hold_mode;
    uint8_t pending;
} ServoGains;

#define GAIN_ALPHA(ms) (ENC_PLL_TS / (ENC_PLL_TS + 0.001f * (float)(ms)))
#define GAIN_INITIALIZER { GAIN_DEFAULTS, GAIN_DEFAULTS, 1U, {100,100,100}, \
    {GAIN_ALPHA(100),GAIN_ALPHA(100),GAIN_ALPHA(100)}, 0,0,0,0 }

extern volatile ServoGains servo_gains;

/* Commissioning bounds, not a stability guarantee. Kd multiplies delta feedback. */
static inline int GainInRange(unsigned id, float x)
{
    static const float lo[G_COUNT] = {1.0f, 0.01f, 0.0f, -10.0f, 0.0f, 0.0f};
    static const float hi[G_COUNT] = {50.0f, 0.5f, 5.0f, 0.0f, 10.0f, 1.0f};
    return id < G_COUNT && x >= lo[id] && x <= hi[id];
}

/* One writer in the speed ISR. No divisions or changes to PI integral state. */
static inline void GainTick(volatile ServoGains *g, int enabled)
{
    static const uint8_t group[G_COUNT] = {TAU_POS,TAU_SPEED,TAU_SPEED,TAU_SPEED,TAU_FF,TAU_FF};
    unsigned i;
    uint8_t pending = g->pending;
    if (!enabled) g->quiet_ticks = 0;
    if (!pending) return;
    for (i=0; i<G_COUNT; ++i) {
        float dest, value;
        if (!(pending & (1U << i))) continue;
        dest = g->target[i];
        value = g->active[i];
        if (enabled && g->smoothing) {
            float next = value + g->alpha[group[i]] * (dest - value);
            if (next != value && fabsf(dest-next) > 1.0e-6f) {
                g->active[i] = next;
                continue;
            }
        }
        g->active[i] = dest;
        pending &= (uint8_t)~(1U << i);
    }
    g->pending = pending;
}

/* 0x2007:00 is signed milli-RPM/s. 0x2002:02 is mA per (RPM/s).
 * Reject invalid input rather than saturating a corrupt word to full assist. */
static inline float AccelCurrentA(int32_t accel_mrpm_s, float gain)
{
    float iq;
    if (accel_mrpm_s < -18000000L || accel_mrpm_s > 18000000L ||
        !(gain > 0.0f) || !isfinite(gain)) return 0.0f;
    iq = (float)accel_mrpm_s * (gain * 1.0e-6f);
    if (iq > 0.3f) iq = 0.3f;
    if (iq < -0.3f) iq = -0.3f;
    return iq;
}

/* Qualify the same zero-speed command for 100 ms, including encoder motion. */
static inline void GainCheckHold(volatile ServoGains *g, int8_t mode,
                                 int32_t target, int quiet)
{
    if (!quiet || mode != g->hold_mode || target != g->hold_target)
        g->quiet_ticks = 0;
    else if (g->quiet_ticks < GAIN_HOLD_TICKS)
        ++g->quiet_ticks;
    g->hold_mode = mode;
    g->hold_target = target;
}
#endif
