// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>

/*
 * Traction control and ABS. Both compare each wheel with `ground`, a guess at
 * the board's real speed that can only change as fast as a board can: a wheel
 * far ahead of it under power is spinning, one far behind it under braking is
 * locking. Speeds are |km/h|.
 *
 * Neither ever adds power or brake, and each wheel is judged alone, so one on
 * a wet patch leaves the other its full share. ABS lets go for ABS_OPEN_S at
 * the most, then the wheel gets the rider's whole brake until it has turned
 * with the board again: a wrong reading can't take the brakes away.
 *
 *   cc -Wall -Wextra -o /tmp/t test/test_grip.c -lm && /tmp/t
 */

// Wheel speeds must keep coming this often for GRIP_STEADY_S before either acts:
// at 10 a second ABS stops a good deal later than no ABS. VESC Tool sets the rate.
#define GRIP_MAX_AGE_MS 70
#define GRIP_STEADY_S 1.0f
#define GRIP_SLOW_KMH_S 25.0f // no board brakes harder, about 0.7 g
#define GRIP_ROLL_KMH_S 40.0f // `ground` catches up this fast off the throttle

#define ABS_MIN_KMH 5.0f // below this the brake is all the rider's
#define ABS_OPEN_S 0.4f   // longest a locking wheel is let go
#define ABS_OPEN 0.0f     // share of the brake it keeps meanwhile
#define ABS_AGAIN 0.7f    // of the share it locked at, once it turns again
#define ABS_RETURN 0.4f   // share given back per second from there,
#define ABS_RETURN_UP 4.0f // and this much faster every second it holds
#define ABS_REGAIN_KMH 0.8f // per sample: still spinning up to the board

typedef enum { TRACTION_OFF, TRACTION_LOW, TRACTION_HIGH, TRACTION_LEVELS } traction_level_t;

// Hardest pull allowed, and how fast the current may rise from a standstill.
static const struct { float kmh_s, rise; } traction_levels[TRACTION_LEVELS] = {
    [TRACTION_LOW] = {25.0f, 5.0f},
    [TRACTION_HIGH] = {15.0f, 2.5f},
};

/** The board's speed, dt later. Under power the slowest wheel is the one to
 *  believe, otherwise the fastest. */
static inline float grip_ground(float ground, float slowest, float fastest,
                                bool driving, traction_level_t level, float dt) {
    float target = driving ? slowest : fastest;
    float up = (driving && level ? traction_levels[level].kmh_s : GRIP_ROLL_KMH_S) * dt;
    float down = GRIP_SLOW_KMH_S * dt;
    return target > ground + up ? ground + up : target < ground - down ? ground - down : target;
}

/** One wheel's drive current out of `want` (0..1). *current: what was sent
 *  last, 0 when not driving. */
static inline float traction_step(float *current, traction_level_t level, float ground,
                                  float wheel, float want, float dt) {
    if (level != TRACTION_OFF) {
        float margin = 3.0f + 0.2f * ground; // tight at a crawl, loose at speed
        float room = 3.0f - 2.0f * (wheel - ground) / margin;
        if (want > room) want = room > 0.0f ? room : 0.0f;
        float up = traction_levels[level].rise * (1.0f + ground / 5.0f) * dt;
        if (want > *current + up) want = *current + up;
    }
    return *current = want;
}

typedef struct {
    float share;     // of the rider's brake, 1 when not braking
    float open_s;    // let go for this long; past ABS_OPEN_S it has had its turn
    float held_s;    // braked without locking for this long
    float locked_at; // share it locked at
    float last;      // its speed one sample ago
} abs_wheel_t;

#define ABS_WHEEL_IDLE ((abs_wheel_t){.share = 1.0f})

/** Share of the rider's brake this wheel gets. */
static inline float abs_step(abs_wheel_t *w, float ground, float wheel, float dt) {
    bool locking = ground - wheel > 2.5f + 0.15f * ground;
    bool regaining = w->open_s > 0.0f && w->open_s < ABS_OPEN_S &&
                     wheel - w->last > ABS_REGAIN_KMH;
    w->last = wheel;
    if (ground < ABS_MIN_KMH && !regaining) {
        *w = ABS_WHEEL_IDLE;
    } else if (locking || regaining) {
        if (w->open_s == 0.0f) w->locked_at = w->share;
        w->open_s += dt;
        w->share = w->open_s <= ABS_OPEN_S ? ABS_OPEN : 1.0f;
    } else {
        if (w->open_s > 0.0f) {
            w->share = w->locked_at * ABS_AGAIN;
            w->held_s = 0.0f;
        }
        w->open_s = 0.0f;
        w->held_s += dt;
        w->share += (ABS_RETURN + ABS_RETURN_UP * w->held_s) * dt;
        if (w->share > 1.0f) w->share = 1.0f;
    }
    return w->share;
}
