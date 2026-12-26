// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Two driven wheels under a 90 kg rider or in the air, wheel speeds arriving
 * 50 times a second and one loop late, as over CAN.
 *
 *   cc -Wall -Wextra -o /tmp/t test/test_grip.c -lm && /tmp/t
 */
#include "../main/grip.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DT 0.02f
#define KMH 3.6f
#define WHEEL_KG 1.0f // wheel, belt and rotor, as mass at the tread
#define PUSH_N 265.0f // one motor at full current

typedef struct {
    float mass, mu[2]; // mass 0: wheels in the air
    float board, wheel[2], seen[2], late[2]; // m/s, then km/h
} world_t;

// 20 ms with these forces at the treads; brake opposes the turning wheel.
static void roll(world_t *w, const float drive[2], const float brake[2]) {
    for (int n = 0; n < 200; n++) {
        const float h = DT / 200;
        float push = 0;
        for (int i = 0; i < 2; i++) {
            float grip = 0;
            if (w->mass > 0) {
                float slip = (w->wheel[i] - w->board) / 0.3f; // sliding grips a fifth less
                grip = w->mu[i] * w->mass / 4 * 9.81f *
                       (fabsf(slip) > 3 ? copysignf(0.8f, slip) : fmaxf(-1, fminf(1, slip)));
            }
            push += grip;
            w->wheel[i] += (drive[i] * PUSH_N - grip) / WHEEL_KG * h;
            float stop = brake[i] * PUSH_N / WHEEL_KG * h;
            w->wheel[i] = w->wheel[i] > stop ? w->wheel[i] - stop : 0;
        }
        if (w->mass > 0) w->board = fmaxf(0, w->board + push / w->mass * h);
    }
    for (int i = 0; i < 2; i++) {
        w->seen[i] = w->late[i];
        w->late[i] = w->wheel[i] * KMH;
    }
}

typedef struct { float board, top, slip_s; } run_t; // speed after, fastest wheel, time spent slipping

static run_t launch(traction_level_t level, float mass, float mu0, float mu1, float s) {
    world_t w = {.mass = mass, .mu = {mu0, mu1}};
    float ground = 0, current[2] = {0};
    run_t r = {0};
    for (float t = 0; t < s; t += DT) {
        float slow = fminf(w.seen[0], w.seen[1]), fast = fmaxf(w.seen[0], w.seen[1]);
        ground = grip_ground(ground, slow, fast, true, level, DT);
        for (int i = 0; i < 2; i++) {
            traction_step(&current[i], level, ground, w.seen[i], 1.0f, DT);
            assert(current[i] >= 0 && current[i] <= 1);
        }
        roll(&w, current, (float[]){0, 0});
        float top = fmaxf(w.wheel[0], w.wheel[1]);
        r.top = fmaxf(r.top, top * KMH);
        if (mass > 0 && top - w.board > 1) r.slip_s += DT;
    }
    r.board = w.board * KMH;
    return r;
}

typedef struct { float metres, locked_s, eased_s; } stop_t;

static stop_t stop(bool abs_on, float mu0, float mu1, float kmh, float pull) {
    world_t w = {.mass = 90, .mu = {mu0, mu1}, .board = kmh / KMH, .wheel = {kmh / KMH, kmh / KMH},
                 .seen = {kmh, kmh}, .late = {kmh, kmh}};
    float ground = kmh;
    abs_wheel_t wheel[2] = {ABS_WHEEL_IDLE, ABS_WHEEL_IDLE};
    stop_t r = {0};
    for (float t = 0; t < 20 && w.board > 0.3f; t += DT) {
        float b[2];
        ground = grip_ground(ground, fminf(w.seen[0], w.seen[1]), fmaxf(w.seen[0], w.seen[1]),
                             false, TRACTION_OFF, DT);
        for (int i = 0; i < 2; i++) {
            b[i] = pull * (abs_on ? abs_step(&wheel[i], ground, w.seen[i], DT) : 1);
            assert(b[i] >= 0 && b[i] <= pull + 1e-6f);
            r.eased_s += b[i] < pull ? DT : 0;
        }
        roll(&w, (float[]){0, 0}, b);
        r.metres += w.board * DT;
        if (w.board * KMH > ABS_MIN_KMH && fminf(w.wheel[0], w.wheel[1]) < 0.3f * w.board)
            r.locked_s += DT;
    }
    return r;
}

int main(void) {
    static const char *names[] = {"off ", "low ", "high"};
    run_t air[3], road[3], gravel[3], patch[3];
    for (int l = 0; l < 3; l++) {
        air[l] = launch(l, 0, 0, 0, 1);
        road[l] = launch(l, 90, 0.9f, 0.9f, 2);
        gravel[l] = launch(l, 90, 0.35f, 0.35f, 2);
        patch[l] = launch(l, 90, 0.9f, 0.1f, 2);
        printf("%s  air 1 s: %4.0f km/h | road 2 s: %4.1f | gravel: %4.1f, spins %.2f s, wheel %3.0f"
               " | one slippery: %4.1f, spins %.2f s, wheel %3.0f\n", names[l], air[l].top, road[l].board,
               gravel[l].board, gravel[l].slip_s, gravel[l].top, patch[l].board, patch[l].slip_s, patch[l].top);
    }
    assert(air[TRACTION_OFF].top > 300 && air[TRACTION_LOW].top < 50 && air[TRACTION_HIGH].top < 35);
    assert(road[TRACTION_LOW].board > 0.85f * road[0].board && road[TRACTION_HIGH].board > 0.75f * road[0].board);
    for (int l = 1; l < 3; l++) {
        assert(gravel[l].board > 0.9f * gravel[0].board && gravel[l].top < 90);
        assert(patch[l].board > 0.7f * patch[0].board && patch[l].top < 50);
    }
    struct { const char *n; float a, b; } g[] = {{"road", .9f, .9f}, {"gravel", .35f, .35f}, {"one wet", .9f, .2f}, {"ice", .1f, .1f}};
    for (int i = 0; i < 4; i++) {
        stop_t off = stop(false, g[i].a, g[i].b, 30, 1), on = stop(true, g[i].a, g[i].b, 30, 1);
        printf("%-8s 30 km/h full brake: off %5.1f m, locked %.2f s | abs %5.1f m, locked %.2f s\n",
               g[i].n, off.metres, off.locked_s, on.metres, on.locked_s);
        assert(on.locked_s < 0.3f * off.locked_s && on.metres < 1.2f * off.metres);
    }
    assert(stop(true, 0.9f, 0.9f, 30, 0.5f).eased_s == 0); // no locking: untouched

    // A wheel that reads 0 on a rolling board loses its brake for ABS_OPEN_S, once.
    abs_wheel_t dead = ABS_WHEEL_IDLE;
    float lost = 0;
    for (float t = 0; t < 5; t += DT) lost += (1 - abs_step(&dead, 30, 0, DT)) * DT;
    assert(lost <= ABS_OPEN_S + DT);
    // At a crawl the brake is whole again, whatever happened before.
    assert(abs_step(&dead, 3, 0, DT) == 1);
    // Off changes nothing, and coasting fast then pulling is not a slip.
    float c = 0, ground = 0;
    assert(traction_step(&c, TRACTION_OFF, 0, 80, 1, DT) == 1);
    for (int i = 0; i < 100; i++) ground = grip_ground(ground, 40, 40, false, TRACTION_HIGH, DT);
    assert(ground == 40);
    c = 0;
    for (int i = 0; i < 10; i++) traction_step(&c, TRACTION_HIGH, ground, 41, 1, DT);
    assert(c == 1);
    printf("all grip tests passed\n");
    return 0;
}
