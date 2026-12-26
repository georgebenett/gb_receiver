// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * The real motor loop, one pass at a time, on made-up wheel speeds: which
 * command each motor gets, and that wheels locked on a sliding board are
 * braked, never driven backwards. Includes throttle.c itself.
 *
 *   cc -Wall -Wextra -Itest/stubs -Icomponents/vesc -o /tmp/t test/test_throttle_loop.c -lm && /tmp/t
 */
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int esp_err_t, gpio_num_t;
typedef void *TimerHandle_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_NO_MEM };
enum { pdPASS = 1, pdTRUE = 1 };
#define ESP_ERROR_CHECK(e) (void)(e)
#define ESP_LOGE(tag, ...) (void)(tag)
#define ESP_LOGW ESP_LOGE
#define ESP_LOGI ESP_LOGE
#define ESP_LOGD ESP_LOGE
#define pdMS_TO_TICKS(ms) (ms)
#define xTaskCreate(f, ...) ((void)(f), pdPASS)
#define xTimerCreate(n, t, r, i, cb) ((void)(cb), (TimerHandle_t)1)
#define xTimerReset(t, w) ((void)(t), pdPASS)
#define xTimerStart(t, w) ((void)(t), pdPASS)
#define xTimerStop(t, w) ((void)(t), pdPASS)
static jmp_buf out;
static int passes;
static void step(void);
#define vTaskDelay(t) do { (void)(t); if (--passes <= 0) longjmp(out, 1); step(); } while (0)

#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "../main/throttle.c"

static mc_temp_config_t mc = {.valid = true, .motor_poles = 14, .gear_ratio = 2.5f, .wheel_diameter = 0.1f};
#define PER_KMH (1000.0f / 60.0f / ((float)M_PI * 0.1f) * 2.5f * 7.0f)

static float kmh[2];    // signed, per wheel
static bool stale[2];
static char kind[2];    // last command: c current, b brake, d duty
static float value[2];
static void (*world)(void);
static void step(void) { if (world) world(); }

mc_temp_config_t *get_stored_mc_temp_config(void) { return &mc; }
bool failsafe_is_active(void) { return false; }
bool failsafe_try_clear(uint16_t v) { (void)v; return true; }
void failsafe_trigger(failsafe_reason_t r) { (void)r; }
void led_set_connection_state(bool c) { (void)c; }
void aux_output_update_pwm(void) {}
bool ble_is_connected(void) { return true; }
bool ble_remote_shutting_down(void) { return false; }
bool bldc_interface_can_has_fault(void) { return false; }
static int32_t erpm(int i) { return (int32_t)(kmh[i] * PER_KMH); }
int32_t bldc_interface_can_get_signed_dominant_erpm(void) { return fabsf(kmh[0]) >= fabsf(kmh[1]) ? erpm(0) : erpm(1); }
int32_t bldc_interface_can_get_max_abs_erpm(void) { return abs(bldc_interface_can_get_signed_dominant_erpm()); }
bool bldc_interface_can_get_fresh_erpm(uint8_t i, uint32_t age, int32_t *e) {
    (void)age;
    if (i > 1 || stale[i]) return false;
    *e = erpm(i);
    return true;
}
uint8_t bldc_interface_can_get_detected_vesc_count(void) { return 2; }
static void put(int i, char k, float v) { if (i < 2) { kind[i] = k; value[i] = v; } }
void bldc_interface_can_set_current_rel_at(uint8_t i, float v) { put(i, 'c', v); }
void bldc_interface_can_set_current_brake_rel_at(uint8_t i, float v) { put(i, 'b', v); }
void bldc_interface_can_set_current_rel_all(float v) { put(0, 'c', v); put(1, 'c', v); }
void bldc_interface_can_set_current_brake_rel_all(float v) { put(0, 'b', v); put(1, 'b', v); }
void bldc_interface_can_set_duty_all(float v) { put(0, 'd', v); put(1, 'd', v); }

static void run(int n, uint8_t lever, float a, float b) {
    atomic_store(&current_throttle_value, lever);
    kmh[0] = a, kmh[1] = b;
    passes = n;
    if (!setjmp(out)) send_throttle_task(NULL);
}
#define BOTH(k, v) (kind[0] == (k) && kind[1] == (k) && fabsf(value[0] - (v)) < 0.01f && fabsf(value[1] - (v)) < 0.01f)

int main(void) {
    // Off: full throttle and full brake go straight through, wheels locked or not.
    run(1, 255, 0, 0);     assert(BOTH('c', 1));
    run(1, 255, 90, 0);    assert(BOTH('c', 1));
    run(1, 0, 30, 0);      assert(BOTH('b', 1));
    run(1, 0, 0, 0);       assert(BOTH('c', -1)); // stopped: reverse
    run(50, 128, 0, 0);    assert(BOTH('c', 0));

    run(60, 128, 0, 0);    // wheel speeds have come steadily for a second

    // Traction: rises from standstill, and only the spinning wheel is cut.
    throttle_set_grip(TRACTION_HIGH, false);
    run(50, 128, 5, 5);    // both have turned once
    run(50, 128, 0, 0);
    run(1, 255, 0, 0);     assert(value[0] > 0 && value[0] < 0.1f);
    run(50, 255, 0, 0);    assert(BOTH('c', 1));
    run(1, 255, 0.5f, 25); assert(value[0] > 0.9f && value[1] == 0);
    run(50, 128, 0, 0);
    run(1, 0, 0, 0);       assert(value[0] < 0 && value[0] > -0.1f); // reverse too
    run(50, 128, 30, 30);
    run(1, 0, 30, 0);      assert(BOTH('b', 1)); // the brake is not its business

    // ABS: the locking wheel is let go, the other keeps the whole brake.
    throttle_set_grip(TRACTION_OFF, true);
    run(50, 128, 30, 30);
    run(1, 0, 30, 30);     assert(BOTH('b', 1));
    run(1, 0, 30, 0);      assert(kind[1] == 'b' && value[0] == 1 && value[1] == 0);
    run(30, 0, 30, 0);     assert(BOTH('b', 1)); // still 0 after its turn: whole brake back

    // Both locked at 30 km/h: braked until the board has had time to stop.
    for (int smart = 0; smart < 2; smart++) {
        throttle_set_smart_reverse(smart);
        run(50, 128, 30, 30);
        for (int i = 0; i < 45; i++) { run(1, 0, 0, 0); assert(kind[0] == 'b' && kind[1] == 'b'); }
        run(100, 0, 0, 0); assert(kind[0] == (smart ? 'd' : 'c') && value[0] < 0); // then reverse, as ever
        run(50, 128, 0, 0);
    }
    throttle_set_smart_reverse(false);

    // No fresh speed, or no motor config: the rider's command, untouched.
    throttle_set_grip(TRACTION_HIGH, true);
    uint8_t s[5];
    run(50, 128, 30, 30);
    throttle_get_settings(s); assert(s[4] == (TRACTION_HIGH | GB_GRIP_ABS | GB_GRIP_READY));
    stale[0] = stale[1] = true;
    run(1, 0, 30, 0);      assert(BOTH('b', 1));
    run(50, 128, 0, 0);
    run(1, 255, 0, 90);    assert(BOTH('c', 1));
    throttle_get_settings(s); assert(!(s[4] & GB_GRIP_READY));
    // Back, but not for long enough yet: still untouched. One motor missing counts too.
    stale[0] = stale[1] = false;
    run(1, 128, 30, 30);
    run(1, 0, 30, 0);      assert(BOTH('b', 1));
    run(60, 128, 30, 30);
    throttle_get_settings(s); assert(s[4] & GB_GRIP_READY);
    stale[1] = true;
    run(1, 128, 30, 30);
    throttle_get_settings(s); assert(!(s[4] & GB_GRIP_READY));
    stale[1] = false;
    throttle_set_grip(9, false); throttle_get_settings(s); assert(s[4] == 0);
    printf("throttle loop tests passed\n");
    return 0;
}
