// SPDX-License-Identifier: GPL-3.0-or-later
/* The VESC link on made-up CAN frames: two controllers, one fault, both gone
 * and back. Includes bldc_interface_can.c itself; test/stubs has its headers. */
#include <assert.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int esp_err_t, gpio_num_t, twai_state_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE };
enum { TWAI_MODE_NORMAL, TWAI_STATE_STOPPED, TWAI_STATE_BUS_OFF, TWAI_MSG_FLAG_EXTD = 1 };
typedef struct { uint32_t identifier, flags; uint8_t data_length_code, data[8]; } twai_message_t;
typedef struct { twai_state_t state; uint32_t tx_error_counter; } twai_status_info_t;
typedef struct { int tx_queue_len, rx_queue_len; } twai_general_config_t;
typedef struct { int unused; } twai_timing_config_t, twai_filter_config_t;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {(tx) * 0 + (rx) * 0 + (mode), 0}
#define TWAI_TIMING_CONFIG_500KBITS() {0}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {0}
#define twai_driver_install(g, t, f) ((void)(g), (void)(t), (void)(f), ESP_OK)
#define twai_driver_uninstall() (void)0
static esp_err_t twai_start(void) { return ESP_OK; }
#define twai_stop() (void)0
#define twai_get_status_info(s) ((void)(s), ESP_FAIL)
#define twai_initiate_recovery() (void)0
#define twai_receive(m, t) ((void)(m), ESP_FAIL)
#define esp_efuse_mac_get_default(m) (void)(m)
#define esp_err_to_name(e) ((void)(e), "")
#define ESP_LOGE(tag, ...) (void)(tag)
#define ESP_LOGW ESP_LOGE
#define ESP_LOGI ESP_LOGE
#define ESP_LOGD ESP_LOGE
#define pdMS_TO_TICKS(ms) (ms)
#define portTICK_PERIOD_MS 1
#define vTaskDelay(t) (void)(t)
static uint32_t now;
#define xTaskGetTickCount() now
static int asked; // ID of the last VESC sent a request
static esp_err_t twai_transmit(const twai_message_t *m, int ticks) {
    (void)ticks;
    asked = m->identifier & 0xFF;
    return ESP_OK;
}

// Only read by log lines, which are stubbed out.
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "../components/vesc/bldc_interface_can.c"
#include "../components/vesc/buffer.c"
#include "../components/vesc/crc.c"

static mc_values got;
static int dropped;
static void on_values(mc_values *v) { got = *v; }
static void on_dropout(uint8_t id) { (void)id; dropped++; }

static void status(uint8_t id, int32_t erpm) {
    uint8_t d[8] = {erpm >> 24, erpm >> 16, erpm >> 8, erpm};
    bldc_interface_can_process_rx_frame(id | CAN_PACKET_STATUS << 8, d, 8);
}

/** The asked VESC's whole COMM_GET_VALUES answer, in CAN fragments. */
static void answer(uint8_t fault) {
    uint8_t p[74] = {COMM_GET_VALUES};
    p[27] = 420 >> 8, p[28] = 420 & 0xFF; // 42.0 V
    p[53] = fault;
    for (int i = 0; i < (int)sizeof p; i += 7) {
        uint8_t d[8] = {i};
        int n = (int)sizeof p - i < 7 ? (int)sizeof p - i : 7;
        memcpy(d + 1, p + i, n);
        bldc_interface_can_process_rx_frame(RECEIVER_CAN_ID | CAN_PACKET_FILL_RX_BUFFER << 8, d, n + 1);
    }
    uint16_t crc = crc16(p, sizeof p);
    uint8_t d[6] = {asked, 1, 0, sizeof p, crc >> 8, crc & 0xFF};
    bldc_interface_can_process_rx_frame(RECEIVER_CAN_ID | CAN_PACKET_PROCESS_RX_BUFFER << 8, d, 6);
}

int main(void) {
    bldc_interface_can_init(0, 0);
    bldc_interface_can_set_rx_value_func(on_values);
    bldc_interface_can_set_vesc_dropout_func(on_dropout);
    now = 10000;

    // Both are asked in turn, ID 0 (the factory default) included.
    asked = -1;
    bldc_interface_can_get_values();
    assert(asked == -1); // nobody there yet
    status(0, 5000), status(7, 5100);
    bldc_interface_can_get_values();
    int first = asked;
    bldc_interface_can_get_values();
    assert(first + asked == 7 && first != asked);

    // A fault is held long enough for the remote's once-a-second status.
    answer(FAULT_CODE_NONE);
    assert(got.v_in == 42.0f && got.fault_code == FAULT_CODE_NONE);
    answer(FAULT_CODE_OVER_TEMP_FET);
    now += 1000;
    answer(FAULT_CODE_NONE);
    assert(got.fault_code == FAULT_CODE_OVER_TEMP_FET);
    now += 3000;
    status(0, 5000), status(7, 5100);
    answer(FAULT_CODE_NONE);
    assert(got.fault_code == FAULT_CODE_NONE);

    // One gone: the other takes over.
    for (int i = 0; i < 6; i++) {
        now += 1000;
        status(7, 6000);
        check_vesc_activity();
    }
    status(7, 6000);
    assert(dropped == 1 && bldc_interface_can_get_primary_vesc_id() == 7 && got.rpm == 6000);

    // Both gone: nothing is left standing at the last speed.
    now += 6000;
    check_vesc_activity();
    assert(dropped == 2 && got.rpm == 0 && got.v_in == 0);

    // Back: readings and requests resume without a restart.
    status(0, 1200);
    assert(got.rpm == 1200 && bldc_interface_can_get_primary_vesc_id() == 0);
    bldc_interface_can_get_values();
    assert(asked == 0);
    answer(FAULT_CODE_NONE);
    assert(got.v_in == 42.0f);
    printf("vesc_link: all tests passed\n");
}
