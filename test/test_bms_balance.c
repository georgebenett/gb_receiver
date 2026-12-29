// SPDX-License-Identifier: GPL-3.0-or-later
#include <assert.h>
#include <stdio.h>
#include "../main/bms_balance.h"

static uint16_t functions, saved;
static bool factory, ignore_write;
static int calls, fail_at, writes;

static bool bms(bool write, uint8_t reg, uint16_t *value) {
    bool lost = ++calls == fail_at;
    if (write && reg == BMS_REG_FACTORY_ENTER) {
        assert(*value == 0x5678);
        factory = true;
    } else if (write && reg == BMS_REG_FACTORY_EXIT) {
        if (*value == 0x2828) saved = functions;
        else { assert(*value == 0); functions = saved; }
        factory = false;
    } else {
        assert(reg == BMS_REG_FUNCTIONS); // nothing else is ever touched
        if (write) { writes++; if (!ignore_write) functions = *value; }
        else if (!lost) *value = functions;
    }
    return !lost;
}

static bms_balance_result_t run(uint16_t start, int fail) {
    functions = saved = start;
    calls = writes = 0;
    fail_at = fail;
    return bms_balance_enable(bms);
}

int main(void) {
    assert(run(0x0009, 0) == BMS_BALANCE_SWITCHED_ON);
    assert(saved == 0x000D && !factory); // the other bits stay
    assert(run(0x000D, 0) == BMS_BALANCE_WAS_ON);
    assert(writes == 0 && saved == 0x000D && !factory);

    ignore_write = true;
    assert(run(0x0009, 0) == BMS_BALANCE_FAILED && saved == 0x0009 && !factory);
    ignore_write = false;

    for (int i = 1; i <= 5; i++) { // any answer lost: never left in factory mode
        assert(run(0x0009, i) == BMS_BALANCE_FAILED);
        assert(!factory && (saved == 0x0009 || i == 5));
    }

    uint8_t frame[32] = {0xDD, 0x03, 0, 27};
    frame[16] = 0x80;
    frame[17] = 0x05;
    assert(bms_balancing_cells(frame, 27) == 0x8005); // cells 1, 3 and 16
    assert(bms_balancing_cells(frame, 8) == 0);
    puts("bms balance ok");
    return 0;
}
