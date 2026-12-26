// SPDX-License-Identifier: GPL-3.0-or-later
// Who may pair, no hardware access so it runs on the host.
// Host test: test/test_pair_gate.c
#pragma once

#include <stdbool.h>
#include <stdint.h>

// True when a remote that is not on the list may join: the first one always,
// later ones only while a paired remote has pairing open and there is room.
static inline bool pair_gate_open(int paired, int max, int64_t now_us, int64_t open_until_us)
{
    return paired == 0 || (paired < max && now_us < open_until_us);
}
