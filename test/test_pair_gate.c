// SPDX-License-Identifier: GPL-3.0-or-later
#include <assert.h>
#include <stdio.h>
#include "../main/pair_gate.h"

int main(void)
{
    assert(pair_gate_open(0, 4, 100, 0));     // new receiver: first remote joins
    assert(!pair_gate_open(1, 4, 100, 0));    // it has an owner: strangers stay out
    assert(pair_gate_open(1, 4, 100, 101));   // the owner opened it
    assert(!pair_gate_open(1, 4, 101, 101));  // and the time ran out
    assert(!pair_gate_open(4, 4, 100, 101));  // no room, even if opened
    puts("pair gate ok");
}
