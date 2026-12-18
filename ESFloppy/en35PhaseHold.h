#pragma once
#include <stdint.h>

// D2-1: phase lines written while /EN3.5 is low are 3.5" register
// addresses (CA0 to CA2, LSTRB), not Disk II steps. They stay on the bus
// when /EN3.5 rises, and a Disk II enabled then would step toward them.
// The hold keeps Disk II stepping off until the host changes a phase line
// with /EN3.5 high. From that change on, steps work as normal.
struct En35PhaseHold {
    bool active;
    uint8_t heldPH;
};

// Call once per Core 1 pass with the honored /EN3.5 state and PH[3:0].
// Returns true while Disk II stepping must be held.
static inline __attribute__((always_inline)) bool en35PhaseHoldUpdate(En35PhaseHold* hold, bool en35Low, uint32_t rawPH) {
    if (en35Low) {
        hold->active = true;
        hold->heldPH = (uint8_t)rawPH;
    } else if (hold->active && (uint8_t)rawPH != hold->heldPH) {
        hold->active = false;
    }
    return hold->active;
}
