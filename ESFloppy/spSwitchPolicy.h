#pragma once
#include <stdint.h>

// What a removable SmartPort unit does after a disk switch (insert edge).
//
// Modes 10 and 11 (unified): act like a real UniDisk 3.5. READ, WRITE, FORMAT and CONTROL are
// served on the new disk at once. The switch is reported only by bit 0 of the STATUS byte, and
// the flag is cleared once the host has taken a STATUS reply that carried it. OFFLINE comes
// only from a unit that holds no disk (checked by the callers, not here).
//
// Other modes (SmartPort FD, Alex's rule, unchanged): the first READ or WRITE after a switch is
// refused with OFFLINE (DISKSW for an extended command) and clears the flag. FORMAT and
// CONTROL answer OFFLINE/DISKSW too but leave the flag. STATUS reports bit 0 and keeps it.
//
// Pure functions, so tests/test_sp_switch.cpp checks them on the host.

enum SpSwitchIoAnswer : uint8_t {
    SP_SWIO_SERVE = 0,   // do the command on the disk now in the unit
    SP_SWIO_OFFLINE = 1, // refuse with Status_OFFLINE (normal command)
    SP_SWIO_DISKSW = 2   // refuse with Status_DISKSW (extended command)
};

// Answer of a READ, WRITE, FORMAT or CONTROL to a pending switch
static inline __attribute__((always_inline)) SpSwitchIoAnswer spSwitchIoAnswer(bool unified, bool switched, bool removable, bool extended) {
    if (!switched || !removable || unified) {
        return SP_SWIO_SERVE;
    }
    return extended ? SP_SWIO_DISKSW : SP_SWIO_OFFLINE;
}

// Whether a READ or WRITE that reached the disk clears the switch flag (Alex's rule only)
static inline __attribute__((always_inline)) bool spSwitchIoClears(bool unified) {
    return !unified;
}

// Whether the STATUS byte carries bit 0 (switched)
static inline __attribute__((always_inline)) bool spSwitchStatusBit(bool switched, bool removable) {
    return switched && removable;
}

// Whether a STATUS reply that carried bit 0 clears the flag once the host has taken it. Not a
// reply with an error in its STAT field (a bad packet checksum): the host drops its data.
static inline __attribute__((always_inline)) bool spSwitchStatusClears(bool unified, bool reported, bool statusOk) {
    return unified && reported && statusOk;
}

// Whether a unit holds another disk than at the last look. smartPortStep looks only
// while SmartPort has the bus, so an eject and an insert can both fall between two looks: the
// unit then reads "inserted" both times, and only the mount count (mounted) tells them apart.
// The boot menu unit turning into an image is the boot, not a swap.
static inline __attribute__((always_inline)) bool spInsertIsSwitch(bool inserted, bool prevInserted, bool mounted, bool prevVirtualMenu) {
    return inserted && (!prevInserted || (mounted && !prevVirtualMenu));
}

// A disk that goes in after a STATUS reply was built and before the host took it is not
// the one the reply reported, so taking that reply must not clear the flag of this unit.
static inline __attribute__((always_inline)) uint32_t spSwitchClearAfterInsert(uint32_t clearUnit, uint32_t insertedUnit) {
    return (clearUnit == insertedUnit) ? 0xFFFFFFFFU : clearUnit;
}
