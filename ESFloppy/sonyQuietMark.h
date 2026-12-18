#pragma once
#include "types.h"

// The boot commit's "quiet" mark for one IIgs 3.5" drive (sonyDualAcceptCommit). Core 0
// sets it with Core 1 held, right after it posts the commit's EjectInvalidate on that drive. It
// stands for that one invalidate: the insert edge and the invalidate Core 1 then finds in the
// same pass do not set "disk switched".
//
// Core 0 can replace the invalidate before Core 1 gets to the drive (a Web UI eject posts
// EjectForce, a write-protect change or a button flush posts EjectFlush, without the hold), for
// example while the host keeps Disk II or SmartPort busy and the 3.5" housekeeping does not run.
// The mark must then go too: kept, it would hide the next real insert (a Web UI mount opens the
// image without an invalidate) and every one after it, until some later invalidate.
//
// Call once per drive pass with the request read for that pass. Returns whether the mark
// applies to this pass. The caller clears the mark when it handles the invalidate.
static inline __attribute__((always_inline)) bool sonyQuietMarkForPass(volatile bool* quietMark, EjectType req) {
    if (*quietMark && req != EjectInvalidate) {
        *quietMark = false;
    }
    return *quietMark;
}
