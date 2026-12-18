#pragma once
#include "types.h"

// Header file for ESFloppy's SmartPort interface code

// Clears out all of our internal state, including the unit numbers if clearUnits is true
__attribute__((optimize("Ofast"))) IRAM_ATTR void resetState(bool clearUnits);

__attribute__((optimize("Ofast"))) IRAM_ATTR void smartPortInit(DiskImageMetadata* metadata[]);
__attribute__((optimize("Ofast"))) IRAM_ATTR void smartPortStep(volatile SdTaskInterface* sdTaskInterface, uint8_t *blockBuffer, DiskImageMetadata* metadata[], uint32_t currentGPIO);
// Core 0, menu commit with Core 1 parked: the units as they are now, no switch pending
void smartPortAcceptCommit(DiskImageMetadata* metadata[]);
__attribute__((optimize("Ofast"))) IRAM_ATTR bool smartPortIsActive();

// The main loop for the SmartPort interface; we call it from loop() and then infinite-loop inside it forever
__attribute__((optimize("Ofast"))) IRAM_ATTR void smartPortLoop(volatile SdTaskInterface* sdTaskInterface, uint8_t *blockBuffer, DiskImageMetadata* metadata[]);