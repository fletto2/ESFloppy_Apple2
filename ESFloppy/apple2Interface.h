#pragma once
#include <Arduino.h>
#include "types.h"

// Unified Core 1 IRAM interface running Dual Disk II, SmartPort HD, and optional Dual 3.5" Sony
__attribute__((optimize("Ofast"))) IRAM_ATTR void apple2Loop(
    volatile SdTaskInterface* sdTaskInterface,
    uint8_t disk2StagingBuffer[DISK_II_TRACK_BUFFER_SIZE],
    uint8_t disk2GCRBuffer[DISK_II_TRACK_BUFFER_SIZE],
    uint8_t spBlockBuffer[SP_BLOCK_BUFFER_SIZE],
#if ENABLE_SONY
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
#endif
    DiskImageMetadata* metadata[],
    bool enableSony);
