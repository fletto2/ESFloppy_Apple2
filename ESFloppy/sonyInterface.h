#pragma once
#include "types.h"

// Header file for the Sony 3.5" drive register-level interfaces (Mac/Lisa loop and Apple IIgs dual-drive step)

#if ENABLE_MAC_LISA
// Ejects the disk in the single Sony drive
__attribute__((optimize("Ofast"))) IRAM_ATTR void ejectDisk(volatile SdTaskInterface* sdTaskInterface, DiskImageMetadata* metadata);

// The main register-access loop for the Mac/Lisa Sony drive interface
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyLoop(volatile SdTaskInterface* sdTaskInterface, GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]);
#endif

#if ENABLE_SONY
// Pointers to dual-drive IIgs Sony state for Core 0 status and flush operations
extern TrackParams* sonyDualUiTrackParams[2];
extern BufferStatus* sonyDualUiBufferStatus;

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualInit(bool flutterTach, DiskImageMetadata* metadata[]);
// Core 0, boot menu commit with Core 1 parked: the drive's next invalidate is the
// commit, not a swap, so it does not set "disk switched"
void sonyDualAcceptCommit(uint32_t driveIdx);
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualForceDeselect();
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualStep(
    uint32_t driveIdx,
    uint32_t gpioInReg,
    uint32_t gpioIn1Reg,
    volatile SdTaskInterface* sdTaskInterface,
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]);
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualHousekeeping(
    uint32_t gpioInReg,
    volatile SdTaskInterface* sdTaskInterface,
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]);
#endif