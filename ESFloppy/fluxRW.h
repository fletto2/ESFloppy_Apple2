#pragma once
#include "types.h"

// Header file for the routines for reading and writing flux data to and from Sony/Twiggy floppy drives

// This function gets called whenever the host tries to read data from the floppy drive
// It checks if it's time to send out a new flux transition, and if so, it bit-bangs it out on the RDA pin
// We need speed here, so make sure to stick it in IRAM and optimize it as much as possible
__attribute__((optimize("Ofast"))) IRAM_ATTR void transmitTrack(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, DiskImageMetadata* metadata, uint32_t activeEnablePin = DR1, bool checkEn35 = false);

// This helper function gets called by receiveSector to interpret the raw data coming from the host, extract prologues, and stick everything into the data buffer
// It returns true once the full header or sector data has been received, and false if we need to keep receiving more data
// It also modifies writeState to indicate to the caller whether we're still in the prologue, reading the header, or reading the data
__attribute__((optimize("Ofast"))) IRAM_ATTR bool processRawWriteData(uint32_t rawInputData, uint8_t* dataBuffer, WriteState& writeState, bool newReception);

// This function gets called whenever the host pulls WRQ low and starts writing data to the disk
// Note that it's called receiveSector instead of receiveTrack because the host only writes one sector at a time
__attribute__((optimize("Ofast"))) IRAM_ATTR void receiveSector(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, DiskImageMetadata* metadata, uint32_t activeEnablePin = DR1, bool checkEn35 = false);

// Drains pending stashed sectors matching the current buffer owner track and drive into trackBufferGCR
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDrainStash(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, BufferStatus* bufferStatus, DiskImageMetadata* metadata);

// Returns true if the write stash currently contains at least one entry queued for drive
__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashHasEntriesForDrive(uint32_t drive);

// True if the stash holds sectors for this drive and track (the ones the buffer must take in
// before it can be written back or reused)
__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashHasEntriesForDriveTrack(uint32_t drive, int32_t track);

// Peeks at the oldest stashed entry for drive without modifying the queue
__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashPeekForDrive(uint32_t drive, int32_t* trackOut);

// Discards all stashed entries queued for drive (used on EjectInvalidate)
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDropStashForDrive(uint32_t drive, BufferStatus* bufferStatus);

// Resets write stash state (called on dual-Sony init)
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyResetStash();
