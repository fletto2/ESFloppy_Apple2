#pragma once
#include "types.h"

// Header file for the SD card, OLED, and serial task that runs on the other core
// It handles reading/writing tracks to the SD card, updating the OLED, and handling serial comms
// This way, the main core can focus on the timing-sensitive protocol stuff without having to worry about all this overhead

#define MAX_DEBUG_STRING_LENGTH 255 // The max length of a debug string that can be sent to the SD card task for printing over serial

// This function tries to dispatch any pending SD card operations (if there are any) to the SD card task if it's finished with its previous operation
// Use this for floppy drives, not for DCD/SmartPort
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDFloppy(volatile SdTaskInterface* sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus);

// This is an alternate tryToStartSD for Disk II and /// emulation, which deals with some additional complexity of how we handle the track buffer
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDDisk2(volatile SdTaskInterface* sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, uint8_t* liveBuffer, uint8_t* stagingBuffer);

// And this function is the same as above, but for the block-based DCD/SmartPort modes
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDBlock(volatile SdTaskInterface* sdTaskInterface, uint32_t driveNum, uint32_t blockNum, bool write);

// Core 1 side of the Core 0 hold (menuCommitHold / menuCommitAck), used while Core 0 closes and
// reopens drive images (boot menu commit, re-arm, disk swap). Core 1 acks only where it touches
// no drive state and starts no SD op: the idle branch of its loop, or a spin that waits on the
// SD task. After the SD op finishes, a spin stays parked until Core 0 drops the hold, so nothing
// posted for the old image can run after Core 0 reopens the slot. Core 0 always drops the hold
// within its timeout, so the park is bounded.
static inline __attribute__((always_inline)) void core1ParkWhileHeld(volatile SdTaskInterface* sdTaskInterface) {
    while (sdTaskInterface->menuCommitHold) {
        __sync_synchronize();
        sdTaskInterface->menuCommitAck = true;
    }
}

// Wait for the SD task to finish its current op (replaces a bare while (!finished) spin)
static inline __attribute__((always_inline)) void core1WaitSdFinished(volatile SdTaskInterface* sdTaskInterface) {
    while (!sdTaskInterface->finished) {
        if (sdTaskInterface->menuCommitHold) {
            __sync_synchronize();
            sdTaskInterface->menuCommitAck = true;
        }
    }
    core1ParkWhileHeld(sdTaskInterface);
}

// Core 0 side: raise the hold and wait up to timeoutMs for Core 1 to ack, running any SD op
// Core 1 posted before it parked (on the old image). Returns false on a timeout, with the hold
// dropped again: the caller must then change nothing. Returns true at once before initDone
// (Core 1 is not running a drive loop yet). Call sdTaskReleaseCore1() after a true return.
bool sdTaskHoldCore1(uint32_t timeoutMs);
void sdTaskReleaseCore1();

// This function is used to send debug messages (character strings) from the main core to the SD card task core
// They're stored in a ring buffer and printed over serial whenever the SD core gets a chance
IRAM_ATTR void debugPrint(const char* inString, uint32_t length);

// Checks if the firmware version string given in newVersion is newer than currentVersion
bool isNewerVersion(const char* newVersion, const char* currentVersion);

// This function checks to see if a firmware update file is present on the SD card and if so, upgrades/downgrades the firmware
void attemptFirmwareUpdate();

// This is the actual task itself that runs on the other core
void sdCardTask(void* params);

extern ConfigSettings configSettings;
extern char driveFilenames[MAX_DRIVE_SLOTS][1024];
TrackParams* getTrackParams(uint32_t drive);
void loadBootTimeImages();

#if defined(BOARD_S3CAM)
#if ENABLE_OLED_UI
extern volatile bool oledFrameDirty;
void triggerVirtualButton(uint8_t button, uint32_t holdMs);
#endif
void pumpSdTaskCommand(SdTaskParams* sdTaskParams);
// Core 0: post an eject or flush for a track drive without replacing a request Core 1 has not
// taken yet (waits for EjectNone, up to timeoutMs). False on a timeout, nothing posted.
bool sdTaskPostEject(uint32_t drive, EjectType req, uint32_t timeoutMs);
void safeReboot();
void requestSafeReboot(uint32_t delayMs = 0);
const char* getOtaRunningLabel();
uint32_t getOtaNextSlotSize();
const char* getOtaLastStatus();
#endif