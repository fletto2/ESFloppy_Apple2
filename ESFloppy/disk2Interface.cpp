#include <Arduino.h>
#include "BusDiag.h"
#include "soc/gpio_reg.h"
#include "disk2Interface.h"
#include "disk2Utils.h"
#include "SDTask.h"
#include "types.h"

// This source file contains ESFloppy's Disk II and Disk /// emulation code that runs in an infinite loop whenever we're emulating these drives

// The max number of microsteps that we allow before capping the currentMicrostep count
#define MAX_MICROSTEP_COUNT 159 // The WOZ format supports up to 160 quarter-tracks, so we need to cap it there
// Bits sent after the first one in a Disk II read pass while the bus stays still
#define D2_READ_BURST_BITS 7U
// The most bits a burst may grow to while it waits for a 0 bit to end on
#define D2_READ_BURST_MAX 40U

static uint32_t gpioInReg = 0; // The current state of GPIO_IN_REG
static uint32_t gpioIn1Reg = 0; // And GPIO_IN1_REG

static bool ignoreEN35 = true; // Whether or not we should ignore the /EN3.5 signal in Disk II mode

static bool currLED = 0; // The current and previous states of the activity LED
static bool prevLED = 0;

static bool s_d2WrqLow = false; // WRQ was low on the last pass (one bus log record per write session)
static bool updateOutputs = false; // A flag that gets set whenever a disk is inserted or ejected in the current drive, so that we can update our GPIO accordingly

extern ConfigSettings configSettings; // The struct that holds all of the system settings stored in NVS

// Create a new trackParams struct to hold the current state of the track we're on and any pending operations on it for each drive
static TrackParams trackParams[3] = {{0, false, false, 0, 0, true, EjectNone}, 
                                    {1, false, false, 0, 0, true, EjectNone},
                                    {2, false, false, 0, 0, true, EjectNone}};

// The current state of the track buffer and which drive owns it
// Start bufferOwnerTrack at something invalid so that we're forced to do a track load at the very start
static BufferStatus bufferStatus = {180, 1, false, 0, false};

// Pointers to trackParams and bufferStatus used by the UI (which runs on the SD task) to read the status of the drives
// We make disk2UITrackParams an array of 4 pointers instead of 3 so that the UI can always iterate through 4 drive slots without having to worry about out of bounds errors
// And we just fill the last slot with a duplicate of trackParams[2] since it doesn't matter
TrackParams* disk2UiTrackParams[4] = {&trackParams[0], &trackParams[1], &trackParams[2], &trackParams[2]};
BufferStatus* disk2UiBufferStatus = &bufferStatus;

// The current microstep that we're on for each drive; each track consists of 4 of these
static int32_t currentMicrostep[3] = {0, 0, 0};

// The following two LUTs were stolen pretty much directly from FujiNet
// I hate stepper motor phase stuff and it was easier to just use their LUTs instead of having to derive them from scrath like Twiggy
// This one takes PH[3:0] and converts it into a stepper motor ring position 0-7 or -1 if the phase is invalid
static DRAM_ATTR int8_t phaseToRingPosition[16] = {-1, 0, 2, 1, 4, -1, 3, -1, 6, 7, -1, -1, 5, -1, -1, -1};
// And this one takes a ring position and converts it into a microstep delta to add to the current microstep count
static DRAM_ATTR int8_t ringPositionToMicrostep[8]  = { 0, 1, 2, 3, 0, -3, -2, -1};

static bool currDriveSelect[3] = {1, 1, 1}; // The current and previous state of drive select for all 3 possible drives

static uint32_t selectedDrive = 0xFFFFFFFF; // The currently-selected drive, or 0xFFFFFFFF if none are selected
static uint32_t prevSelectedDrive = 0xFFFFFFFF; // And the previously-selected one
static bool prevTrulySelected = false; // And whether we were truly selected on the previous iteration
static uint32_t activeDriveCount = 1;

// Whether or not the disk change latch is currently asserted for each drive; only used on Disk ///
static bool diskChangedLatch[3] = {false, false, false};
// The previous state of diskInserted for each drive; used to detect when a disk is changed
static bool prevDiskInserted[3] = {false, false, false};
#if defined(BOARD_S3CAM)
static bool prevReadOnly[3] = {false, false, false};
// D2-7: on a disk insert the WP sense reads protected for a short time, the
// way the disk body passes the sensor on a real drive. 300 ms at 240 MHz.
#define D2_INSERT_WP_PULSE_CYCLES (300U * 240000U)
static bool insertWpPulse[3] = {false, false, false};
static uint32_t insertWpStart[3] = {0, 0, 0};
#endif

// The bit cell pointer from disk2Utils.cpp; we need to be able to rescale it here when we change tracks in WOZ mode
extern uint32_t cellPointer;
// The last bits read from the track buffer. The lowest one is sent next
extern uint8_t disk2BitWindow;
// And the current bit cell count for this track, also from disk2Utils
extern uint32_t currentBitCount;

// Ejects the disk in the specified Disk II or /// drive; this is mostly stolen from the Twiggy ejectDisk function
__attribute__((optimize("Ofast"))) IRAM_ATTR void ejectDisk2Disk(uint32_t drive, volatile SdTaskInterface* sdTaskInterface, uint8_t* disk2StagingBuffer, uint8_t* disk2GCRBuffer, DiskImageMetadata* metadata) {
    // Mark that the disk is no longer inserted in this drive
    metadata->diskInserted = false;
    if (bufferStatus.bufferDirty == true && bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
        // If the current track on one of the drives is dirty, then we need to write it out before we truly close the disk
        // Wait until the SD card task is finished with its current command before we dispatch it again
        // It's okay to block like this in the eject handler because we're ejecting the disk anyway
        core1WaitSdFinished(sdTaskInterface);
        // Unlike the Twiggy ejectDisk, we need to copy our track buffer into the staging buffer before we dispatch the write
        memcpy(disk2StagingBuffer, disk2GCRBuffer, DISK_II_MAX_TRACK_SIZE);
        bufferStatus.loadPending = false; // And clear loadPending since we're starting a new operation here
        sdTaskInterface->command = WRITE_READ_TRACK;
        sdTaskInterface->writeTrack = bufferStatus.bufferOwnerTrack;
        sdTaskInterface->readTrack = trackParams[drive].currentTrack;
        sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive;
        sdTaskInterface->readDrive = trackParams[drive].drive;
        sdTaskInterface->finished = false;
        __sync_synchronize();
        sdTaskInterface->start = true;
    }
    // Now that we've written out the current track if necessary, we can actually eject the disk
    // So wait until the SD task is done with whatever it's doing
    core1WaitSdFinished(sdTaskInterface);
    if (bufferStatus.bufferDirty == true && bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
        bufferStatus.bufferDirty = false; // Now that we've written it out (if necessary), clear bufferDirty
    }
    sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive; // writeDrive doesn't matter here
    sdTaskInterface->readDrive = trackParams[drive].drive; // Set readDrive to the drive we're ejecting
    trackParams[drive].pendingDispatch = false; // Clear the pendingDispatch flag since we're about to eject the disk
    sdTaskInterface->command = CLOSE_IMAGE; // Now tell it to close the image
    sdTaskInterface->finished = false;
    __sync_synchronize();
    sdTaskInterface->start = true; // And start the task
    // And finally, set bufferOwnerTrack to an invalid value to indicate that the buffer is no longer valid for this drive, if this drive is currently active
    // This will prevent any of the logic that relies on it from running when the disk is no longer present
    if (bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
        bufferStatus.bufferOwnerTrack = 180;
        bufferStatus.loadPending = false;
    }
}

// The main disk interface loop for the Disk II and ///
// It gets three additional arguments that the other interface loops don't get
// One is the staging buffer, which is used to stage a track read/write to/from the SD card before it's copied into the live buffer
// We do it this way because of how I chose to do reads/writes at the flux level here instead of at the sector level, which got rid of the stash that accomplished this same thing
// Another is driveCount, which changes based on how many drives we want to emulate (sensed by which breakout is attached)
__attribute__((optimize("Ofast"))) IRAM_ATTR void disk2Init(uint32_t driveCount) {
    activeDriveCount = driveCount;
    prevSelectedDrive = 0xFFFFFFFF;
    prevTrulySelected = false;
    currLED = 0;
    prevLED = 0;
    updateOutputs = false;
#if HAS_BUS_DIAG
    g_busLive.disk2SelDrive = 0xFFU;
    g_busLive.disk2Track[0] = 0U;
    g_busLive.disk2Track[1] = 0U;
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void disk2ForceDeselect() {
    REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << RDA));
    REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << WRPROT));
    REG_WRITE(GPIO_OUT_W1TC_REG, (1 << LED));
    currLED = 0;
    prevLED = 0;
    prevTrulySelected = false;
    if (prevSelectedDrive < 3) {
        trackParams[prevSelectedDrive].motorOn = false;
    }
    if (bufferStatus.bufferDirty && bufferStatus.bufferOwnerDrive < 3 && !trackParams[bufferStatus.bufferOwnerDrive].pendingDispatch) {
        trackParams[bufferStatus.bufferOwnerDrive].pendingDispatch = true;
    }
    prevSelectedDrive = 0xFFFFFFFF;
    updateOutputs = true;
#if HAS_BUS_DIAG
    g_busLive.disk2SelDrive = 0xFFU;
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void disk2Step(volatile SdTaskInterface* sdTaskInterface, uint8_t disk2StagingBuffer[DISK_II_TRACK_BUFFER_SIZE], uint8_t disk2GCRBuffer[DISK_II_TRACK_BUFFER_SIZE], DiskImageMetadata* metadata[], uint32_t gpioInRegArg, uint32_t gpioIn1RegArg, bool ignoreEN35Arg, bool suppressStep) {
    uint32_t driveCount = activeDriveCount;
    gpioInReg = gpioInRegArg;
    gpioIn1Reg = gpioIn1RegArg;
    ignoreEN35 = ignoreEN35Arg;

    // Next, let's make a variable that tracks whether the current state of /EN3.5 is allowing drive enables or not
    // This is true if /EN3.5 is high or if we're ignoring it (both while in Disk II mode), or if we're in Disk /// mode (where /EN3.5 isn't even a thing)
    bool en35Good = (gpioInReg & (1 << EN35)) || ignoreEN35 || (configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3);
        // Now set the actual drive select states in currDriveSelect
        // Ensure that we can't select more drives than are specified by driveCount, and account for en35Good as well
        currDriveSelect[0] = !(gpioInReg & (1 << ENABLE1)) && !(driveCount < 1) && en35Good; // ENABLE1 selects drive 0
#if DR0_ENABLE2 >= 32
        currDriveSelect[1] = !(gpioIn1Reg & (1 << (ENABLE2 - 32))) && !(driveCount < 2) && en35Good; // ENABLE2 selects drive 1
#else
        currDriveSelect[1] = !(gpioInReg & (1 << ENABLE2)) && !(driveCount < 2) && en35Good; // ENABLE2 selects drive 1
#endif
        currDriveSelect[2] = !(gpioInReg & (1 << ENABLE3)) && !(driveCount < 3) && en35Good; // ENABLE3 selects drive 2

        // Now iterate through all driveCount drives and update the selectedDrive variable to the currently-selected drive, or 0xFFFFFFFF if none are selected
        // If more than one is selected (which should be impossible), then just pick the lowest-numbered one
        selectedDrive = 0xFFFFFFFF; // Reset it to no drive selected
        for (uint32_t i = 0; i < ((driveCount > 3) ? 3 : driveCount); i++) {
            if (currDriveSelect[i]) {
                selectedDrive = i;
                break;
            }
        }
#if defined(BOARD_S3CAM)
        // Count real disk work only. A boot ROM keeps selecting an empty drive while it waits for
        // a disk, so a selected drive alone must not count, or drivesIdle never goes true and web
        // jobs (such as mounting the disk it waits for) never run.
        // The boot menu's virtual disk counts only by its track loads and writes (the mailbox
        // exchange): the 6502 menu leaves the motor on, so D1 stays selected while the menu
        // waits for a key, and counting that would hold every web job, the reboot and the SD
        // card check for as long as the menu is on the screen.
        {
            bool work = bufferStatus.bufferDirty || bufferStatus.loadPending;
            uint32_t n = (driveCount > 3) ? 3 : driveCount;
            for (uint32_t d = 0; d < n && !work; d++) {
                work = trackParams[d].pendingDispatch;
            }
            if (!work && selectedDrive < n) {
                DiskImageMetadata* sel = metadata[selectedDrive];
                work = sel->diskInserted && !sel->virtualMenu;
            }
            if (work) {
                sdTaskInterface->activitySeq = sdTaskInterface->activitySeq + 1;
            }
        }
#endif

        // Now that we know what's selected, do some general housekeeping tasks
        // Start by checking if a track buffer load is pending, and if so, copy the stagingBuffer into our live buffer
        // We also need to be sure that the SD task is finished; otherwise, we'll copy an incomplete version of the track
        // And WRQ also needs to be high; we don't want to overwrite our live track buffer if the host is currently writing to it
#if HAS_BUS_DIAG && ISS140_DIAG
        if (bufferStatus.loadPending && sdTaskInterface->finished && ((gpioInReg & (1 << WRQ)) == 0)) {
            g_busLive.d2CopyWrqWait = g_busLive.d2CopyWrqWait + 1U;
        }
#endif
        if (bufferStatus.loadPending && sdTaskInterface->finished && ((gpioInReg & (1 << WRQ)) != 0)) {
            memcpy(disk2GCRBuffer, disk2StagingBuffer, DISK_II_MAX_TRACK_SIZE);
            bufferStatus.loadPending = false; // Clear the loadPending flag since we just loaded it
#if HAS_BUS_DIAG && ISS140_DIAG
            g_busLive.d2LoadCopies = g_busLive.d2LoadCopies + 1U;
#endif
            // There's a chance that, for a NIB image, the SD task changed the track's bit count if it saved and reread the track thanks to the expand/compress stuff
            // So also update currentBitCount to the value that's currently in disk2TrackBitCounts, and make sure cellPointer is within it
            currentBitCount = metadata[bufferStatus.bufferOwnerDrive]->disk2TrackBitCounts[bufferStatus.bufferOwnerTrack];
            if (cellPointer >= currentBitCount) {
                cellPointer = 0; // If it's out of bounds, just reset it to the start of the track
            }
        }

        // Next, dispatch any pending SD card ops, just like in Twiggy and Sony
        // While Core 0 has just swapped images (EjectInvalidate pending on a drive), dispatch
        // nothing: a write-back of the old buffer would land in the newly opened image.
        // The invalidate below drops it, and the next pass dispatches again.
        bool invalidatePending = false;
        for (int drive = 0; drive < ((driveCount > 3) ? 3 : driveCount); drive++) {
            if (trackParams[drive].ejectRequested == EjectInvalidate) {
                invalidatePending = true;
            }
        }
        for (int drive = 0; drive < ((driveCount > 3) ? 3 : driveCount); drive++) {
            if (trackParams[drive].pendingDispatch && sdTaskInterface->finished && !invalidatePending) {
                // Only dispatch if there's actually something pending and the SD task is finished with its previous op
                if(tryToStartSDDisk2(sdTaskInterface, &trackParams[drive], &bufferStatus, disk2GCRBuffer, disk2StagingBuffer)) {
                    trackParams[drive].pendingDispatch = false; // If the dispatch succeeded, then clear the pendingDispatch flag since we just dispatched it
#if HAS_BUS_DIAG
                    // An empty drive returns true without starting the SD task, log real starts only
                    if (!sdTaskInterface->finished) {
                        busLogPushC1(BUS_EVT_D2_LOAD, (uint8_t)drive, 0, (uint32_t)trackParams[drive].currentTrack, (uint32_t)sdTaskInterface->command);
                    }
#endif
                }
            }
            // Handle eject and flush requests for each drive
            if (trackParams[drive].ejectRequested == EjectForce || trackParams[drive].ejectRequested == EjectNormal) {
                ejectDisk2Disk(drive, sdTaskInterface, disk2StagingBuffer, disk2GCRBuffer, metadata[drive]);
                __sync_synchronize();
                trackParams[drive].ejectRequested = EjectNone; // And clear the ejectRequested flag since we just handled it
            }
#if defined(BOARD_S3CAM)
            else if (trackParams[drive].ejectRequested == EjectFlush) {
                if (metadata[drive]->diskInserted && bufferStatus.bufferDirty && bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
                    core1WaitSdFinished(sdTaskInterface);
                    memcpy(disk2StagingBuffer, disk2GCRBuffer, DISK_II_MAX_TRACK_SIZE);
                    metadata[bufferStatus.bufferOwnerDrive]->disk2TrackBitCounts[bufferStatus.bufferOwnerTrack] = currentBitCount;
                    bufferStatus.loadPending = false;
                    sdTaskInterface->command = WRITE_READ_TRACK;
                    sdTaskInterface->writeTrack = bufferStatus.bufferOwnerTrack;
                    sdTaskInterface->readTrack = bufferStatus.bufferOwnerTrack;
                    sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive;
                    sdTaskInterface->readDrive = bufferStatus.bufferOwnerDrive;
                    bufferStatus.bufferDirty = false;
                    sdTaskInterface->finished = false;
                    __sync_synchronize();
                    sdTaskInterface->start = true;
                }
                __sync_synchronize();
                trackParams[drive].ejectRequested = EjectNone;
            } else if (trackParams[drive].ejectRequested == EjectInvalidate) {
                if (bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
                    bufferStatus.bufferOwnerTrack = 180;
                    bufferStatus.loadPending = false;
                    bufferStatus.bufferDirty = false;
                }
                trackParams[drive].pendingDispatch = false;
#if defined(BOARD_S3CAM)
                prevReadOnly[drive] = !metadata[drive]->readOnly;
#endif
                if (drive == selectedDrive) {
                    updateOutputs = true;
                }
                __sync_synchronize();
                trackParams[drive].ejectRequested = EjectNone;
            }
            bool currReadOnly = metadata[drive]->readOnly;
            if (currReadOnly != prevReadOnly[drive]) {
                prevReadOnly[drive] = currReadOnly;
                if (drive == selectedDrive) {
                    updateOutputs = true;
                }
            }
#else
            else if (trackParams[drive].ejectRequested == EjectInvalidate) {
                if (bufferStatus.bufferOwnerDrive == trackParams[drive].drive) {
                    bufferStatus.bufferOwnerTrack = 180;
                    bufferStatus.loadPending = false;
                    bufferStatus.bufferDirty = false;
                }
                trackParams[drive].pendingDispatch = false;
                if (drive == selectedDrive) {
                    updateOutputs = true;
                }
                __sync_synchronize();
                trackParams[drive].ejectRequested = EjectNone;
            }
#endif
#if defined(BOARD_S3CAM)
            // D2-7: start the insert WP pulse on no disk -> disk (Disk II modes only), end it on time
            if (metadata[drive]->diskInserted && !prevDiskInserted[drive] &&
                configSettings.emulMode != ModeIntDisk3 && configSettings.emulMode != ModeExtDisk3) {
                insertWpPulse[drive] = true;
                insertWpStart[drive] = esp_cpu_get_cycle_count();
            } else if (insertWpPulse[drive] &&
                       (!metadata[drive]->diskInserted ||
                        (uint32_t)(esp_cpu_get_cycle_count() - insertWpStart[drive]) >= D2_INSERT_WP_PULSE_CYCLES)) {
                insertWpPulse[drive] = false;
                if (drive == selectedDrive) {
                    updateOutputs = true;
                }
            }
#endif
            // Next, set the diskChangedLatch for each drive based on whether its diskInserted state has changed since the last iteration
            if (metadata[drive]->diskInserted != prevDiskInserted[drive]) {
                diskChangedLatch[drive] = true;
                if (drive == selectedDrive) {
                    // If the drive is also the selected drive, then we also need to set our updateOutputs flag to signify that we need to update RDA and WRPROT
                    updateOutputs = true;
                }
            }
            prevDiskInserted[drive] = metadata[drive]->diskInserted; // And update prevDiskInserted to the current state
        }

#if HAS_BUS_DIAG && ISS140_DIAG
        g_busLive.d2LoadPending = bufferStatus.loadPending ? 1U : 0U;
        g_busLive.d2SdFinished = sdTaskInterface->finished ? 1U : 0U;
        g_busLive.d2BufDrive = (uint8_t)bufferStatus.bufferOwnerDrive;
        g_busLive.d2BufTrack = (uint8_t)bufferStatus.bufferOwnerTrack;
#endif
        // Next up, do all of the stuff that only happens if a drive is actually selected
        if (selectedDrive < ((driveCount > 3) ? 3 : driveCount)) {
            // If a drive is selected, then we need to do several things
            // Start by computing a couple conditions that we need to know for the rest of the logic
            // The first is whether or not the drive is "truly selected", which is the case if drive select AND /INT/EXT are both asserted in Disk /// mode
            // In Disk II mode, we're always truly selected as long as drive select is asserted; we checked the EN35 condition earlier
            bool trulySelected = ((configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3) && !(gpioInReg & (1 << INT_EXT))) 
                                    || (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified);
            // The second is the disk2Emul flag, which is true if we're emulating a Disk II from Disk /// mode (/A2EMUL low)
            // And it's always true in Disk II mode since obviously we're emulating a Disk II there
            bool disk2Emul = ((configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3) && !(gpioInReg & (1 << A2EMUL)))
                                || (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified);
            
            // Start by setting RDA and WRPROT to outputs since we're going to be driving them
            // Only do this on the first iteration after the drive is selected or a disk is inserted so that we don't waste time doing it every time for no reason
            // And only do this if we're truly selected in Disk /// mode
            if ((prevSelectedDrive != selectedDrive) || (prevTrulySelected != trulySelected) || updateOutputs) {
                updateOutputs = false; // Clear the updateOutputs flag since we're handling it now
                if (trulySelected) {
                    REG_WRITE(GPIO_ENABLE_W1TS_REG, (1 << RDA));
                    REG_WRITE(GPIO_ENABLE_W1TS_REG, (1 << WRPROT));
                    // And also set WRPROT based on the state of readOnly in the metadata for the selected drive
#if defined(BOARD_S3CAM)
                    bool wpSense = metadata[selectedDrive]->readOnly || insertWpPulse[selectedDrive];
#else
                    bool wpSense = metadata[selectedDrive]->readOnly;
#endif
                    if (wpSense) {
                        REG_WRITE(GPIO_OUT_W1TS_REG, (1 << WRPROT));
                    } else {
                        REG_WRITE(GPIO_OUT_W1TC_REG, (1 << WRPROT));
                    }
                } else {
                    // Be completely sure that RDA and WRPROT are tri-stated on Disk /// if our conditions aren't met
                    REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << RDA));
                    REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << WRPROT));
                }
            }

#if HAS_BUS_DIAG && ISS140_DIAG
            g_busLive.d2RdaOutSel = (uint16_t)(REG_READ(GPIO_FUNC0_OUT_SEL_CFG_REG + (RDA * 4)) & 0x1FFU);
            g_busLive.d2RdaOe = (REG_READ(GPIO_ENABLE_REG) & (1U << RDA)) ? 1U : 0U;
            g_busLive.d2Inserted = metadata[selectedDrive]->diskInserted ? 1U : 0U;
#endif
            // Now check WRQ and go call receiveDisk2Flux if it's low and a disk is inserted
            // First determine if we have control over the buffer
            // This the case if our current drive owns the buffer, the current track is the same as the one in the buffer, and there's no pending dispatch
            bool bufferOwner = (bufferStatus.bufferOwnerDrive == selectedDrive) && (bufferStatus.bufferOwnerTrack == trackParams[selectedDrive].currentTrack) && !trackParams[selectedDrive].pendingDispatch;
            if ((gpioInReg & (1 << WRQ)) != 0) {
                s_d2WrqLow = false; // write gate off, the next low starts a new session
            }
            if (((gpioInReg & (1 << WRQ)) == 0) && metadata[selectedDrive]->diskInserted) {
                // One bus log record per write gate session
                bool wrqStart = !s_d2WrqLow;
                s_d2WrqLow = true;
                uint32_t wrFlags = (bufferOwner ? D2W_OWNER : 0U) | (trulySelected ? D2W_SELECTED : 0U) | (metadata[selectedDrive]->readOnly ? D2W_READONLY : 0U);
                uint32_t wrTrack = (uint32_t)trackParams[selectedDrive].currentTrack & 0xFFU;
                // Only capture write flux when we own the buffer, are truly selected, and the disk is writable
                if (bufferOwner && trulySelected && !metadata[selectedDrive]->readOnly) {
                    bufferStatus.loadPending = false; // If we are in fact the buffer owner, then cancel any loads

                    uint32_t wrStart = esp_cpu_get_cycle_count();
                    uint32_t wrCells = receiveDisk2Flux(disk2GCRBuffer, metadata[selectedDrive], &bufferStatus, ignoreEN35, configSettings, selectedDrive);
                    uint32_t wrCycles = esp_cpu_get_cycle_count() - wrStart;
                    gpioInReg = REG_READ(GPIO_IN_REG); // Refresh gpioInReg after returning since it may have been a while
                    wrFlags |= D2W_CAPTURED | (wrCells ? D2W_EDGES : 0U);
                    busLogPushC1(BUS_EVT_D2_WRITE, (uint8_t)selectedDrive, busCyclesToUsCapped(wrCycles), wrTrack | (wrFlags << 8), wrCells);
                    if ((gpioInReg & (1 << WRQ)) != 0) {
                        s_d2WrqLow = false;
                    }
                } else {
                    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << RDA));
                    if (wrqStart) {
                        busLogPushC1(BUS_EVT_D2_WRITE, (uint8_t)selectedDrive, 0, wrTrack | (wrFlags << 8), 0);
                    }
                }
                // If we don't own the buffer, the disk is write-protected, or Disk /// conditions aren't met, leave buffer untouched
            } else if (metadata[selectedDrive]->diskInserted && bufferOwner) {
                // If WRQ is high, then transmit flux pulses over RDA (assuming a disk inserted)
                // Still make sure that we're the buffer owner though; if not, then we don't want to transmit because the data could be in an intermediate state or for another drive
                // This function returns after every single bit so that we can do other housekeeping tasks in the main loop
                // This is completely harmless if we're in Disk // mode with /INT/EXT high since we already set RDA to an input earlier anyway
                // But if we're in Disk /// mode, not emulating a Disk II, and the disk changed latch is set, then we need to tell it to hold RDA high
                transmitDisk2Flux(disk2GCRBuffer, metadata[selectedDrive], &bufferStatus, (!disk2Emul && diskChangedLatch[selectedDrive]));
#if defined(BOARD_S3CAM)
                // The rest of this pass and the main loop around it walk every drive
                // and check Core 0's requests, and now and then took longer than the 3 us left
                // before the next edge, so the host lost sectors (Mode 11 most). While nothing
                // on the bus changes, send 7 more bits here, a byte per pass, and go on until the
                // next bit is a 0: the pass takes longer than the time to the next edge,
                // and a 0 has no edge to be late for. Any change
                // of a phase, an enable, WRQ or /EN3.5 ends the burst within one bit, and the
                // pass after it handles the change as before.
                if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII ||
                    configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
                    // With pin9Ignore the caller forced ENABLE2 high in its snapshot, so leave
                    // ENABLE2 out of the compare
                    uint32_t burstMask0 = (1U << PH0) | (1U << PH1) | (1U << PH2) | (1U << PH3) |
                                          (1U << ENABLE1) | (1U << WRQ) | (1U << EN35);
#if DR0_ENABLE2 < 32
                    if (!sdTaskInterface->pin9Ignore) {
                        burstMask0 |= (1U << ENABLE2);
                    }
#endif
                    const uint32_t want0 = gpioInReg & burstMask0;
#if DR0_ENABLE2 >= 32
                    const uint32_t burstMask1 = sdTaskInterface->pin9Ignore ? 0U : (1U << (ENABLE2 - 32));
                    const uint32_t want1 = gpioIn1Reg & burstMask1;
#endif
                    for (uint32_t b = 0; b < D2_READ_BURST_MAX && (b < D2_READ_BURST_BITS || (disk2BitWindow & 1U)); b++) {
                        if ((REG_READ(GPIO_IN_REG) & burstMask0) != want0) {
                            break;
                        }
#if DR0_ENABLE2 >= 32
                        if ((REG_READ(GPIO_IN1_REG) & burstMask1) != want1) {
                            break;
                        }
#endif
                        transmitDisk2Flux(disk2GCRBuffer, metadata[selectedDrive], &bufferStatus, false);
                    }
                }
#endif
            } else {
                // If no disk is inserted or we're not the buffer owner, then hold RDA high
                REG_WRITE(GPIO_OUT_W1TS_REG, (1 << RDA));
            }

            // Next, handle the stepper motor phase logic for the selected drive; start by reading in PH[3:0]
            // If we're in Disk /// mode, then only do this if we're truly selected (drive select AND /INT/EXT asserted)
            if (trulySelected && !suppressStep) {
                // The pins are arranged PH[0:3] in gpioInReg, so we need to reverse them
                uint32_t currPH = ((gpioInReg & (1 << PH0)) ? 1 : 0) | ((gpioInReg & (1 << PH1)) ? 2 : 0) | ((gpioInReg & (1 << PH2)) ? 4 : 0) | ((gpioInReg & (1 << PH3)) ? 8 : 0);
                // Now feed currPH into the phaseToRingPosition LUT to get the current ring position
                int8_t currRingPosition = phaseToRingPosition[currPH];
                // The previous ring position is just the low 3 bits of the microstep count
                int8_t prevRingPosition = currentMicrostep[selectedDrive] & 0x7;
                // Now feed those into the ringPositionToMicrostep LUT to get the delta to add to the current microstep count
                // Only do this if the ring position is not -1 though
                if (currRingPosition != -1) {
                    // Update the current microstep count using the ringPositionToMicrostep LUT
                    currentMicrostep[selectedDrive] += ringPositionToMicrostep[(currRingPosition - prevRingPosition + 8) % 8];
                }
                // Don't let the currentMicrostep go below 0
                if (currentMicrostep[selectedDrive] < 0) {
                    currentMicrostep[selectedDrive] = 0;
                }
                // And don't let it go above MAX_MICROSTEP_COUNT
                if (currentMicrostep[selectedDrive] > MAX_MICROSTEP_COUNT) {
                    currentMicrostep[selectedDrive] = MAX_MICROSTEP_COUNT;
                }
                // Next, update the current track based on the microstep count
                // In the raw modes, each microstep is a quarter-track, so we divide by 4 to get the current track
                // But in WOZ mode, we actually need to count quarter-tracks, so we just use the raw microstep count directly
                if (metadata[selectedDrive]->imageType == WOZ) {
                    trackParams[selectedDrive].currentTrack = currentMicrostep[selectedDrive];
                } else {
                    trackParams[selectedDrive].currentTrack = currentMicrostep[selectedDrive] >> 2;
                }

                // Given that we just checked the phase signals, this is also a perfect time to clear the disk changed latch on Disk ///
                // But only do this if we're in Disk /// mode and not emulating a Disk II
                if (!disk2Emul) {
                    // If PH1 is asserted, then clear the latch for this drive since the host is acknowledging that it saw the change
                    if (gpioInReg & (1 << PH1)) {
                        diskChangedLatch[selectedDrive] = false;
                    }
                }

            }

            // If we just switched from one drive or track to another, then dispatch a read of the new drive's current track and possibly a write of the old drive's track
            // There's one situation in which we don't want to do this though, and it only applies when we're using a WOZ image
            // If we just changed tracks and both the previous and current tracks both point to the same TRKS entry, then it's not counted as a track change
            // So we're not supposed to dispatch a read/write of the new track in that case, since it's actually the same one as before
            bool changedTracks = metadata[selectedDrive]->imageType == WOZ ? (bufferStatus.bufferOwnerTrack >= 160 || metadata[selectedDrive]->wozTmap[trackParams[selectedDrive].currentTrack] != metadata[selectedDrive]->wozTmap[bufferStatus.bufferOwnerTrack]) 
                                                                            : (trackParams[selectedDrive].currentTrack != bufferStatus.bufferOwnerTrack);
            if (bufferStatus.bufferOwnerDrive != selectedDrive || changedTracks) {
                if (!trackParams[selectedDrive].pendingDispatch) {
                    // If a dispatch to the SD task isn't already pending, then we can set up a pending one with the current seek
                    trackParams[selectedDrive].pendingDispatch = true; // Mark that a dispatch is pending so we don't overwrite the pending command with a new one if the host seeks again
                }
                // Try to start the read and/or write for this seek on the SD card task if it isn't busy
                if (tryToStartSDDisk2(sdTaskInterface, &trackParams[selectedDrive], &bufferStatus, disk2GCRBuffer, disk2StagingBuffer)) {
                    trackParams[selectedDrive].pendingDispatch = false; // Clear the pendingDispatch flag since we just dispatched it
#if HAS_BUS_DIAG
                    // An empty drive returns true on every pass without starting the SD task, which flooded the ring
                    if (!sdTaskInterface->finished) {
                        busLogPushC1(BUS_EVT_D2_LOAD, (uint8_t)selectedDrive, 0, (uint32_t)trackParams[selectedDrive].currentTrack, (uint32_t)sdTaskInterface->command);
                    }
#endif
                }
            } else if (bufferStatus.bufferOwnerTrack != trackParams[selectedDrive].currentTrack) {
                // If we haven't "changed tracks" by the WOZ definition, but still executed a seek to a different track, then we still need to update bufferOwnerTrack to the new track so that we don't get stuck on the old one
                bufferStatus.bufferOwnerTrack = trackParams[selectedDrive].currentTrack;
            }

            // Also flash the activity LED just like we do in the other interfaces
            if ((esp_cpu_get_cycle_count() >> 25) & 1) {
                currLED = 1;
            } else {
                currLED = 0;
            }

            // Only do the actual write to the LED if its state has changed since the last iteration
            if (currLED != prevLED) {
                if (currLED) {
                    REG_WRITE(GPIO_OUT_W1TS_REG, 1 << LED);
                } else {
                    REG_WRITE(GPIO_OUT_W1TC_REG, 1 << LED);
                }
            }

            // Also set motorOn to true for whichever drive is selected
            trackParams[selectedDrive].motorOn = true;

            // Now that we're done with everything, update prevTrulySelected to the current trulySelected state
            prevTrulySelected = trulySelected;

        } else {
            // If no drive is selected, then we need to tri-state RDA and WRPROT and turn the LED off
            // Only do this on the very first iteration after the drive is deselected so that we don't waste a ton of time
            if (prevSelectedDrive != selectedDrive) {
                REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << RDA));
                REG_WRITE(GPIO_ENABLE_W1TC_REG, (1 << WRPROT));
                REG_WRITE(GPIO_OUT_W1TC_REG, 1 << LED);
                currLED = 0;
                // Also set motorOn to false for the previously-selected drive since it's no longer selected
                if (prevSelectedDrive < 3) {
                    trackParams[prevSelectedDrive].motorOn = false;
                }
                // And check to see if the buffer is dirty and needs to be written out; if so, then dispatch a write if one isn't already going
                if (bufferStatus.bufferDirty && !trackParams[bufferStatus.bufferOwnerDrive].pendingDispatch) {
                    trackParams[bufferStatus.bufferOwnerDrive].pendingDispatch = true;
                }
            }
        }

#if HAS_BUS_DIAG
        if (selectedDrive < 2U) {
            g_busLive.disk2Track[selectedDrive] = (uint8_t)trackParams[selectedDrive].currentTrack;
        }
        if (selectedDrive != prevSelectedDrive) {
            g_busLive.disk2SelDrive = (selectedDrive < 2U) ? (uint8_t)selectedDrive : 0xFFU;
            if (configSettings.emulMode != ModeApple2Unified && configSettings.emulMode != ModeApple2gsUnified) {
                g_busLive.owner = (selectedDrive < 2U) ? BUS_OWNER_DISK2 : BUS_OWNER_IDLE;
            }
            uint32_t phNib = ((gpioInReg & (1 << PH0)) ? 1U : 0U) | ((gpioInReg & (1 << PH1)) ? 2U : 0U) |
                             ((gpioInReg & (1 << PH2)) ? 4U : 0U) | ((gpioInReg & (1 << PH3)) ? 8U : 0U);
            uint32_t trkVal = (selectedDrive < 2U) ? (uint32_t)trackParams[selectedDrive].currentTrack : 0U;
            busLogPushC1(BUS_EVT_D2_ENABLE, g_busLive.disk2SelDrive, 0, trkVal, phNib | (suppressStep ? 0x100U : 0U));
        }
#endif

        // And last but not least, update the previous drive select to the current one
        prevSelectedDrive = selectedDrive;
        // As well as the previous LED state
        prevLED = currLED;
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void disk2Loop(volatile SdTaskInterface* sdTaskInterface, uint8_t disk2StagingBuffer[DISK_II_TRACK_BUFFER_SIZE], uint8_t disk2GCRBuffer[DISK_II_TRACK_BUFFER_SIZE], DiskImageMetadata* metadata[]) {
    uint32_t driveCount = 1;
    if (configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
        driveCount = 2;
    }
    if (configSettings.emulMode == ModeExtDisk3) {
        driveCount = 3;
    }

    disk2Init(driveCount);

    while (1) {
#if HAS_BUS_DIAG
        busDiagUpdateTickC1();
#endif
        if (sdTaskInterface->menuCommitHold) {
            // Core 0 is swapping drive images: deselect and park, no SD dispatch until released
            disk2ForceDeselect();
            __sync_synchronize();
            sdTaskInterface->menuCommitAck = true;
            continue;
        }
        if (sdTaskInterface->menuCommitAck) {
            sdTaskInterface->menuCommitAck = false;
        }
        uint32_t in0 = REG_READ(GPIO_IN_REG);
        uint32_t in1 = REG_READ(GPIO_IN1_REG);
        if (ignoreEN35 && (in0 & (1 << EN35))) {
            ignoreEN35 = false;
        }
        disk2Step(sdTaskInterface, disk2StagingBuffer, disk2GCRBuffer, metadata, in0, in1, ignoreEN35, false);
    }
}