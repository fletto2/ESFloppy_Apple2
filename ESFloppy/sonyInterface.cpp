#include "board.h"
#if ENABLE_SONY
#include <Arduino.h>
#include <esp_cpu.h>
#include "BusDiag.h"
#include "fluxRW.h"
#include "GPIO.h"
#include "LEDC.h"
#include "SDTask.h"
#include "sonyInterface.h"
#include "sonyQuietMark.h"
#include "types.h"

#if ENABLE_MAC_LISA
// The routines for emulating the Sony drive's register-level interface with the Lisa's floppy controller

static char debugString[MAX_DEBUG_STRING_LENGTH]; // A string buffer for sending debug messages to the SD card task for printing over serial

bool prevLSTRB = 0;
bool currLSTRB = 0;

bool ledcAttached = false;
StepDirection stepDirection = OUT;
bool stepComplete = true;

uint32_t tachFreq = 0;
uint32_t prevTachFreq = 0;
uint32_t prevTachUpdateTime = 0;
uint32_t tachTrack = 0xFFFFFFFF;
uint32_t tachBaseDivider = 0;
uint32_t tachFlutterDivider = 0;
static bool prevDiskInserted = false; // The previous state of the diskInserted flag
static bool rdaControl = true; // Whether or not we have control of the RDA line (as opposed to it being in a high-Z state)

// Create a new trackParams struct to hold the current state of the track we're on and any pending operations on it
static TrackParams trackParams = {1, false, false, 0, 0, true, EjectNone};
static BufferStatus bufferStatus = {0, 1, false, 0, false}; // The current state of the track buffer and which drive owns it (although there's only one drive here)

// Pointers to trackParams and bufferStatus used by the UI (which runs on the SD task) to read the status of the drive
TrackParams* sonyUiTrackParams = &trackParams;
BufferStatus* sonyUiBufferStatus = &bufferStatus;

// Ejects the disk in the Sony drive
__attribute__((optimize("Ofast"))) IRAM_ATTR void ejectDisk(volatile SdTaskInterface* sdTaskInterface, DiskImageMetadata* metadata) {
    // Clear diskInserted immediately so sonyLoop cannot re-enter ejectDisk while closing
    metadata->diskInserted = false;
    // First make sure that any pending writes are flushed to the image; dispatch the SD task the same way as usual
    if (bufferStatus.bufferDirty == true) {
        // Wait until the SD card task is finished with its current command before we dispatch it again
        // It's okay to block like this in the eject handler because we're ejecting the disk anyway
        while (sdTaskInterface->finished == false);
        sdTaskInterface->writeTrack = bufferStatus.bufferOwnerTrack;
        sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive;
        sdTaskInterface->readDrive = trackParams.drive;
        sdTaskInterface->command = WRITE_READ_TRACK;
        sdTaskInterface->readTrack = trackParams.currentTrack;
        bufferStatus.bufferDirty = false;
        sdTaskInterface->finished = false;
        __sync_synchronize();
        sdTaskInterface->start = true;
    }
    // Wait until the SD card task is done with its current command
    while (sdTaskInterface->finished == false);
    trackParams.pendingDispatch = false; // Clear the pendingDispatch flag since we're about to eject the disk
    sdTaskInterface->command = CLOSE_IMAGE; // Now tell it to close the image
    sdTaskInterface->finished = false;
    sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive;
    sdTaskInterface->readDrive = trackParams.drive;
    __sync_synchronize();
    sdTaskInterface->start = true; // And start the task
    trackParams.motorOn = false; // Turn off the motor too
    bufferStatus.bufferOwnerTrack = 100; // Also set the buffer owner track to something invalid so that we don't accidentally write a track from an ejected disk to the wrong disk image
    __sync_synchronize();
    // And finally, set trackParams.ejectRequested to EjectNone (if it's not already) to indicate that the eject has been completed
    trackParams.ejectRequested = EjectNone;
}

// The main register-access loop for the Sony drive interface
__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyLoop(volatile SdTaskInterface* sdTaskInterface, GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]) {
    // Don't do anything unless the drive is enabled (DR1 low)
        // When it's enabled, we check for commands to the drive
        // The read/write register comes in on CA2-CA0 (PH2-PH0) and the low bit (SEL) is on HDS
        // As long as the drive is enabled and LSTRB (PH3) is low, we put the contents of that register on the bus
        // But when LSTRB goes high, we write whatever's on the bus into a register
        // Now the data to write is on CA2 (PH2) and the register is determined by CA1-CA0 (PH1-PH0) and HDS
        // Let's edge-trigger on LSTRB going high instead of level-trigger
        // Reading EJECT always returns 0, to eject a disk you have to write a 1 to EJECT but LSTRB has to be high for at least 500ms
        // MOTORON shouldn't do anything unless a disk is inserted
        // The host sets STEP to 0 to step the heads, but the drive must set it back to 1 again within 12ms. I'm guessing the host polls for this, and since we're planning on writing to the SD card during steps, we need to make sure to only set it back to 1 after the SD card write is finished
    
    // Run everything in here in a while(1) so that we don't waste time returning to the main loop after each iteration
    while (1) {
        // First up, read in the states of all the I/O pins that we care about
        uint32_t gpioIn = REG_READ(GPIO_IN_REG); // Read the GPIO input register
#if defined(BOARD_S3CAM)
        // Count real disk work only. A Mac with no disk keeps /ENBL toggling to poll the drive
        // status, so /ENBL alone must not count, or drivesIdle never goes true and web jobs stall.
        if ((!(gpioIn & (1 << DR1)) && (trackParams.motorOn || !(gpioIn & (1 << WRQ))))
            || trackParams.pendingDispatch || bufferStatus.stashCount > 0 || bufferStatus.bufferDirty) {
            sdTaskInterface->activitySeq = sdTaskInterface->activitySeq + 1;
        }
#endif

        // Set the side in trackParams to the current state of HDS
        trackParams.side = (gpioIn & 1 << HDS) ? 1 : 0;

        // Every loop iteration, try to dispatch any pending SD card ops from previous seeks, if there are any
        if (tryToStartSDFloppy(sdTaskInterface, &trackParams, &bufferStatus)) {
            stepComplete = true; // If we successfully started a new operation, set stepComplete to true if we were in the middle of a step
            trackParams.pendingDispatch = false; // Clear the pendingDispatch flag since we just dispatched it
        }

        // If a disk was just inserted, dispatch an SD card read to make sure that the track buffer is filled with the correct data for the new disk
        if (metadata[1]->diskInserted && !prevDiskInserted) {
            trackParams.pendingDispatch = true;
            trackParams.trackChanged = true;
        }
        prevDiskInserted = metadata[1]->diskInserted; // Update prevDiskInserted for the next iteration

#if defined(BOARD_S3CAM)
        if (bufferStatus.stashCount > 0 && sdTaskInterface->finished && (gpioIn & (1 << WRQ))) {
            receiveSector(trackBufferGCR, sdTaskInterface, &trackParams, &bufferStatus, metadata[1]);
        }
#endif

        // If the user has requested a force eject of the disk through the UI, then go ahead and do it
        // Make sure to do this regardless of whether the drive is enabled or not
        if (trackParams.ejectRequested == EjectForce) {
            if (!metadata[1]->diskInserted) {
                // If the disk isn't inserted, then just clear the ejectRequested flag and do nothing
                trackParams.ejectRequested = EjectNone;
            } else {
                ejectDisk(sdTaskInterface, metadata[1]);
            }
        }
#if defined(BOARD_S3CAM)
        else if (trackParams.ejectRequested == EjectFlush && bufferStatus.stashCount == 0) {
            if (metadata[1]->diskInserted && bufferStatus.bufferDirty && bufferStatus.bufferOwnerDrive == trackParams.drive) {
                while (sdTaskInterface->finished == false);
                sdTaskInterface->writeTrack = bufferStatus.bufferOwnerTrack;
                sdTaskInterface->writeDrive = bufferStatus.bufferOwnerDrive;
                sdTaskInterface->readDrive = trackParams.drive;
                sdTaskInterface->command = WRITE_READ_TRACK;
                sdTaskInterface->readTrack = trackParams.currentTrack;
                bufferStatus.bufferOwnerDrive = trackParams.drive;
                bufferStatus.bufferOwnerTrack = trackParams.currentTrack;
                bufferStatus.bufferDirty = false;
                sdTaskInterface->finished = false;
                __sync_synchronize();
                sdTaskInterface->start = true;
            }
            __sync_synchronize();
            trackParams.ejectRequested = EjectNone;
        }
#endif

        // If the drive motor is on, then we want to blink the LED to indicate activity
        if (trackParams.motorOn && ((esp_cpu_get_cycle_count() >> 25) & 1)) {
            REG_WRITE(GPIO_OUT_W1TS_REG, 1 << LED);
        } else {
            REG_WRITE(GPIO_OUT_W1TC_REG, 1 << LED);
        }

        if ((gpioIn & (1 << DR1)) == 0) { // If the drive is enabled, then we need to check for commands
            // Start by being sure that we have control of RDA
            if (!rdaControl) {
                // If not, then go ahead and take control
                REG_WRITE(GPIO_ENABLE_W1TS_REG, 1 << RDA);
                rdaControl = true;
            }

            // Now handle the TACH output; use our LUT to figure out what the LEDC divider value should be for the current track's TACH frequency
            // Remember that we have to output a slightly different TACH frequency for the Mac vs the Lisa, so pick the appropriate LUT
            // And given that we're going to have to do some flutter stuff in a second, let's also only update the TACH frequency once per millisecond for the sake of speed
            uint32_t currentTime = esp_cpu_get_cycle_count();
            // We want to update immediately though if we've changed tracks since that's a "real" change that's not just flutter
            if (trackParams.currentTrack != tachTrack) {
                // In that case, read the proper divider and flutter values from the LUTs and store them for later use
                // This way, we only do a flash read here once when we have plenty of time, and not every single time we update the frequency down below
                tachBaseDivider = metadata[1]->systemType == SystemLisa ? tachDividerPerTrackLisa[trackParams.currentTrack] : tachDividerPerTrackMac[trackParams.currentTrack];
                tachFlutterDivider = tachDividerPerTrackMacFlutter[trackParams.currentTrack];
                // Also update tachTrack to the current track
                tachTrack = trackParams.currentTrack;
                // But set prevTachUpdateTime to 1ms ago so that we immediately update the frequency down below
                prevTachUpdateTime = currentTime - 240000;
            }
            // If it's time to update the frequency, then we have a bit more work to do
            if (currentTime - prevTachUpdateTime >= 240000) {
                prevTachUpdateTime = currentTime;
                tachFreq = tachBaseDivider; // Start by assuming the TACH frequency is constant (which it is on the Lisa)
                if (metadata[1]->systemType == SystemMac) {
                    // If we're in Mac mode then we need to flutter the TACH frequency between two different values instead of keeping it constant
                    // Apparently the 128K/512K ROM samples TACH, changes PWM, and then samples again, expecting a different value the second time
                    // If the value is the same, then it divides by zero and crashes the Mac
                    // This is why 800K drives don't work on the 128K/512K; they don't respond to changes on PWM, and neither do we
                    // But if we flutter TACH by about 0.25% with a period of 640ms, the Mac is happy and doesn't crash
                    // Thanks to Steve from BMOW for figuring this out: https://www.bigmessowires.com/2013/10/17/fixing-30-year-old-apple-rom-bugs/
                    // Instead of just switching between the two values every 320ms, let's use them to linearly interpolate the TACH frequency between the two bounds over a 640ms period
                    // So it'll basically be a sawtooth wave ramp between the two values, which should make it a lot less likely for the Mac to sample the same value twice
                    uint32_t phaseTime = (currentTime / 240000) % 640; // Get the current time within the 640ms flutter period
                    // And interpolate between the two frequencies based on the time
                    tachFreq = tachFreq - (tachFreq - tachFlutterDivider) * phaseTime / 640;
                }
            }
            // Only update the TACH pulse width in the LEDC if the motor is on (DUH) and if it's changes since the last time we touched it
            if (trackParams.motorOn && tachFreq != prevTachFreq) {
                setFreqRaw(tachFreq, 8); // Set the LEDC divider value to our TACH frequency with 8-bit duty resolution
                prevTachFreq = tachFreq;
            }

            // If WRQ is low on a writable inserted disk or we have stashed sectors to write out, handle receiveSector
            if ((((gpioIn & (1 << WRQ)) == 0) && metadata[1]->diskInserted && !metadata[1]->readOnly) || bufferStatus.stashCount > 0) {
                receiveSector(trackBufferGCR, sdTaskInterface, &trackParams, &bufferStatus, metadata[1]);
                return; // This makes sure that we refresh gpioIn with an updated read after we get back from receiveSector
            }
                
            currLSTRB = (gpioIn & (1 << PH3)) ? 1 : 0; // Read the current state of LSTRB (PH3)
            if (currLSTRB == 0) { // If LSTRB is low, then we need to put the selected register on the bus
                // Figure out which register the host wants to read from
                uint8_t regNum = ((gpioIn & (1 << PH2)) ? 8 : 0) | ((gpioIn & (1 << PH1)) ? 4 : 0) | ((gpioIn & (1 << PH0)) ? 2 : 0) | ((gpioIn & (1 << HDS)) ? 1 : 0);
                // Now we need to figure out what data to send for that register
                if (regNum != 7 && ledcAttached) { // If we're not reading the TACH register, make sure to stop any ongoing tach pulse generation
                    // Only do this if it's not already detached since repeatedly detaching it wastes tons of time
                    ledcAttached = false;
                    GPIOControl(RDA); // Give the GPIO registers control of the RDA pin back so we can bit-bang data to it
                }
                switch (regNum) {
                    case 0: // /DIRTN register (head step direction)
                        writeRDA(stepDirection);
                        break;
                    case 1: // /CSTIN register (false if disk inserted, else true)
                        writeRDA(metadata[1]->diskInserted ? 0 : 1);
                        break;
                    case 2: // /STEP register (host sets low to step heads, drive sets high when step is complete)
                        writeRDA(stepComplete);
                        break;
                    case 3: // /WRPROT register (low if disk is write-protected, else high)
                        writeRDA(!metadata[1]->readOnly); // Set this to whatever the readOnly flag is reporting
                        break;
                    case 4: // /MOTORON register (low if motor is on, else high)
                        writeRDA(trackParams.motorOn ? 0 : 1);
                        break;
                    case 5: // /TK0 register (low if heads are on track 0, else high)
                        writeRDA((trackParams.currentTrack == 0) ? 0 : 1);
                        break;
                    case 6: // /EJECT register (write-only, always returns 0)
                        writeRDA(0);
                        break;
                    case 7: // /TACH register (produces 60 pulses per revolution when motor is on)
                        // We already computed the TACH frequency and wrote it to the LEDC up above, so all we need to do here is attach the LEDC if it isn't already
                        // Make sure to only attach it if the motor is on though
                        if (trackParams.motorOn) {
                            if (!ledcAttached) {
                                // If the LEDC isn't attached to the RDA pin, then give it control over RDA
                                LEDCControl(RDA);
                                ledcAttached = true; // And mark that it's attached
                            }
                        } else {
                            // If the motor is off, then make sure the LEDC is detached from RDA
                            if (ledcAttached) {
                                // Give GPIO control over RDA again
                                GPIOControl(RDA);
                                ledcAttached = false;
                            }
                            writeRDA(0); // And set RDA low since we're now idle
                        }
                        break;
                    case 8: // RDDATA register for head 0
                        // If the drive's motor is running, then transmit data for side 0; otherwise, do nothing
                        if (trackParams.motorOn) {
                            transmitTrack(trackBufferGCR, sdTaskInterface, &trackParams, &bufferStatus, metadata[1]);
                        }
                        break;
                    case 9: // RDDATA register for head 1; only valid for 800k drives
                        // If the drive's motor is running, then transmit data for side 1; otherwise, do nothing
                        if (trackParams.motorOn) {
                            transmitTrack(trackBufferGCR, sdTaskInterface, &trackParams, &bufferStatus, metadata[1]);
                        }
                        break;
                    case 12: // SIDES register; returns 0 for 400K drives, 1 for 800K drives
                        // Hard-code this to always return 1 even if it's a 400K disk
                        // The Lisa seems to only re-check this value when the FDC first starts up, so making it dynamic can cause issues if we switch from a 400K to 800K disk without rebooting
                        // Hard-coding to 1 simulates the behavior of having a real 800K drive plugged in all the time anyway
                        //writeRDA(metadata[1]->driveType == Drive800 ? 1 : 0);
                        writeRDA(1);
                        break;
                    case 13: // /READY register; returns 0 if the drive is ready for a read/write, or 1 if not
                        // The drive is NOT ready when we're in the middle of a step, the motor is off, or there's no disk in the drive
                        // So set this to 1 if the SD task is busy, an SD dispatch is pending, the motor is off, or diskInserted is false, and 0 otherwise
                        writeRDA(sdTaskInterface->finished == false || trackParams.pendingDispatch == true || trackParams.motorOn == false || metadata[1]->diskInserted == false);
                        break;
                    case 14: // /DRVIN register; hard-coded to 0 as a way for the host to detect a drive connected
                        writeRDA(0);
                        break;
                    case 15: // REVISED register; used to indicate whether this is a 400K "original" or 800K "revised" drive
                        // If we set this to a 0, then this will be seen as a 699-0285 400K drive, whereas if we set it to a 1, it'll be seen as a 699-0326 800K drive
                        // We're emulating an 800K drive, so set this to 1 all the time
                        writeRDA(1);
                        break;
                    default: // If an invalid register is selected, just return 0
                        writeRDA(0);
                        break;
                }
            }
            // Otherwise, if LSTRB (PH3) is on a rising edge, then we need to write to a register
            else if (prevLSTRB == 0 && currLSTRB == 1) {
                // So figure out which register the host wants to write to
                uint8_t regNum = ((gpioIn & (1 << PH1)) ? 4 : 0) | ((gpioIn & (1 << PH0)) ? 2 : 0) | ((gpioIn & (1 << HDS)) ? 1 : 0);
                bool regData = (gpioIn & (1 << PH2)) ? 1 : 0; // The data to write is on CA2 (PH2)
                // Now write the data to the selected register
                switch (regNum) {
                    case 0: // /DIRTN register (head step direction, low for IN, high for OUT)
                        stepDirection = regData ? OUT : IN;
                        break;
                    case 2: // /STEP register (host sets low to step heads, drive sets high when step is complete)
                        if (regData == 0) { // If the host is trying to step the heads
                            // We don't necessraily always want to step the heads here; if the SD card task is still busy, then we can't step until it's done
                            if (!trackParams.pendingDispatch) {
                                // If a dispatch to the SD task isn't already pending, then we can set up a pending one with the current seek
                                trackParams.pendingDispatch = true; // Mark that a dispatch is pending so we don't overwrite the pending command with a new one if the host seeks again
                            }

                            // Now we can actually perform the step; this way, currentTrack keeps up with the actual track but we don't disturb the SD task until it's done
                            if (stepDirection == IN) { // If stepping IN, increment the track
                                if (trackParams.currentTrack < 79) {
                                    trackParams.currentTrack++;
                                }
                            }
                            else { // If stepping OUT, decrement the track
                                if (trackParams.currentTrack > 0) {
                                    trackParams.currentTrack--;
                                }
                            }

                            trackParams.trackChanged = true; // Mark that the track has changed so we can reset the sector back to 0 in transmitTrack
                            // If we're in Mac mode, then we want to mark the step as complete immediately so that when the Mac polls STEP, it reads a 1
                            // The Lisa conforms with the drive spec and will actually wait longer before stepping again if STEP is still low when it goes to poll
                            // But the Mac gives up after about 5ms of step being low and assumes something went wrong if it hasn't gone high yet
                            // Another example of the Lisa being thoughtfully-designed and the Mac being pretty horrible by comparison
                            // So if we're in Mac mode, say stepComplete = true to please it, but in Lisa mode, set it false now and only flip it back true once the next track is truly ready
                            if (metadata[1]->systemType == SystemMac) {
                                stepComplete = true;
                            } else {
                                stepComplete = false;
                            }
                            // Try to start the read and/or write for this seek on the SD card task if it isn't busy
                            if (tryToStartSDFloppy(sdTaskInterface, &trackParams, &bufferStatus)) {
                                stepComplete = true; // And mark that we're done with the current step if we were able to start the operation
                                trackParams.pendingDispatch = false; // Clear the pendingDispatch flag since we just dispatched it
                            }
                        }
                        break;
                    case 4: // /MOTORON register (low to turn motor on, high to turn motor off)
                        trackParams.motorOn = (regData == 0);
                        if (!trackParams.motorOn) {
                            // If the motor just turned off, this is a prime opportunity to write the current track to the image if necessary
                            // This works basically the same as in the step case above, except that we don't need to change the track number since we're not stepping
                            if (bufferStatus.bufferDirty == true && !trackParams.pendingDispatch) {
                                trackParams.pendingDispatch = true;
                                if (tryToStartSDFloppy(sdTaskInterface, &trackParams, &bufferStatus)) {
                                    stepComplete = true;
                                    trackParams.pendingDispatch = false;
                                }
                            }
                        }
                        break;
                    case 6: // EJECT register (write-only, write a 1 to eject the disk)
                        // On a 400K drive, this register must be held high for at least 500ms to eject the disk, but this isn't the case on an 800K drive
                        // Since we're emulating an 800K drive, just eject the moment we see a 1; this should work fine even on the Lisa
                        if (regData == 1 && metadata[1]->diskInserted) {
                            ejectDisk(sdTaskInterface, metadata[1]);
                        }
                        break;
                    default:
                        // Do nothing for writes to other (invalid) registers
                        break;
                }
            }
            prevLSTRB = currLSTRB; // Update prevLSTRB for the next iteration
        } else {
            // If the drive is disabled, make sure the step direction is OUT (this is the idle state)
            stepDirection = OUT;
            // Also, if we're still in control of RDA, then we need to release it into a high-impedance state so another drive can use it if needed
            if (rdaControl) {
                GPIOControl(RDA); // There's a chance the LEDC is attached to RDA, so first disconnect that
                ledcAttached = false;
                REG_WRITE(GPIO_ENABLE_W1TC_REG, 1 << RDA); // Then disable the RDA pin's output
                rdaControl = false; // And mark that we no longer have control of it
            }
            // And sit here until the drive gets enabled again
        }
    }
}
#endif // ENABLE_MAC_LISA

// Dual-drive Apple 3.5" Sony interface for Apple IIgs Unified mode
struct SonyDualDriveState {
    TrackParams trackParams;
    StepDirection stepDirection;
    bool stepComplete;
    bool prevLSTRB;
    bool prevDiskInserted;
    bool diskSwitched;
    bool closingWait;
    uint32_t tachTrack;
    uint32_t tachBaseDivider;
    uint32_t tachFlutterDivider;
    uint32_t tachFreq;
    uint32_t prevTachUpdateTime;
};

static SonyDualDriveState s_dualDrives[SONY_MAX_DRIVES];
// Set by Core 0 (boot menu commit, Core 1 parked) so the commit's image change and
// EjectInvalidate do not mark the drive "switched". Consumed by Core 1 with the invalidate,
// dropped if another request replaced that invalidate first (sonyQuietMark.h).
static DRAM_ATTR volatile bool s_dualQuietSwitch[SONY_MAX_DRIVES];

void sonyDualAcceptCommit(uint32_t driveIdx) {
    if (driveIdx < SONY_MAX_DRIVES) {
        s_dualQuietSwitch[driveIdx] = true;
        __sync_synchronize();
    }
}
static BufferStatus s_dualBufferStatus = {100, SONY_SLOT_BASE, false, 0, false};
static bool s_dualFlutterTach = false;
static bool s_dualTachAttached = false;
static bool s_dualOutputsActive = false;
static uint32_t s_dualPrevTachFreq = 0;
static uint32_t s_prevSelectedDrive = 0xFFU;

TrackParams* sonyDualUiTrackParams[2] = {&s_dualDrives[0].trackParams, &s_dualDrives[1].trackParams};
BufferStatus* sonyDualUiBufferStatus = &s_dualBufferStatus;

#if HAS_BUS_DIAG
// Last level answered per drive for the logged sense registers, 0xFF = none yet
static DRAM_ATTR uint8_t s_lastSenseLevel[SONY_MAX_DRIVES][16];

static inline __attribute__((always_inline__)) void logSonySense(uint32_t driveIdx, uint8_t regNum, bool level) {
    uint8_t lv = level ? 1U : 0U;
    if (s_lastSenseLevel[driveIdx][regNum] != lv) {
        s_lastSenseLevel[driveIdx][regNum] = lv;
        busLogPushC1(BUS_EVT_SONY_SENSE, (uint8_t)driveIdx, 0, regNum, lv);
    }
}
#endif

static inline __attribute__((always_inline__)) void writeSonySense(bool state) {
    uint32_t reg = state ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG;
#if SONY_IIGS_SENSE_MODE == 0
    REG_WRITE(reg, (1U << WRPROT));
#elif SONY_IIGS_SENSE_MODE == 1
    REG_WRITE(reg, (1U << RDA));
#else
    REG_WRITE(reg, (1U << RDA) | (1U << WRPROT));
#endif
}

static inline __attribute__((always_inline__)) void enableSonyOutputs() {
    if (!s_dualOutputsActive) {
#if SONY_IIGS_SENSE_MODE == 1
        REG_WRITE(GPIO_ENABLE_W1TS_REG, (1U << RDA));
#else
        REG_WRITE(GPIO_ENABLE_W1TS_REG, (1U << RDA) | (1U << WRPROT));
#endif
        s_dualOutputsActive = true;
    }
}

static inline __attribute__((always_inline__)) void attachSonyTach() {
    if (!s_dualTachAttached) {
#if SONY_IIGS_SENSE_MODE == 0
        LEDCControl(WRPROT);
#elif SONY_IIGS_SENSE_MODE == 1
        LEDCControl(RDA);
#else
        LEDCControl(WRPROT);
        LEDCControl(RDA);
#endif
        s_dualTachAttached = true;
    }
}

static inline __attribute__((always_inline__)) void detachSonyTach() {
    if (s_dualTachAttached) {
#if SONY_IIGS_SENSE_MODE == 0
        GPIOControl(WRPROT);
#elif SONY_IIGS_SENSE_MODE == 1
        GPIOControl(RDA);
#else
        GPIOControl(WRPROT);
        GPIOControl(RDA);
#endif
        s_dualTachAttached = false;
    }
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualInit(bool flutterTach, DiskImageMetadata* metadata[]) {
    s_dualFlutterTach = flutterTach;
    s_dualTachAttached = false;
    s_dualOutputsActive = false;
    s_dualPrevTachFreq = 0;
    s_prevSelectedDrive = 0xFFU;

    s_dualBufferStatus.bufferOwnerTrack = 100;
    s_dualBufferStatus.bufferOwnerDrive = SONY_SLOT_BASE;
    s_dualBufferStatus.bufferDirty = false;
    s_dualBufferStatus.stashCount = 0;
    s_dualBufferStatus.loadPending = false;
    sonyResetStash();

    for (uint32_t i = 0; i < SONY_MAX_DRIVES; i++) {
        SonyDualDriveState& st = s_dualDrives[i];
        st.trackParams.drive = SONY_SLOT_BASE + i;
        st.trackParams.motorOn = false;
        st.trackParams.pendingDispatch = false;
        st.trackParams.currentTrack = 0;
        st.trackParams.side = false;
        st.trackParams.trackChanged = true;
        st.trackParams.ejectRequested = EjectNone;
        st.stepDirection = OUT;
        st.stepComplete = true;
        st.prevLSTRB = false;
        // A disk already in the drive when Core 1 starts (power-on, the Boot Menu Off
        // commit just before) is the baseline, not a switch, as in MAME (a load clears the
        // change flag). Any request queued before Core 1 started is dropped above, so the
        // quiet mark has nothing left to cover.
        st.prevDiskInserted = metadata[SONY_SLOT_BASE + i]->diskInserted;
        st.diskSwitched = false;
        s_dualQuietSwitch[i] = false;
        st.closingWait = false;
        st.tachTrack = 0xFFFFFFFFU;
        st.tachBaseDivider = tachDividerPerTrackMac[0];
        st.tachFlutterDivider = tachDividerPerTrackMacFlutter[0];
        st.tachFreq = st.tachBaseDivider;
        st.prevTachUpdateTime = 0;
    }
#if HAS_BUS_DIAG
    memset(s_lastSenseLevel, 0xFF, sizeof(s_lastSenseLevel));
    g_busLive.sonySelDrive = 0xFFU;
    g_busLive.sonyTrack[0] = 0;
    g_busLive.sonyTrack[1] = 0;
    g_busLive.sonyMotor[0] = 0;
    g_busLive.sonyMotor[1] = 0;
    g_busLive.sonySwitched[0] = 0;
    g_busLive.sonySwitched[1] = 0;
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualForceDeselect() {
    detachSonyTach();
    REG_WRITE(GPIO_ENABLE_W1TC_REG, (1U << RDA) | (1U << WRPROT));
    REG_WRITE(GPIO_OUT_W1TC_REG, (1U << LED));
    s_dualOutputsActive = false;
    s_prevSelectedDrive = 0xFFU;
    for (uint32_t i = 0; i < SONY_MAX_DRIVES; i++) {
        s_dualDrives[i].prevLSTRB = false;
    }
#if HAS_BUS_DIAG
    g_busLive.sonySelDrive = 0xFFU;
#endif
}

// Processes Core 0 completion, stash drain, ejects, and pending dispatches for one drive
__attribute__((optimize("Ofast"))) static IRAM_ATTR void processSonyDriveBackground(
    uint32_t driveIdx,
    uint32_t gpioInReg,
    volatile SdTaskInterface* sdTaskInterface,
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]) {
    uint32_t slot = SONY_SLOT_BASE + driveIdx;
    SonyDualDriveState& st = s_dualDrives[driveIdx];
    DiskImageMetadata* meta = metadata[slot];

    // Read once per pass: the quiet mark below and the request handling use the same value
    EjectType req = st.trackParams.ejectRequested;
    // The boot commit's mark covers only the commit's own invalidate (sonyQuietMark.h)
    bool quiet = sonyQuietMarkForPass(&s_dualQuietSwitch[driveIdx], req);

    // Detect media insert/eject transitions (unless a host/UI eject close is in flight)
    if (!st.closingWait && meta->diskInserted != st.prevDiskInserted) {
        st.prevDiskInserted = meta->diskInserted;
        // The boot commit's change is not a swap the host could have seen
        if (!quiet) {
            st.diskSwitched = true;
        }
        if (!meta->diskInserted) {
            if (s_dualBufferStatus.bufferOwnerDrive == slot) {
                s_dualBufferStatus.bufferOwnerTrack = 100;
                s_dualBufferStatus.bufferDirty = false;
            }
            st.trackParams.pendingDispatch = false;
        } else {
            st.trackParams.trackChanged = true;
            if (st.trackParams.motorOn) {
                st.trackParams.pendingDispatch = true;
            }
        }
    }

    // Handle pending UI / host eject, stash drain, or flush requests without wedging Core 1
    if (req == EjectInvalidate) {
        sonyDropStashForDrive(slot, &s_dualBufferStatus);
        if (s_dualBufferStatus.bufferOwnerDrive == slot) {
            s_dualBufferStatus.bufferOwnerTrack = 100;
            s_dualBufferStatus.bufferDirty = false;
        }
        st.trackParams.pendingDispatch = false;
        st.trackParams.trackChanged = true;
        if (quiet) {
            // Boot commit. The host booted (or is about to boot) the disk now in the
            // drive and saw no other disk there, so it starts with no switch pending, as after
            // a power-on with the disk already in. The commit's image is the new baseline.
            st.diskSwitched = false;
            st.prevDiskInserted = meta->diskInserted;
            s_dualQuietSwitch[driveIdx] = false;
        } else {
            st.diskSwitched = true;
        }
        st.closingWait = false;
        __sync_synchronize();
        st.trackParams.ejectRequested = EjectNone;
    } else if ((req == EjectForce || req == EjectNormal) && !st.closingWait) {
        meta->diskInserted = false;
        st.prevDiskInserted = false;
        st.diskSwitched = true;
        st.closingWait = true;
#if HAS_BUS_DIAG
        busLogPushC1(BUS_EVT_SONY_EJECT, (uint8_t)driveIdx, 0, (uint32_t)req, 0);
#endif
    }

    // Drain any stashed sectors for whichever drive owns trackBufferGCR right now
    if (s_dualBufferStatus.stashCount > 0 && sdTaskInterface->finished &&
        s_dualBufferStatus.bufferOwnerDrive < MAX_DRIVE_SLOTS && (gpioInReg & (1U << WRQ))) {
        sonyDrainStash(trackBufferGCR, sdTaskInterface, &s_dualBufferStatus, metadata[s_dualBufferStatus.bufferOwnerDrive]);
    }

    // Switch buffer to a stashed track for this drive so cross-drive/cross-track stashes drain without deadlocking
    int32_t stashTrack = -1;
    if (req != EjectInvalidate && sdTaskInterface->finished && (gpioInReg & (1U << WRQ)) && sonyStashPeekForDrive(slot, &stashTrack)) {
        if (stashTrack < 0 || stashTrack >= 80 || (!meta->diskInserted && !st.closingWait)) {
            sonyDropStashForDrive(slot, &s_dualBufferStatus);
        } else if ((s_dualBufferStatus.bufferOwnerDrive != slot || s_dualBufferStatus.bufferOwnerTrack != stashTrack) &&
                   !(s_dualBufferStatus.bufferOwnerDrive < MAX_DRIVE_SLOTS &&
                     sonyStashHasEntriesForDriveTrack(s_dualBufferStatus.bufferOwnerDrive, s_dualBufferStatus.bufferOwnerTrack))) {
            // Also while the motor runs: waiting for motor-off deadlocked when the host kept the
            // motor on (its writes go to the stash and nothing drains). The current owner's
            // own stashed sectors drain first; a read of the owner's track reloads it later.
            if (s_dualBufferStatus.bufferDirty && s_dualBufferStatus.bufferOwnerDrive < MAX_DRIVE_SLOTS &&
                s_dualBufferStatus.bufferOwnerTrack >= 0 && s_dualBufferStatus.bufferOwnerTrack < 80) {
                sdTaskInterface->writeTrack = s_dualBufferStatus.bufferOwnerTrack;
                sdTaskInterface->writeDrive = s_dualBufferStatus.bufferOwnerDrive;
                sdTaskInterface->command = WRITE_READ_TRACK;
            } else {
                sdTaskInterface->command = READ_TRACK;
            }
            s_dualBufferStatus.bufferDirty = false;
            sdTaskInterface->readDrive = slot;
            sdTaskInterface->readTrack = stashTrack;
            s_dualBufferStatus.bufferOwnerDrive = slot;
            s_dualBufferStatus.bufferOwnerTrack = stashTrack;
            sdTaskInterface->finished = false;
            __sync_synchronize();
            sdTaskInterface->start = true;
        }
    }

#if defined(BOARD_S3CAM)
    if (req == EjectFlush) {
        if (meta->diskInserted && s_dualBufferStatus.bufferDirty && s_dualBufferStatus.bufferOwnerDrive == slot) {
            if (sdTaskInterface->finished && !sonyStashHasEntriesForDrive(slot)) {
                sdTaskInterface->writeTrack = s_dualBufferStatus.bufferOwnerTrack;
                sdTaskInterface->writeDrive = slot;
                sdTaskInterface->readDrive = slot;
                sdTaskInterface->readTrack = st.trackParams.currentTrack;
                sdTaskInterface->command = WRITE_READ_TRACK;
                s_dualBufferStatus.bufferOwnerDrive = slot;
                s_dualBufferStatus.bufferOwnerTrack = st.trackParams.currentTrack;
                s_dualBufferStatus.bufferDirty = false;
                sdTaskInterface->finished = false;
                __sync_synchronize();
                sdTaskInterface->start = true;
                __sync_synchronize();
                st.trackParams.ejectRequested = EjectNone;
            }
        } else if (!sonyStashHasEntriesForDrive(slot)) {
            __sync_synchronize();
            st.trackParams.ejectRequested = EjectNone;
        }
    } else
#endif
    if (req == EjectForce || req == EjectNormal) {
        if (sdTaskInterface->finished && !sonyStashHasEntriesForDrive(slot)) {
            if (s_dualBufferStatus.bufferDirty && s_dualBufferStatus.bufferOwnerDrive == slot) {
                sdTaskInterface->writeTrack = s_dualBufferStatus.bufferOwnerTrack;
                sdTaskInterface->writeDrive = slot;
                sdTaskInterface->readDrive = slot;
                sdTaskInterface->readTrack = st.trackParams.currentTrack;
                sdTaskInterface->command = WRITE_READ_TRACK;
                s_dualBufferStatus.bufferOwnerDrive = slot;
                s_dualBufferStatus.bufferOwnerTrack = st.trackParams.currentTrack;
                s_dualBufferStatus.bufferDirty = false;
                sdTaskInterface->finished = false;
                __sync_synchronize();
                sdTaskInterface->start = true;
            } else {
                st.trackParams.pendingDispatch = false;
                st.trackParams.motorOn = false;
                if (s_dualBufferStatus.bufferOwnerDrive == slot) {
                    s_dualBufferStatus.bufferOwnerTrack = 100;
                    s_dualBufferStatus.bufferDirty = false;
                }
                sdTaskInterface->command = CLOSE_IMAGE;
                sdTaskInterface->writeDrive = slot;
                sdTaskInterface->readDrive = slot;
                sdTaskInterface->finished = false;
                __sync_synchronize();
                sdTaskInterface->start = true;
                st.closingWait = false;
                __sync_synchronize();
                st.trackParams.ejectRequested = EjectNone;
            }
        }
    }

    // Dispatch track load/flush when requested and Core 0 is free
    if (st.trackParams.pendingDispatch && !st.closingWait) {
        if (tryToStartSDFloppy(sdTaskInterface, &st.trackParams, &s_dualBufferStatus)) {
            st.trackParams.pendingDispatch = false;
#if HAS_BUS_DIAG
            busLogPushC1(BUS_EVT_SONY_LOAD, (uint8_t)driveIdx, 0, (uint32_t)st.trackParams.currentTrack, (uint32_t)sdTaskInterface->command);
#endif
        }
    }

#if HAS_BUS_DIAG
    g_busLive.sonyTrack[driveIdx] = (uint8_t)st.trackParams.currentTrack;
    g_busLive.sonyMotor[driveIdx] = st.trackParams.motorOn ? 1U : 0U;
    g_busLive.sonySwitched[driveIdx] = st.diskSwitched ? 1U : 0U;
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualHousekeeping(
    uint32_t gpioInReg,
    volatile SdTaskInterface* sdTaskInterface,
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]) {
    for (uint32_t i = 0; i < SONY_MAX_DRIVES; i++) {
        processSonyDriveBackground(i, gpioInReg, sdTaskInterface, trackBufferGCR, metadata);
#if defined(BOARD_S3CAM)
        // Count real disk work only. The IIgs boot scan turns both 3.5" motors on and leaves
        // them on with the drives disabled, so motorOn alone must not count here,
        // or drivesIdle never goes true. sonyDualStep counts motorOn while a drive is enabled.
        const SonyDualDriveState& st = s_dualDrives[i];
        if (st.trackParams.pendingDispatch || st.trackParams.ejectRequested != EjectNone) {
            sdTaskInterface->activitySeq = sdTaskInterface->activitySeq + 1U;
        }
#endif
    }
#if defined(BOARD_S3CAM)
    if (s_dualBufferStatus.stashCount > 0) {
        sdTaskInterface->activitySeq = sdTaskInterface->activitySeq + 1U;
    }
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDualStep(
    uint32_t driveIdx,
    uint32_t gpioInReg,
    uint32_t gpioIn1Reg,
    volatile SdTaskInterface* sdTaskInterface,
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    DiskImageMetadata* metadata[MAX_DRIVE_SLOTS]) {
    (void)gpioIn1Reg;
    if (driveIdx >= SONY_MAX_DRIVES) {
        return;
    }
    uint32_t slot = SONY_SLOT_BASE + driveIdx;
    SonyDualDriveState& st = s_dualDrives[driveIdx];
    DiskImageMetadata* meta = metadata[slot];

#if HAS_BUS_DIAG
    g_busLive.sonySelDrive = (uint8_t)driveIdx;
#endif

    st.trackParams.side = (gpioInReg & (1U << HDS)) ? true : false;
    if (meta->diskInserted && st.trackParams.motorOn && !st.closingWait &&
        (s_dualBufferStatus.bufferOwnerDrive != slot ||
         s_dualBufferStatus.bufferOwnerTrack != st.trackParams.currentTrack)) {
        st.trackParams.pendingDispatch = true;
    }
    processSonyDriveBackground(driveIdx, gpioInReg, sdTaskInterface, trackBufferGCR, metadata);

#if defined(BOARD_S3CAM)
    if (st.trackParams.motorOn || ((gpioInReg & (1U << WRQ)) == 0) ||
        st.trackParams.pendingDispatch || s_dualBufferStatus.stashCount > 0) {
        sdTaskInterface->activitySeq = sdTaskInterface->activitySeq + 1U;
    }
#endif

    if (st.trackParams.motorOn && ((esp_cpu_get_cycle_count() >> 25) & 1U)) {
        REG_WRITE(GPIO_OUT_W1TS_REG, 1U << LED);
    } else {
        REG_WRITE(GPIO_OUT_W1TC_REG, 1U << LED);
    }

    enableSonyOutputs();

    // Update TACH divider for this drive's track
    uint32_t currentTime = esp_cpu_get_cycle_count();
    uint32_t trk = (st.trackParams.currentTrack < 0) ? 0U : ((st.trackParams.currentTrack > 79) ? 79U : (uint32_t)st.trackParams.currentTrack);
    if (trk != st.tachTrack) {
        st.tachBaseDivider = tachDividerPerTrackMac[trk];
        st.tachFlutterDivider = tachDividerPerTrackMacFlutter[trk];
        st.tachTrack = trk;
        st.prevTachUpdateTime = currentTime - 240000U;
    }
    if ((uint32_t)(currentTime - st.prevTachUpdateTime) >= 240000U) {
        st.prevTachUpdateTime = currentTime;
        st.tachFreq = st.tachBaseDivider;
        if (s_dualFlutterTach) {
            uint32_t phaseTime = (currentTime / 240000U) % 640U;
            st.tachFreq = st.tachFreq - ((st.tachFreq - st.tachFlutterDivider) * phaseTime) / 640U;
        }
    }
    if (st.trackParams.motorOn && st.tachFreq != s_dualPrevTachFreq) {
        setFreqRaw(st.tachFreq, 8);
        s_dualPrevTachFreq = st.tachFreq;
    }

    // Handle write requests immediately while selected
    uint32_t enablePin = (driveIdx == 0) ? DR1 : DR0;
    if (((gpioInReg & (1U << WRQ)) == 0) && meta->diskInserted && !meta->readOnly) {
        if (SONY_IIGS_SENSE_MODE != 1) {
            REG_WRITE(GPIO_OUT_W1TS_REG, (1U << WRPROT));
        }
        receiveSector(trackBufferGCR, sdTaskInterface, &st.trackParams, &s_dualBufferStatus, meta, enablePin, true);
        return;
    }

    bool currLSTRB = (gpioInReg & (1U << PH3)) != 0;
    if (driveIdx != s_prevSelectedDrive) {
        st.prevLSTRB = currLSTRB;
        s_prevSelectedDrive = driveIdx;
    }
    if (!currLSTRB) {
        uint8_t regNum = ((gpioInReg & (1U << PH2)) ? 8 : 0) |
                         ((gpioInReg & (1U << PH1)) ? 4 : 0) |
                         ((gpioInReg & (1U << PH0)) ? 2 : 0) |
                         ((gpioInReg & (1U << HDS)) ? 1 : 0);
        if (regNum != 7 && s_dualTachAttached) {
            detachSonyTach();
        }
        switch (regNum) {
            case 0: // DIRTN
                writeSonySense(st.stepDirection);
                break;
            case 1: // /CSTIN
                writeSonySense(meta->diskInserted ? false : true);
#if HAS_BUS_DIAG
                logSonySense(driveIdx, regNum, meta->diskInserted ? false : true);
#endif
                break;
            case 2: // /STEP
                writeSonySense(st.stepComplete);
                break;
            case 3: // /WRPROT
                writeSonySense(!meta->readOnly);
#if HAS_BUS_DIAG
                logSonySense(driveIdx, regNum, !meta->readOnly);
#endif
                break;
            case 4: // /MOTORON
                writeSonySense(st.trackParams.motorOn ? false : true);
                break;
            case 5: // /TK0
                writeSonySense((st.trackParams.currentTrack == 0) ? false : true);
                break;
            case 6: // SWITCHED (1 = disk switched, 0 = not switched)
                // MAME's mac_floppy_device answers its disk change sense (CA1 CA0,
                // SEL low) with 1 until the host clears it with CLRSWITCHED. The inverted
                // level made GS/OS see "switched" right after clearing it (error $002E).
                writeSonySense(st.diskSwitched);
#if HAS_BUS_DIAG
                logSonySense(driveIdx, regNum, st.diskSwitched);
#endif
                break;
            case 7: // TACH
                if (st.trackParams.motorOn) {
                    attachSonyTach();
                } else {
                    detachSonyTach();
                    writeSonySense(false);
                }
                break;
            case 8: // RDDATA0
            case 9: // RDDATA1
                if (st.trackParams.motorOn && meta->diskInserted) {
                    if (s_dualBufferStatus.bufferOwnerDrive != slot ||
                        s_dualBufferStatus.bufferOwnerTrack != st.trackParams.currentTrack) {
                        st.trackParams.pendingDispatch = true;
                    }
                    if (st.trackParams.pendingDispatch) {
                        if (tryToStartSDFloppy(sdTaskInterface, &st.trackParams, &s_dualBufferStatus)) {
                            st.trackParams.pendingDispatch = false;
#if HAS_BUS_DIAG
                            busLogPushC1(BUS_EVT_SONY_LOAD, (uint8_t)driveIdx, 0, (uint32_t)st.trackParams.currentTrack, (uint32_t)sdTaskInterface->command);
#endif
                        } else {
                            writeRDA(true);
                            break;
                        }
                    }
                    if (SONY_IIGS_SENSE_MODE != 1) {
                        REG_WRITE(GPIO_OUT_W1TS_REG, (1U << WRPROT));
                    }
                    transmitTrack(trackBufferGCR, sdTaskInterface, &st.trackParams, &s_dualBufferStatus, meta, enablePin, true);
                    return;
                } else {
                    writeSonySense(false);
                }
                break;
            case 12: // SIDES (1 = two-sided 800K drive)
                writeSonySense(true);
                break;
            case 13: // /READY (0 = ready, 1 = not ready)
            {
                bool ready = sdTaskInterface->finished &&
                             !st.trackParams.pendingDispatch &&
                             !st.closingWait &&
                             meta->diskInserted &&
                             st.trackParams.motorOn &&
                             (s_dualBufferStatus.bufferOwnerDrive == slot) &&
                             (s_dualBufferStatus.bufferOwnerTrack == st.trackParams.currentTrack) &&
                             !sonyStashHasEntriesForDrive(slot);
                writeSonySense(!ready);
#if HAS_BUS_DIAG
                logSonySense(driveIdx, regNum, !ready);
#endif
                break;
            }
            case 14: // /DRVIN (0 = drive connected)
                writeSonySense(false);
                break;
            case 15: // REVISED (1 = 800K Apple 3.5 drive)
                writeSonySense(true);
                break;
            default:
                writeSonySense(false);
                break;
        }
    } else if (!st.prevLSTRB && currLSTRB) {
        uint8_t regNum = ((gpioInReg & (1U << PH1)) ? 4 : 0) |
                         ((gpioInReg & (1U << PH0)) ? 2 : 0) |
                         ((gpioInReg & (1U << HDS)) ? 1 : 0);
        bool regData = (gpioInReg & (1U << PH2)) != 0;
        switch (regNum) {
            case 0: // DIRTN
                st.stepDirection = regData ? OUT : IN;
                break;
            case 1: // CLRSWITCHED
                if (regData) {
                    st.diskSwitched = false;
#if HAS_BUS_DIAG
                    g_busLive.sonySwitched[driveIdx] = 0U;
                    busLogPushC1(BUS_EVT_SONY_REG, (uint8_t)driveIdx, 0, regNum, 1U);
#endif
                }
                break;
            case 2: // STEP
                if (!regData) {
                    if (st.stepDirection == IN) {
                        if (st.trackParams.currentTrack < 79) {
                            st.trackParams.currentTrack++;
                        }
                    } else {
                        if (st.trackParams.currentTrack > 0) {
                            st.trackParams.currentTrack--;
                        }
                    }
                    st.trackParams.trackChanged = true;
                    st.stepComplete = true;
#if HAS_BUS_DIAG
                    g_busLive.sonyTrack[driveIdx] = (uint8_t)st.trackParams.currentTrack;
                    busLogPushC1(BUS_EVT_SONY_STEP, (uint8_t)driveIdx, 0, (uint32_t)st.trackParams.currentTrack, st.stepDirection ? 1U : 0U);
#endif
                    if (meta->diskInserted && st.trackParams.motorOn && !st.closingWait) {
                        st.trackParams.pendingDispatch = true;
                        if (tryToStartSDFloppy(sdTaskInterface, &st.trackParams, &s_dualBufferStatus)) {
                            st.trackParams.pendingDispatch = false;
#if HAS_BUS_DIAG
                            busLogPushC1(BUS_EVT_SONY_LOAD, (uint8_t)driveIdx, 0, (uint32_t)st.trackParams.currentTrack, (uint32_t)sdTaskInterface->command);
#endif
                        }
                    }
                }
                break;
            case 4: // MOTORON
            {
                bool newMotor = !regData;
#if HAS_BUS_DIAG
                if (newMotor != st.trackParams.motorOn) {
                    busLogPushC1(BUS_EVT_SONY_REG, (uint8_t)driveIdx, 0, regNum, regData ? 1U : 0U);
                }
                g_busLive.sonyMotor[driveIdx] = newMotor ? 1U : 0U;
#endif
                st.trackParams.motorOn = newMotor;
                if (newMotor) {
                    if (meta->diskInserted && !st.closingWait &&
                        (s_dualBufferStatus.bufferOwnerDrive != slot ||
                         s_dualBufferStatus.bufferOwnerTrack != st.trackParams.currentTrack)) {
                        st.trackParams.pendingDispatch = true;
                        if (tryToStartSDFloppy(sdTaskInterface, &st.trackParams, &s_dualBufferStatus)) {
                            st.trackParams.pendingDispatch = false;
#if HAS_BUS_DIAG
                            busLogPushC1(BUS_EVT_SONY_LOAD, (uint8_t)driveIdx, 0, (uint32_t)st.trackParams.currentTrack, (uint32_t)sdTaskInterface->command);
#endif
                        }
                    }
                } else {
                    if (s_dualBufferStatus.bufferDirty && s_dualBufferStatus.bufferOwnerDrive == slot && !st.trackParams.pendingDispatch) {
                        st.trackParams.pendingDispatch = true;
                        if (tryToStartSDFloppy(sdTaskInterface, &st.trackParams, &s_dualBufferStatus)) {
                            st.trackParams.pendingDispatch = false;
                        }
                    }
                }
                break;
            }
            case 6: // EJECT
                if (regData && meta->diskInserted && !st.closingWait) {
                    st.trackParams.ejectRequested = EjectForce;
#if HAS_BUS_DIAG
                    busLogPushC1(BUS_EVT_SONY_REG, (uint8_t)driveIdx, 0, regNum, 1U);
#endif
                }
                break;
            default:
                break;
        }
    }
    st.prevLSTRB = currLSTRB;
}
#endif // ENABLE_SONY