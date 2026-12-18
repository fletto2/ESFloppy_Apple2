#include <Arduino.h>
#include "esp_ota_ops.h"
#include "esp_rom_crc.h"
#include "fwBoardMarker.h"
#include <SdFat.h>
#include "config.h"
#include "configFileSD.h"
#include "diskLib.h"
#if ENABLE_SONY
#include "fluxRW.h"
#endif
#include "fwVersion.h"
#include "GCRLib.h"
#include "GPIO.h"
#include "SDTask.h"
#if USE_SDMMC
#include "SdmmcCard.h"
#endif
#if HAS_WIFI
#include "WebServer.h"
#endif
#include "BusDiag.h" // stubs when HAS_BUS_DIAG is 0 (Mac/Lisa build)
#if !ENABLE_MAC_LISA
#include "MenuMailbox.h"
#if ENABLE_SONY
#include "LEDC.h"
#endif
#endif
#include "types.h"
#if ENABLE_OLED_UI
#include <U8g2lib.h>
#include <Wire.h>
#include "profont6.h"
#include "ui.h"
#include "uiHelpers.h"
#endif

// The SD card, OLED, and serial task that runs on the other core
// It handles reading/writing tracks to the SD card, updating the OLED, and handling serial comms
// This way, the main core can focus on the timing-sensitive protocol stuff without having to worry about all this overhead

#if USE_SDMMC
SdmmcCard sdmmcCard;
#else
SPIClass SD_SPI(HSPI); // These two lines make sure that we use hardware SPI at 20MHz for the SD card
#define SD_CONFIG SdSpiConfig(SD_CS, DEDICATED_SPI, SD_SCK_MHZ(20), &SD_SPI)
#endif

#if ENABLE_OLED_UI
// Create the OLED display object; we want a SH1106-based 128x64 I2C display
U8G2_SH1106_128X64_NONAME_F_HW_I2C OLED(U8G2_R0, U8X8_PIN_NONE);
#endif

// Make an instance of the RTCStaging struct and place it in RTC memory
// By putting it into RTC memory, it'll persist across soft resets, so we can use it to stage NVS writes that will then happen on the next boot
// We have to stage them like this because Preferences requires interrupts to be enabled on both cores in order to write to NVS, but we disable them on the other core almost immediately
RTC_NOINIT_ATTR RTCStaging rtcStaging;

SdFat32 SDCard; // The SD card object
#if USE_SDMMC
SdCardInterface* card; // A pointer to the card object so we can use it in other files
#else
SdCard* card; // A pointer to the card object so we can use it in other files
#endif
File32 disk[MAX_DRIVE_SLOTS]; // The disk images for the drives
FatFile rootDir; // The root directory of the SD card

#if USE_SDMMC
// Mounts the FAT volume: the first partition, or a card formatted with no partition table
static bool mountSdmmcVolume() {
    return SDCard.FatVolume::begin(&sdmmcCard) || SDCard.FatVolume::begin(&sdmmcCard, true, 0);
}
#endif

#if defined(BOARD_S3CAM) && USE_SDMMC
// SD card loss and recovery for the web server. Both run on the SD task only, while the drives are idle
bool sdCardPresent() {
    return sdmmcCard.isPresent();
}

// A reinserted card is back in its idle state, so set it up from scratch and drop the old FAT cache
bool sdCardRemount() {
    rootDir.close();
    if (!sdmmcCard.begin()) return false;
    if (!mountSdmmcVolume()) return false;
    return rootDir.open("/");
}
#endif

// Disk metadata and filenames shared with the web server and drive loops
extern DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS];
char driveFilenames[MAX_DRIVE_SLOTS][1024];

#if ENABLE_MAC_LISA
extern TrackParams* sonyUiTrackParams;
extern TrackParams* twiggyUiTrackParams[2];
#elif ENABLE_SONY
extern TrackParams* sonyDualUiTrackParams[2];
#endif
extern TrackParams* disk2UiTrackParams[4];

// A buffer to hold a decoded Disk II or /// track
static uint8_t disk2DecodedBuffer[4096];

// Bus log record for a Disk II track written back from the host.
// arg0 = track | sectors decoded << 8 | address fields seen << 16 | address
// fields good << 24. arg1 = sector mask | data fields found << 16 | flags << 24.
static void logDisk2TrackWrite(uint32_t drive, uint32_t track, uint32_t sectors, uint32_t flags) {
    uint32_t a0 = (track & 0xFFU) | ((sectors & 0xFFU) << 8);
    uint32_t a1 = (flags & 0xFFU) << 24;
    if (!(flags & D2T_NOT_RAW)) {
        a0 |= ((uint32_t)g_disk2DecodeStats.hdrFound << 16) | ((uint32_t)g_disk2DecodeStats.hdrOk << 24);
        a1 |= (uint32_t)g_disk2DecodeStats.sectorMask | ((uint32_t)g_disk2DecodeStats.dataFound << 16);
    }
    busLogPushC0(BUS_EVT_D2_TRKWR, (uint8_t)drive, 0, a0, a1);
}

// The raw SD card data buffer from diskLib that we'll reuse here for the  firmware update code to save RAM
#if defined(BOARD_S3CAM)
extern uint8_t* rawDataBuffer;
#if ENABLE_SONY
extern uint8_t* rawTagBuffer;
#endif
#else
extern uint8_t rawDataBuffer[23552];
#endif

// The self-sync pattern used on all of Apple's GCR-encoded disks; used here for the Disk II and ///
static const DRAM_ATTR uint8_t selfSync[5] = {0xFF, 0x3F, 0xCF, 0xF3, 0xFC}; 

#if ENABLE_OLED_UI
// Whether the buffer was dirty before the SD task executed its command; used by the UI to determine whether the last op was a read or write
bool bufferWasDirty[MAX_DRIVE_SLOTS] = {false};
#endif

static char debugString[MAX_DEBUG_STRING_LENGTH]; // A string buffer for sending debug messages to the SD card task for printing over serial

DiskConfig diskAssignments; // The disk image assignments for DCD and SmartPort hard disk modes, read from the config file on the SD card

ConfigSettings configSettings; // System settings loaded from NVS on boot

#if ENABLE_OLED_UI
bool newCommand = false; // We set this to true whenever we start executing a new command; it's cleared by the UI

u8x8_msg_cb originalU8g2Callback; // A pointer to the original u8g2 gpio_and_delay_cb callback that we save before we replace it
#endif

// An array of three WOZ image TMAPs, one for each Disk II or /// drive
uint8_t tmap[3][160];
// And an array of the number of bits in each track for each Disk II or /// drive
// And then we'll update it with the actual values for each track when we load an image
// A raw image will hard-code the values to DISK_II_TRACK_CELLS for all tracks, but a WOZ will have different values for each quarter-track
uint16_t disk2TrackBitCounts[3][160];

// The cellPointer from disk2Utils.cpp; we need to be able to rescale it when we change tracks in WOZ mode
extern uint32_t cellPointer;
// And the currentBitCount, also from disk2Utils.cpp for the same reason
extern uint32_t currentBitCount;
// The current bit cell timing in CPU cycles
extern uint32_t currentBitCellTime;

TrackParams* getTrackParams(uint32_t drive) {
#if ENABLE_MAC_LISA
    if (configSettings.emulMode == ModeTwiggy) {
        return twiggyUiTrackParams[drive];
    } else if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
        return sonyUiTrackParams;
    } else
#elif ENABLE_SONY
    if (configSettings.emulMode == ModeApple2gsUnified && drive >= SONY_SLOT_BASE && drive < (SONY_SLOT_BASE + SONY_MAX_DRIVES)) {
        return sonyDualUiTrackParams[drive - SONY_SLOT_BASE];
    } else
#endif
    {
        if (drive >= 3) drive = 2;
        return disk2UiTrackParams[drive];
    }
}

void loadBootTimeImages() {
    uint32_t chainLen = 0;
    uint32_t selDrive = 0;
    bool updateChain = false;
    bool updateSel = false;

    if (configSettings.emulMode == ModeDCD) {
        chainLen = 0;
        for (uint32_t drive = 0; drive < 4; drive++) {
            if (diskAssignments.dcdPathStatus[drive] == 0) {
#if defined(BOARD_S3CAM)
                OpenResult openResult = openImage(diskAssignments.dcdImagePaths[drive], &disk[drive], diskMetadataPointers[drive], diskAssignments.dcdWp[drive]);
#else
                OpenResult openResult = openImage(diskAssignments.dcdImagePaths[drive], &disk[drive], diskMetadataPointers[drive]);
#endif
                if (openResult == ResultSuccess) {
                    chainLen++;
                    strcpy(driveFilenames[drive], diskAssignments.dcdImagePaths[drive]);
                } else {
                    break;
                }
            } else {
                break;
            }
        }
        for (uint32_t drive = chainLen; drive < 4; drive++) {
            diskAssignments.dcdImagePaths[drive][0] = '\0';
            diskAssignments.dcdPathStatus[drive] = 1;
#if defined(BOARD_S3CAM)
            diskAssignments.dcdWp[drive] = false;
#endif
        }
        writeConfigFile(&diskAssignments);
        selDrive = (chainLen > 3) ? 3 : chainLen;
        updateChain = true;
        updateSel = true;
    }

    if (configSettings.emulMode == ModeSmartPortHD) {
        chainLen = 0;
        for (uint32_t drive = 0; drive < 4; drive++) {
            if (diskAssignments.spHdPathStatus[drive] == 0) {
#if defined(BOARD_S3CAM)
                OpenResult openResult = openImage(diskAssignments.spHdImagePaths[drive], &disk[drive], diskMetadataPointers[drive], diskAssignments.spHdWp[drive]);
#else
                OpenResult openResult = openImage(diskAssignments.spHdImagePaths[drive], &disk[drive], diskMetadataPointers[drive]);
#endif
                if (openResult == ResultSuccess) {
                    chainLen++;
                    strcpy(driveFilenames[drive], diskAssignments.spHdImagePaths[drive]);
                } else {
                    break;
                }
            } else {
                break;
            }
        }
        for (uint32_t drive = chainLen; drive < 4; drive++) {
            diskAssignments.spHdImagePaths[drive][0] = '\0';
            diskAssignments.spHdPathStatus[drive] = 1;
#if defined(BOARD_S3CAM)
            diskAssignments.spHdWp[drive] = false;
#endif
        }
        writeConfigFile(&diskAssignments);
        selDrive = (chainLen > 3) ? 3 : chainLen;
        updateChain = true;
        updateSel = true;
    }

    if (configSettings.emulMode == ModeSmartPortFD) {
        chainLen = 3;
        updateChain = true;
        for (uint32_t drive = 0; drive < 4; drive++) {
            if (diskAssignments.spFdPathStatus[drive] == 0) {
#if defined(BOARD_S3CAM)
                OpenResult openResult = openImage(diskAssignments.spFdImagePaths[drive], &disk[drive], diskMetadataPointers[drive], diskAssignments.spFdWp[drive]);
#else
                OpenResult openResult = openImage(diskAssignments.spFdImagePaths[drive], &disk[drive], diskMetadataPointers[drive]);
#endif
                if (openResult == ResultSuccess) {
                    strcpy(driveFilenames[drive], diskAssignments.spFdImagePaths[drive]);
                }
            }
        }
    }

    if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII) {
        for (uint32_t drive = 0; drive < (configSettings.emulMode == ModeSingleDiskII ? 1 : 2); drive++) {
            if (diskAssignments.disk2PathStatus[drive] == 0) {
#if defined(BOARD_S3CAM)
                OpenResult openResult = openImage(diskAssignments.disk2ImagePaths[drive], &disk[drive], diskMetadataPointers[drive], diskAssignments.disk2Wp[drive]);
#else
                OpenResult openResult = openImage(diskAssignments.disk2ImagePaths[drive], &disk[drive], diskMetadataPointers[drive]);
#endif
                if (openResult == ResultSuccess) {
                    strcpy(driveFilenames[drive], diskAssignments.disk2ImagePaths[drive]);
                }
            }
        }
        selDrive = 0;
        updateSel = true;
    }

    if (configSettings.emulMode == ModeIntDisk3) {
        if (diskAssignments.disk3PathStatus[0] == 0) {
#if defined(BOARD_S3CAM)
            OpenResult openResult = openImage(diskAssignments.disk3ImagePaths[0], &disk[0], diskMetadataPointers[0], diskAssignments.disk3Wp[0]);
#else
            OpenResult openResult = openImage(diskAssignments.disk3ImagePaths[0], &disk[0], diskMetadataPointers[0]);
#endif
            if (openResult == ResultSuccess) {
                strcpy(driveFilenames[0], diskAssignments.disk3ImagePaths[0]);
            }
        }
    }

    if (configSettings.emulMode == ModeExtDisk3) {
        for (uint32_t drive = 0; drive < 3; drive++) {
            if (diskAssignments.disk3PathStatus[drive + 1] == 0) {
#if defined(BOARD_S3CAM)
                OpenResult openResult = openImage(diskAssignments.disk3ImagePaths[drive + 1], &disk[drive], diskMetadataPointers[drive], diskAssignments.disk3Wp[drive + 1]);
#else
                OpenResult openResult = openImage(diskAssignments.disk3ImagePaths[drive + 1], &disk[drive], diskMetadataPointers[drive]);
#endif
                if (openResult == ResultSuccess) {
                    strcpy(driveFilenames[drive], diskAssignments.disk3ImagePaths[drive + 1]);
                }
            }
        }
        selDrive = 0;
        updateSel = true;
    }

#if defined(BOARD_S3CAM)
    if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
        if (diskAssignments.sonyPathStatus == 0) {
            OpenResult openResult = openImage(diskAssignments.sonyImagePath, &disk[1], diskMetadataPointers[1], diskAssignments.sonyWp);
            if (openResult == ResultSuccess) {
                strcpy(driveFilenames[1], diskAssignments.sonyImagePath);
            }
        }
    }
#if !ENABLE_MAC_LISA
    if (configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
        for (uint32_t drive = 0; drive < 2; drive++) {
            if (diskAssignments.disk2PathStatus[drive] == 0) {
                OpenResult openResult = openImage(diskAssignments.disk2ImagePaths[drive], &disk[drive], diskMetadataPointers[drive], diskAssignments.disk2Wp[drive]);
                if (openResult == ResultSuccess) {
                    strcpy(driveFilenames[drive], diskAssignments.disk2ImagePaths[drive]);
                }
            }
        }
        chainLen = 0;
        for (uint32_t spIdx = 0; spIdx < SP_MAX_UNITS; spIdx++) {
            uint32_t slot = SP_SLOT_BASE + spIdx;
            if (diskAssignments.spHdPathStatus[spIdx] == 0) {
                OpenResult openResult = openImage(diskAssignments.spHdImagePaths[spIdx], &disk[slot], diskMetadataPointers[slot], diskAssignments.spHdWp[spIdx]);
                if (openResult == ResultSuccess) {
                    chainLen++;
                    strcpy(driveFilenames[slot], diskAssignments.spHdImagePaths[spIdx]);
                } else {
                    break;
                }
            } else {
                break;
            }
        }
#if ENABLE_SONY
        if (configSettings.emulMode == ModeApple2gsUnified) {
            for (uint32_t sonyIdx = 0; sonyIdx < SONY_MAX_DRIVES; sonyIdx++) {
                uint32_t slot = SONY_SLOT_BASE + sonyIdx;
                if (diskAssignments.sony35PathStatus[sonyIdx] == 0) {
                    OpenResult openResult = openImage(diskAssignments.sony35ImagePaths[sonyIdx], &disk[slot], diskMetadataPointers[slot], diskAssignments.sony35Wp[sonyIdx]);
                    if (openResult == ResultSuccess) {
                        strcpy(driveFilenames[slot], diskAssignments.sony35ImagePaths[sonyIdx]);
                    }
                }
            }
        }
#endif
        selDrive = 0;
        updateChain = true;
        updateSel = true;
    }
#endif
#endif

#if ENABLE_OLED_UI
    uiSetBootDriveSelection(chainLen, selDrive, updateChain, updateSel);
#endif
}

#if ENABLE_OLED_UI
// This is a replacement callback for the u8g2 library's gpio_and_delay_cb that ignores the 300ms delay that OLED.begin() normally does when resetting the OLED
// For some reason, it does this delay regardless of whether or not the reset pin is enabled, and it lengthens our init time
// Which we need to be quick so that we can respond to drive enumeration in SP/DCD modes
uint8_t ignoreDelaysU8g2Callback(u8x8_t* u8x8, uint8_t msg, uint8_t argInt, void* argPtr) {
    if (msg == U8X8_MSG_DELAY_MILLI) {
        // If the caller wants us to delay, just return without doing anything
        return 1;
    } else if (originalU8g2Callback) {
        // Otherwise, call the default callback that we saved in originalU8g2Callback to handle it as normal
        return originalU8g2Callback(u8x8, msg, argInt, argPtr);
    }
    return 1;
}
#endif

// This function tries to dispatch any pending SD card operations (if there are any) to the SD card task if it's finished with its previous operation
// Use this for floppy drives, not for DCD/SmartPort
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDFloppy(volatile SdTaskInterface* sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus) {
#if ENABLE_SONY
    // Only stashed sectors for the buffer's own drive and track block the dispatch: they must go
    // into the buffer before it is written back. Sectors stashed for another track of the owner
    // drive drain after the load, when that track owns the buffer; blocking on them deadlocked
    // while the motor kept running (the drain needs the switch, the switch needs this dispatch).
    bool ownerHasStash = (bufferStatus->stashCount != 0) &&
                         sonyStashHasEntriesForDriveTrack(bufferStatus->bufferOwnerDrive, bufferStatus->bufferOwnerTrack);
#else
    bool ownerHasStash = (bufferStatus->stashCount != 0);
#endif
    if (!trackParams->pendingDispatch || !sdTaskInterface->finished || ownerHasStash) {
        return false; // If there's nothing to dispatch, the SD card task isn't finished, or we haven't emptied the stash yet, then return false
    }
    if (!disk[trackParams->drive].isOpen() && !diskMetadataPointers[trackParams->drive]->virtualMenu) {
        // If the disk image for the drive we're accessing isn't open, then we can't dispatch anything to the SD card task
        // So just return true to make the caller think that everything's okay
        // This should be okay because the Twiggy controller shouldn't ever interact with an ejected disk anyway
        // And of course set our flags to indicate that there's nothing pending anymore
        __sync_synchronize();
        sdTaskInterface->start = false;
        sdTaskInterface->finished = true;
        return true;
    }

    // Otherwise, start up the SD task with the pending operation
    // We need to set the command for the task to execute; if the track is dirty do a write, if it's not do a read
    // But downgrade a write to a read if the drive we're trying to write to is ejected
    if ((bufferStatus->bufferDirty && !disk[bufferStatus->bufferOwnerDrive].isOpen() && !diskMetadataPointers[bufferStatus->bufferOwnerDrive]->virtualMenu) || !(bufferStatus->bufferDirty)) {
        sdTaskInterface->command = READ_TRACK;
    } else {
        sdTaskInterface->command = WRITE_READ_TRACK;
    }
    sdTaskInterface->writeTrack = bufferStatus->bufferOwnerTrack; // The track that we need to write back to the disk image
    sdTaskInterface->readTrack = trackParams->currentTrack; // Whatever track we ended up on and need to read
    sdTaskInterface->writeDrive = bufferStatus->bufferOwnerDrive; // We want to write writeTrack to the drive that currently owns the track buffer
    bufferStatus->bufferOwnerDrive = trackParams->drive; // Update the buffer owner drive and track to the ones we're currently working with
    bufferStatus->bufferOwnerTrack = trackParams->currentTrack;
    bufferStatus->bufferDirty = false; // Mark that the buffer is no longer dirty if it was before
    sdTaskInterface->readDrive = trackParams->drive; // And read readTrack from the drive that we're currently working with
    sdTaskInterface->finished = false; // We're obviously not finished anymore since we're dispatching a new operation
    __sync_synchronize(); // Call synchronize to make sure that everything above here is done before we move on
    sdTaskInterface->start = true; // Start the SD task
    return true; // And return true to indicate that we dispatched a new operation
}

// This is an alternate tryToStartSD for Disk II and /// emulation, which deals with some additional complexity of how we handle the track buffer
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDDisk2(volatile SdTaskInterface* sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, uint8_t* liveBuffer, uint8_t* stagingBuffer) {
    // If there's nothing pending, an existing SD op is in progress, or a Disk II load is already pending, then there's nothing to do here, so return false
    if (!trackParams->pendingDispatch || !sdTaskInterface->finished || bufferStatus->loadPending) {
        return false;
    }

    // Otherwise, we can actually get to work dispatching an SD card op
    // First, just check if there's a disk in the drive at all; if not, then just go ahead and call tryToStartSDFloppy without touching our buffers
    // This ensures that we don't accidentally discard a drive's pending writes if we switch to an empty drive while the buffer is dirty
    if (!disk[trackParams->drive].isOpen() && !diskMetadataPointers[trackParams->drive]->virtualMenu) {
        return tryToStartSDFloppy(sdTaskInterface, trackParams, bufferStatus);
    }

    // Also be sure that the disk has been marked as inserted before we proceed; if it hasn't, then the disk's metadata may not have been filled in yet
    if (!diskMetadataPointers[trackParams->drive]->diskInserted) {
        return false; // If the disk isn't inserted, then we can't do anything, so just return false; we'll try again later
    }

    // We know that we have control over the stagingBuffer at this point, given that the SD task isn't running and we don't have a load pending
    // So go ahead and copy the liveBuffer into the stagingBuffer if it's dirty so that we can prep to write it out to the image
    if (bufferStatus->bufferDirty) {
        memcpy(stagingBuffer, liveBuffer, DISK_II_MAX_TRACK_SIZE);
        // Also save the length that the live buffer previously was into disk2TrackBitCounts
        // This way, if we write a NIB track back to the card and re-read it, we have the proper track length; it can change thanks to the expand/compress stuff
        diskMetadataPointers[bufferStatus->bufferOwnerDrive]->disk2TrackBitCounts[bufferStatus->bufferOwnerTrack] = currentBitCount;
    }

    // After that, simulate what a real drive would do while it's seeking like this; fill the liveBuffer with garbage (self-sync) instead of valid data
    for (uint32_t i = 0; i + 5 <= DISK_II_MAX_TRACK_SIZE; i += 5) {
        memcpy(&liveBuffer[i], selfSync, 5);
    }
    // And now actually try to dispatch the SD card op using the normal tryToStartSDFloppy function
    // We already know that we've met all of its conditions for dispatching an op based on the checks we did above, so it'll return true
    tryToStartSDFloppy(sdTaskInterface, trackParams, bufferStatus);
    // Next, we need to rescale the cellPointer from disk2Utils.cpp to the new track length since the length may have changed if this is a WOZ image
    // We don't want to just zero the cellPointer or let it continue from where it is because that won't account for the proper rotation of the disk
    // And certain copy-protection schemes will break if we don't do this
    // These lines will do nothing if the image isn't a WOZ or NIB, since the bit count is constant for every image type except those
    uint32_t newBitCount = diskMetadataPointers[bufferStatus->bufferOwnerDrive]->disk2TrackBitCounts[bufferStatus->bufferOwnerTrack];
    // Rescale the cellPointer to the new track length; only do this if the currentBitCount is nonzero to avoid division by zero
    cellPointer = (currentBitCount != 0) ? (cellPointer * newBitCount) / currentBitCount : 0;
    currentBitCount = newBitCount; // Update the currentBitCount to the new value
    // Next we need to do something interesting; for WOZ images, we have to rescale the track data to a 200ms rotation time
    // At 300RPM (the speed of a real Disk II), a full rotation takes 200ms, so we need to make sure that our full track comes out in that time, regardless of its length
    // This is important because certain copy-protection schemes rely on the timing of the data coming off the disk to be consistent
    // And it actually means that we ignore the wozOptimalBitTiming field in the WOZ metadata since that can cause the track to be longer or shorter than 200ms
    if (diskMetadataPointers[bufferStatus->bufferOwnerDrive]->imageType == WOZ) {
        // If the image is a WOZ, then do the rescale
        currentBitCellTime = (48000000 + newBitCount / 2) / newBitCount;
    } else {
        // If it's not, then the bit cell time is just 960; meaning a 4us bit cell
        currentBitCellTime = 960;
    }
    bufferStatus->loadPending = true; // And mark that we have a load pending
    return true; // And return true
}

// And this function is the same as the two above, but for the block-based DCD/SmartPort modes
__attribute__((optimize("Ofast"))) IRAM_ATTR bool tryToStartSDBlock(volatile SdTaskInterface* sdTaskInterface, uint32_t driveNum, uint32_t blockNum, bool write) {
    // This is significantly simpler than the floppy version because we don't have to worry about a shared buffer that may belong to a different drive
    // The DCD/SmartPort interfaces make sure that the current drive is done with its operation before starting a new one
    // So really all we need to do here is copy the parameters into the SD task interface and start it up if it's not already running
    if (!sdTaskInterface->finished) {
        return false; // If the SD card task isn't finished with its previous operation, then we can't start a new one
    }
    sdTaskInterface->command = (write) ? WRITE_BLOCK : READ_BLOCK; // Set the command to either read or write a block depending on the write parameter
    sdTaskInterface->writeDrive = driveNum; // Set the drive and block numbers for the operation
    sdTaskInterface->readDrive = driveNum;
    sdTaskInterface->writeTrack = blockNum;
    sdTaskInterface->readTrack = blockNum;
    sdTaskInterface->finished = false; // Mark that the SD card task is no longer finished since we're starting a new operation
    __sync_synchronize(); // Call synchronize to make sure that everything above here is done before we move on
    sdTaskInterface->start = true; // Start the SD card task
    return true; // And return true to indicate that we dispatched a new operation
}

volatile char debugRingBuf[4][MAX_DEBUG_STRING_LENGTH]; // The ring buffer that holds debug messages to be printed over serial
volatile uint32_t debugHead = 0; // Head and tail pointers for the ring buffer
volatile uint32_t debugTail = 0;

// This function is used to send debug messages (character strings) from the main core to the SD card task core
// They're stored in a ring buffer and printed over serial whenever the SD core gets a chance
IRAM_ATTR void debugPrint(const char* inString, uint32_t length) {
    if (length >= MAX_DEBUG_STRING_LENGTH) {
        return; // If the string is too long, then we can't print it
    }
    uint32_t nextSlot = (debugHead + 1) & 3; // Find the next open slot in the ring buffer that we can write this string to
    if (nextSlot == debugTail) {
        return; // If the ring buffer is full, then just give up; debug messages aren't THAT important
    }
    // Copy inline in IRAM to avoid calling Flash-resident strncpy
    for (uint32_t i = 0; i < length; i++) {
        debugRingBuf[debugHead][i] = inString[i];
    }
    debugRingBuf[debugHead][length] = '\0'; // Null-terminate the string too
    __sync_synchronize(); // Make sure that all the writes to the ring buffer are done before we update the head pointer
    // And now update the head pointer to indicate that there's a new message in the buffer
    debugHead = nextSlot;
}

// Checks if the firmware version string given in newVersion is newer than the string in currentVersion
// Returns true if newVersion is newer than currentVersion, false otherwise
// This is capable of comparing version strings with up to 3 decimal points (like 1.2.3 for instance)
// If you omit a decimal point, it assmumes the missing parts are 0 (so 1 is the same as 1.0.0)
bool isNewerVersion(const char* newVersion, const char* currentVersion) {
    uint32_t currentDigits[3] = {0, 0, 0}; // Arrays to hold the three parts of the version string for both versions
    uint32_t newDigits[3] = {0, 0, 0};
    // Split both version strings into their three parts. Not with sscanf, which takes 9 KB of flash
    auto split = [](const char* text, uint32_t* digits) {
        for (int i = 0; i < 3 && *text >= '0' && *text <= '9'; i++) {
            char* end = nullptr;
            digits[i] = strtoul(text, &end, 10);
            if (*end != '.') return;
            text = end + 1;
        }
    };
    split(currentVersion, currentDigits);
    split(newVersion, newDigits);
    // Now iterate through the three parts of the version strings and compare them, starting with the most significant part
    for (uint32_t i = 0; i < 3; i++) {
        if (newDigits[i] != currentDigits[i]) {
            // Check if the new version's digit is different from the current version's, and if so, return
            // Return true if the new digit is greater and false if it's less
            return newDigits[i] > currentDigits[i];
        }
    }
    // If we get here, then the two versions were the same, so return false since newVersion isn't newer
    return false;
}

#if defined(BOARD_S3CAM)
extern "C" bool verifyRollbackLater() {
    return true;
}

static char s_otaRunningLabel[16] = "unknown";
static uint32_t s_otaNextSlotSize = 0;
static char s_otaLastStatus[64] = "";

const char* getOtaRunningLabel() {
    return s_otaRunningLabel;
}

uint32_t getOtaNextSlotSize() {
    return s_otaNextSlotSize;
}

const char* getOtaLastStatus() {
    return s_otaLastStatus;
}

static void recordOtaOutcome(uint8_t result, const char* detail) {
    rtcStaging.otaStatusMagic = RTC_OTA_STATUS_MAGIC;
    rtcStaging.otaResult = result;
    strlcpy(rtcStaging.otaDetail, detail ? detail : "", sizeof(rtcStaging.otaDetail));
    snprintf(s_otaLastStatus, sizeof(s_otaLastStatus), "%s: %s",
             (result == 1) ? "OK" : "ERR", rtcStaging.otaDetail);
    Serial.printf("OTA %s: %s\n", (result == 1) ? "OK" : "ERR", rtcStaging.otaDetail);
}

static void maybeRollbackIfPending(const char* reason) {
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (!running) {
        return;
    }
    esp_ota_img_states_t otaState = ESP_OTA_IMG_UNDEFINED;
    if (esp_ota_get_state_partition(running, &otaState) == ESP_OK &&
        otaState == ESP_OTA_IMG_PENDING_VERIFY) {
        Serial.printf("OTA rollback triggered: %s\n", reason ? reason : "boot check failed");
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
}
#endif

// SD card update file names, most specific first. The S3 CAM looks for its own name first, so
// one card can carry update files for both boards; the board marker check refuses the other
// board's file either way.
#if defined(BOARD_S3CAM)
static const char* const kFwUpdatePaths[] = {"/esfloppy_s3cam_fw.bin", "/esfloppy_fw.bin"};
#else
static const char* const kFwUpdatePaths[] = {"/esfloppy_fw.bin"};
#endif
static const char* s_fwUpdatePath = "/esfloppy_fw.bin"; // the file attemptFirmwareUpdate() works on

static bool removeCardFile(const char* path) {
#if HAS_WIFI
    return webServerRemoveFile(path); // Safe against a power loss
#else
    return SDCard.remove(path);
#endif
}

static bool moveCardFile(const char* from, const char* to) {
#if HAS_WIFI
    return webServerMoveFile(from, to);
#else
    return SDCard.rename(from, to);
#endif
}

static void quarantineBadFwFile() {
    // <name>.bin -> <name>.bad
    char badPath[40];
    snprintf(badPath, sizeof(badPath), "%s", s_fwUpdatePath);
    size_t n = strlen(badPath);
    if (n > 4) {
        snprintf(badPath + n - 4, sizeof(badPath) - (n - 4), ".bad");
    }
    if (SDCard.exists(badPath)) {
        removeCardFile(badPath);
    }
    if (!moveCardFile(s_fwUpdatePath, badPath)) {
        removeCardFile(s_fwUpdatePath);
    }
}

#if !ENABLE_OLED_UI
static void drawFwUpdateError(const char* errorMessage) {
    Serial.printf("FW update error: %s\n", errorMessage ? errorMessage : "");
#if defined(BOARD_S3CAM)
    for (int i = 0; i < 5; i++) {
        rgbLedWrite(RGB_LED_PIN, 48, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
        rgbLedWrite(RGB_LED_PIN, 0, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
#else
    vTaskDelay(pdMS_TO_TICKS(2000));
#endif
}

static void drawFwUpdateProgress(uint32_t bytesDone, uint32_t bytesTotal, const char* newVersion) {
    (void)bytesDone;
    (void)bytesTotal;
    (void)newVersion;
}

static void drawFwUpdateSuccess(const char* newVersion) {
    Serial.printf("FW update complete: %s, rebooting...\n", newVersion ? newVersion : "");
#if defined(BOARD_S3CAM)
    rgbLedWrite(RGB_LED_PIN, 0, 40, 0);
    vTaskDelay(pdMS_TO_TICKS(200));
#else
    vTaskDelay(pdMS_TO_TICKS(200));
#endif
}
#endif

// This function checks to see if a firmware update file is present on the SD card and if so, upgrades/downgrades the firmware
void attemptFirmwareUpdate() {
#if !HAS_OLED_BUTTONS
    bool forceUpdate = (rtcStaging.forceFwUpdate == RTC_FORCE_FW_MAGIC) && (esp_reset_reason() == ESP_RST_SW);
    rtcStaging.forceFwUpdate = 0;
#endif
    // First up, try to open the firmware update file on the SD card
    File32 updateFile;
    bool fwFileFound = false;
    for (size_t i = 0; i < sizeof(kFwUpdatePaths) / sizeof(kFwUpdatePaths[0]); i++) {
        if (updateFile.open(kFwUpdatePaths[i], O_RDONLY)) {
            s_fwUpdatePath = kFwUpdatePaths[i];
            fwFileFound = true;
            break;
        }
    }
    if (!fwFileFound) {
        // If we can't open the file, then it probably doesn't exist and there's no update to do, so just return
        return;
    }

    // If we succeeded in opening it, then we need to take a look at its header to make sure that it's valid
    FirmwareUpdateHeader header;
    if (updateFile.read(&header, sizeof(FirmwareUpdateHeader)) != sizeof(FirmwareUpdateHeader)) {
        // If we couldn't read the header, then the file is probably corrupted, so close and quarantine it
        updateFile.close();
        quarantineBadFwFile();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "Truncated FW header");
#endif
        return;
    }

    header.versionString[7] = '\0'; // Make sure the version string is null-terminated

    // But if we did read the header, then we need to make sure that it's an actual header and not just garbage data
    if (strncmp(header.magicString, "ESFloppy", 8) != 0) {
        // Start by making sure that the magic string is in fact "ESFloppy" and return if not
        updateFile.close();
        quarantineBadFwFile();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "Invalid FW magic");
#endif
        return;
    }

    // Now we know it's a real firmware file; check its version string to see if it's less than or equal to the current firmware version
    // If so, then there's no need to update, so just return
    // Add an extra check too so that the user can override the version requirement if they hold PREV and NEXT at the same time
    // If they do, this, we ignore the version check and allow them to "upgrade" to an older (or the same) FW version if they want to
#if !HAS_OLED_BUTTONS
    if (!isNewerVersion(header.versionString, FIRMWARE_VERSION) && !forceUpdate) {
#else
    if (!isNewerVersion(header.versionString, FIRMWARE_VERSION) && !((digitalRead(PREV) == LOW) && (digitalRead(NEXT) == LOW))) {
#endif
        // If so, then there's no need to update, so return once again
#if defined(BOARD_S3CAM)
        Serial.printf("Skipping FW update (%s <= %s)\n", header.versionString, FIRMWARE_VERSION);
#endif
        updateFile.close();
        return;
    }

    if (header.firmwareSize == 0 ||
        (uint64_t)updateFile.fileSize() < (uint64_t)sizeof(FirmwareUpdateHeader) + (uint64_t)header.firmwareSize) {
        updateFile.close();
        quarantineBadFwFile();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "Bad/truncated FW file size");
#endif
        drawFwUpdateError("Bad FW file size!");
        return;
    }

    // If we get here, then we actually have an update to do, so see if we have a place to store it
    // In its default partition scheme, the ESP32 should have two OTA partitions that we can use to store firmware
    // We're using one of them for the current firmware, so find the other one and use it for the new one
    const esp_partition_t* updatePartition = esp_ota_get_next_update_partition(NULL);
    if ((updatePartition == NULL) || (header.firmwareSize > updatePartition->size)) {
        // If we couldn't find a partition to write to (the ESP is programmed with the wrong scheme) or the firmware is too big for the partition, then print an error
        updateFile.close();
        if (updatePartition != NULL) {
            quarantineBadFwFile();
        }
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "No space for new FW");
#endif
        drawFwUpdateError("No space for new FW!");
        return;
    }

    // Allocate the 4 KB staging buffer before touching flash
#if defined(BOARD_S3CAM)
    // esp_ota_write() reads from the source buffer with flash cache disabled; keep it in internal DRAM, not PSRAM.
    uint8_t* fwOtaBuf = (uint8_t*)heap_caps_malloc(4096, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
    if (!fwOtaBuf) {
        fwOtaBuf = (uint8_t*)heap_caps_malloc(4096, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!fwOtaBuf) {
        updateFile.close();
        recordOtaOutcome(2, "No internal DRAM for OTA");
        drawFwUpdateError("No RAM for OTA!");
        return;
    }
    uint8_t* fwBuffer = fwOtaBuf;
#else
    uint8_t* fwBuffer = rawDataBuffer; // We're low on RAM, so reuse the rawDataBuffer from diskLib as a temp buffer for reading the firmware from the file
#endif

    // Verify image header byte, full payload CRC32 and board marker before erasing the OTA partition
    uint32_t verifyCRC = 0;
    uint32_t bytesChecked = 0;
    FwMarkerScan markerScan;
    fwMarkerScanInit(&markerScan);
    while (bytesChecked < header.firmwareSize) {
        uint32_t bytesToRead = min((uint32_t)4096, header.firmwareSize - bytesChecked);
        uint32_t bytesRead = updateFile.read(fwBuffer, bytesToRead);
        if (bytesRead != bytesToRead) {
            updateFile.close();
#if defined(BOARD_S3CAM)
            free(fwOtaBuf);
            recordOtaOutcome(2, "Can't read FW file");
#endif
            quarantineBadFwFile();
            drawFwUpdateError("Can't read FW file!");
            return;
        }
        if (bytesChecked == 0 && fwBuffer[0] != 0xE9) {
            updateFile.close();
#if defined(BOARD_S3CAM)
            free(fwOtaBuf);
            recordOtaOutcome(2, "Bad FW image");
#endif
            quarantineBadFwFile();
            drawFwUpdateError("Bad FW image!");
            return;
        }
        verifyCRC = esp_rom_crc32_le(verifyCRC, fwBuffer, bytesRead);
        fwMarkerScanFeed(&markerScan, fwBuffer, bytesRead);
        bytesChecked += bytesRead;
#if defined(BOARD_S3CAM)
        if ((bytesChecked & 0xFFFF) == 0) {
            vTaskDelay(1);
        }
#endif
    }
    if (verifyCRC != header.firmwareCRC) {
        updateFile.close();
#if defined(BOARD_S3CAM)
        free(fwOtaBuf);
        recordOtaOutcome(2, "FW CRC mismatch");
#endif
        quarantineBadFwFile();
        drawFwUpdateError("FW CRC mismatch!");
        return;
    }
    int markerResult = fwMarkerScanResult(&markerScan);
    if (markerResult != 0) {
        // Firmware built for the other board, or older than the marker (2.1.9): not flashed,
        // even when forced
        updateFile.close();
#if defined(BOARD_S3CAM)
        free(fwOtaBuf);
        recordOtaOutcome(2, fwMarkerScanError(markerResult));
#endif
        Serial.printf("FW update refused: %s (%s)\n", fwMarkerScanError(markerResult), s_fwUpdatePath);
        if (s_fwUpdatePath == kFwUpdatePaths[0]) {
            // A file under this board's own name is meant for it, so it is bad. Rename it,
            // or it is read and checked again at every boot
            quarantineBadFwFile();
            drawFwUpdateError(markerResult == 2 ? "FW for other board!" : "FW: no board marker!");
        }
        // The S3 CAM also reads the stock name, which may hold a file for a stock ESFloppy on
        // a shared card: keep it, and skip the error wait, which would hold up the drives
        return;
    }

    if (!updateFile.seekSet(sizeof(FirmwareUpdateHeader))) {
        updateFile.close();
#if defined(BOARD_S3CAM)
        free(fwOtaBuf);
        recordOtaOutcome(2, "Can't read FW file");
#endif
        quarantineBadFwFile();
        drawFwUpdateError("Can't read FW file!");
        return;
    }

    // CRC matches, so erase and write the target OTA partition
    esp_ota_handle_t updateHandle;
    if (esp_ota_begin(updatePartition, header.firmwareSize, &updateHandle) != ESP_OK) {
        // If we failed to start the update, then print another error and return
        updateFile.close();
#if defined(BOARD_S3CAM)
        free(fwOtaBuf);
        recordOtaOutcome(2, "Can't start OTA update");
#endif
        drawFwUpdateError("Can't start update!");
        return;
    }

#if defined(BOARD_S3CAM)
    Serial.printf("OTA flashing %s -> %s (%lu bytes) to %s...\n",
                  FIRMWARE_VERSION, header.versionString,
                  (unsigned long)header.firmwareSize, updatePartition->label);
#endif
    uint32_t runningCRC = 0; // A running CRC that we compute as we write the firmware data to the partition
    uint32_t bytesWritten = 0; // How many bytes we've written so far
    while (bytesWritten < header.firmwareSize) {
        // Keep going until we've written the entire firmware file to the partition
        // Read data in chunks of 4KB (or less if we're at the end of the file and there's less than that left)
        uint32_t bytesToRead = min((uint32_t)4096, header.firmwareSize - bytesWritten);
        uint32_t bytesRead = updateFile.read(fwBuffer, bytesToRead);
        if (bytesRead != bytesToRead) {
            // If we didn't read the expected number of bytes, then something is wrong with the file, so abort, print an error, and return
            esp_ota_abort(updateHandle);
            updateFile.close();
#if defined(BOARD_S3CAM)
            free(fwOtaBuf);
            recordOtaOutcome(2, "Can't read FW file");
#endif
            quarantineBadFwFile();
            drawFwUpdateError("Can't read FW file!");
            return;
        }
        
        // Now try and write the data to the update partition
        if (esp_ota_write(updateHandle, fwBuffer, bytesRead) != ESP_OK) {
            // If we failed to write the data, then abort, print an error, and return just like before
            esp_ota_abort(updateHandle);
            updateFile.close();
#if defined(BOARD_S3CAM)
            free(fwOtaBuf);
            recordOtaOutcome(2, "Failed to write FW");
#endif
            drawFwUpdateError("Failed to write FW!");
            return;
        }

        // Now update our running CRC with the data we just wrote
        runningCRC = esp_rom_crc32_le(runningCRC, fwBuffer, bytesRead);
        // Update the bytesWritten counter
        bytesWritten += bytesRead;
#if defined(BOARD_S3CAM)
        if ((bytesWritten & 0xFFFF) == 0) {
            vTaskDelay(1);
        }
#endif
        // And update the progress bar on the OLED
        drawFwUpdateProgress(bytesWritten, header.firmwareSize, header.versionString);
    }
#if defined(BOARD_S3CAM)
    free(fwOtaBuf);
#endif

    // Once we're out of that loop, re-check the CRC of the written stream against the header
    if (runningCRC != header.firmwareCRC) {
        // If not, then abort with an error
        esp_ota_abort(updateHandle);
        updateFile.close();
        quarantineBadFwFile();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "FW CRC mismatch");
#endif
        drawFwUpdateError("FW CRC mismatch!");
        return;
    }

    // If the CRC matches, then finalize the update
    if (esp_ota_end(updateHandle) != ESP_OK) {
        // If we failed to finalize the update, then abort with an error
        updateFile.close();
        quarantineBadFwFile();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "Bad FW image");
#endif
        drawFwUpdateError("Bad FW image!");
        return;
    }

#if defined(BOARD_S3CAM)
    // Remove the update file before the switch. If it stayed, and the new image rolled back
    // (no WiFi IP in time), this image would flash it again at every boot
    updateFile.close();
    if (!removeCardFile(s_fwUpdatePath)) {
        // Not switched, so nothing changes. Rename the file if that works, so the
        // next boot does not read it and write the OTA slot all over again
        quarantineBadFwFile();
        recordOtaOutcome(2, "Can't remove FW file");
        drawFwUpdateError("Can't remove FW file!");
        return;
    }
#endif

    // And the very last thing: if all of that succeeded, then we need to switch the boot partition to the new firmware's partition
    // The beauty of this method is that if anything fails up to this point, the ESP will just keep booting from the old partition and nothing breaks
    // We only switch to the new partition here at the very end
    if (esp_ota_set_boot_partition(updatePartition) != ESP_OK) {
        // Abort with yet another error if this failed too
        updateFile.close();
#if defined(BOARD_S3CAM)
        recordOtaOutcome(2, "Boot switch failed");
#endif
        drawFwUpdateError("Boot switch failed!");
        return;
    }

    // If all of that succeeded, then we actually succeeded with the firmware update, so close the file and display a success message
    updateFile.close();
#if defined(BOARD_S3CAM)
    char detail[48];
    snprintf(detail, sizeof(detail), "%s -> %s (%s)",
             FIRMWARE_VERSION, header.versionString, updatePartition->label);
    recordOtaOutcome(1, detail);
#endif
    drawFwUpdateSuccess(header.versionString);
    // The success message blocks until the user presses SEL, so when we get here, they'll have acknowledged the update and we can reboot into the new firmware
#if defined(BOARD_S3CAM)
    safeReboot();
#else
    ESP.restart();
#endif
}

#if defined(BOARD_S3CAM)
#if ENABLE_OLED_UI
volatile bool oledFrameDirty = false;
#endif
static SdTaskParams* s_sdTaskParams = nullptr;
static volatile bool s_rebootRequested = false;
static uint32_t s_rebootNotBeforeMs = 0;

static void processSdTaskCommand(SdTaskParams* sdTaskParams);

#if ENABLE_OLED_UI
static uint8_t dummyU8x8ByteCb(u8x8_t* u8x8, uint8_t msg, uint8_t arg_int, void* arg_ptr) {
    (void)u8x8;
    (void)arg_int;
    (void)arg_ptr;
    if (msg == U8X8_MSG_BYTE_END_TRANSFER) {
        oledFrameDirty = true;
    }
    return 1;
}
#endif

void requestSafeReboot(uint32_t delayMs) {
    s_rebootNotBeforeMs = millis() + delayMs;
    __sync_synchronize();
    s_rebootRequested = true;
}

void pumpSdTaskCommand(SdTaskParams* sdTaskParams) {
    if (sdTaskParams && sdTaskParams->sdTaskInterface->start) {
        processSdTaskCommand(sdTaskParams);
    }
}

static bool isFloppySlotInMode(uint32_t m, int slot) {
    if (m == ModeTwiggy) return slot >= 0 && slot < 2;
    if (m == ModeSonyLisa || m == ModeSonyMac) return slot == 1;
    if (m == ModeSingleDiskII || m == ModeIntDisk3) return slot == 0;
    if (m == ModeDualDiskII || m == ModeApple2Unified) return slot >= 0 && slot < 2;
    if (m == ModeExtDisk3) return slot >= 0 && slot < 3;
    if (m == ModeApple2gsUnified) return (slot >= 0 && slot < 2) || (slot >= SONY_SLOT_BASE && slot < MAX_DRIVE_SLOTS);
    return false;
}

#if defined(BOARD_S3CAM) && !ENABLE_MAC_LISA && ENABLE_SONY
static bool s_rebootClosing = false; // safeReboot() is closing the drives

// The board closes the 3.5" images itself before a reboot and after the SD card was
// lost. Nobody ejected those disks, so their saved slots stay.
static bool closeKeepsAssignments() {
#if HAS_WIFI
    return s_rebootClosing || webServerSdLost();
#else
    return s_rebootClosing;
#endif
}
#endif

void safeReboot() {
#if defined(BOARD_S3CAM) && !ENABLE_MAC_LISA && ENABLE_SONY
    s_rebootClosing = true;
#endif
    if (s_sdTaskParams && s_sdTaskParams->sdTaskInterface->initDone) {
        uint32_t m = configSettings.emulMode;
        bool isFloppyTrackMode = (m == ModeSonyLisa || m == ModeSonyMac || m == ModeTwiggy ||
            m == ModeSingleDiskII || m == ModeDualDiskII || m == ModeIntDisk3 || m == ModeExtDisk3 ||
            m == ModeApple2Unified || m == ModeApple2gsUnified);
        if (isFloppyTrackMode) {
            for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
                if (isFloppySlotInMode(m, i) && diskMetadataPointers[i]->diskInserted) {
                    getTrackParams(i)->ejectRequested = EjectForce;
                }
            }
            bool flushed = false;
            uint32_t startMs = millis();
            while ((millis() - startMs) < 2000) {
                if (s_sdTaskParams->sdTaskInterface->start) {
                    processSdTaskCommand(s_sdTaskParams);
                }
                bool anyInserted = false;
                bool anyEjectPending = false;
                for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
                    if (!isFloppySlotInMode(m, i)) continue;
                    if (diskMetadataPointers[i]->diskInserted) {
                        anyInserted = true;
                    }
                    if (getTrackParams(i)->ejectRequested != EjectNone) {
                        anyEjectPending = true;
                    }
                }
                if (!anyInserted && !anyEjectPending && !s_sdTaskParams->sdTaskInterface->start && s_sdTaskParams->sdTaskInterface->finished) {
                    flushed = true;
                    break;
                }
                vTaskDelay(1);
            }
#if HAS_WIFI
            if (!flushed) {
                webLog("safeReboot: flush timeout, restarting anyway");
            }
#else
            if (!flushed) {
                Serial.println("safeReboot: flush timeout, restarting anyway");
            }
#endif
        } else {
            if (s_sdTaskParams->sdTaskInterface->start) {
                processSdTaskCommand(s_sdTaskParams);
            }
        }
    }
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
        if (disk[i].isOpen()) {
            disk[i].sync();
        }
    }
#if HAS_BUS_DIAG
    busLogDrain();
    busLogFlushToSd(true);
#endif
#if HAS_WIFI
    webServerCloseUpload();
#endif
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP.restart();
}

static void handleSerialConsole() {
    static char cmdBuf[64];
    static size_t cmdLen = 0;
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c == '\r' || c == '\n') {
            if (cmdLen > 0) {
                cmdBuf[cmdLen] = '\0';
                if (strcmp(cmdBuf, "status") == 0) {
                    Serial.printf("FW=%s Mode=%u FreeHeap=%u\n",
                        FIRMWARE_VERSION,
                        (unsigned)configSettings.emulMode,
                        (unsigned)ESP.getFreeHeap());
                    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
                        char nameBuf[64] = "(empty)";
                        if (diskMetadataPointers[i]->diskInserted && disk[i].isOpen()) {
                            disk[i].getName(nameBuf, sizeof(nameBuf));
                        }
                        Serial.printf("  D%d: %s\n", i, nameBuf);
                    }
#if ENABLE_OLED_UI
                } else if (strcmp(cmdBuf, "buttons p") == 0) {
                    triggerVirtualButton(0, 60);
                } else if (strcmp(cmdBuf, "buttons s") == 0) {
                    triggerVirtualButton(1, 60);
                } else if (strcmp(cmdBuf, "buttons n") == 0) {
                    triggerVirtualButton(2, 60);
                } else if (strcmp(cmdBuf, "buttons hold-s") == 0) {
                    triggerVirtualButton(1, 650);
#endif
                } else if (strcmp(cmdBuf, "reboot") == 0) {
                    safeReboot();
                } else {
#if ENABLE_OLED_UI
                    Serial.println("Commands: status | buttons <p|s|n|hold-s> | reboot");
#else
                    Serial.println("Commands: status | reboot");
#endif
                }
                cmdLen = 0;
            }
        } else if (cmdLen + 1 < sizeof(cmdBuf)) {
            cmdBuf[cmdLen++] = (char)c;
        }
    }
}
#endif

// S3 CAM only: the button pins and EjectFlush exist on that board alone
#if defined(BOARD_S3CAM) && !ENABLE_MAC_LISA && ENABLE_OLED_UI
static void logButtonEvent(const char* msg) {
#if HAS_WIFI
    webLog("%s", msg);
#else
    Serial.println(msg);
#endif
}

// Writes back every floppy slot's dirty track before a button swaps or re-arms the slots.
// Returns true only when every flush finished (ejectRequested back to EjectNone, SD task idle)
// within its 1.5 s. On a timeout the caller must not change any slot: the flush is still
// queued on Core 1, and the swap would send its data into the wrong image.
static bool flushDisk2BeforeSwitch(SdTaskParams* params) {
    if (!params) return false;
    bool allDone = true;
    for (int d = 0; d < MAX_DRIVE_SLOTS; d++) {
        if (!isFloppySlotInMode(configSettings.emulMode, d)) continue;
        if (diskMetadataPointers[d]->diskInserted && !diskMetadataPointers[d]->virtualMenu) {
            if (!sdTaskPostEject((uint32_t)d, EjectFlush, 1500)) {
                allDone = false;
                break;
            }
            uint32_t startMs = millis();
            bool done = false;
            while ((millis() - startMs) < 1500) {
                if (params->sdTaskInterface->start) {
                    processSdTaskCommand(params);
                }
                if (getTrackParams(d)->ejectRequested == EjectNone &&
                    !params->sdTaskInterface->start &&
                    params->sdTaskInterface->finished) {
                    done = true;
                    break;
                }
                vTaskDelay(1);
            }
            if (!done) {
                allDone = false;
                break;
            }
        }
    }
    if (!allDone) {
        logButtonEvent("Button: drive flush timed out, swap skipped");
    }
    return allDone;
}

static void pollHardwareButtons(SdTaskParams* params, uint32_t nowMs) {
    if (!params || !params->sdTaskInterface->initDone) return;
    if (configSettings.emulMode != ModeApple2Unified && configSettings.emulMode != ModeApple2gsUnified) return;

#ifdef MENU_BTN_PIN
    static bool s_menuInit = false;
    static bool s_menuWaitRelease = false;
    static bool s_menuDebRaw = true;
    static bool s_menuDebStable = true;
    static uint32_t s_menuDebMs = 0;
    static uint32_t s_menuDownMs = 0;
    static bool s_menuLongFired = false;

    bool menuHigh = (digitalRead(MENU_BTN_PIN) != LOW);
    if (!s_menuInit) {
        s_menuInit = true;
        s_menuWaitRelease = menuIsHoldButtonActive() || !menuHigh;
        s_menuDebRaw = menuHigh;
        s_menuDebStable = menuHigh;
        s_menuDebMs = nowMs;
    }
    if (menuHigh != s_menuDebRaw) {
        s_menuDebRaw = menuHigh;
        s_menuDebMs = nowMs;
    }
    if ((nowMs - s_menuDebMs) >= 30) {
        if (menuHigh != s_menuDebStable) {
            s_menuDebStable = menuHigh;
            if (s_menuWaitRelease) {
                if (menuHigh) {
                    s_menuWaitRelease = false;
                }
            } else if (!menuHigh) {
                s_menuDownMs = nowMs;
                s_menuLongFired = false;
            } else {
                if (!s_menuLongFired) {
                    if (flushDisk2BeforeSwitch(params) && menuCycleOrSwapDisks()) {
                        logButtonEvent("GPIO 21 short press: disk swap/cycle");
                    }
                }
            }
        } else if (!s_menuWaitRelease && !s_menuDebStable && !s_menuLongFired &&
                   (nowMs - s_menuDownMs) >= 1500) {
            s_menuLongFired = true;
            if (flushDisk2BeforeSwitch(params) && menuReArmVirtualDisks()) {
                logButtonEvent("GPIO 21 long press: Boot Menu re-armed");
            } else {
                logButtonEvent("GPIO 21 long press: drive busy, Boot Menu not re-armed");
            }
        }
    }
#endif

#ifdef BOOT_BTN_PIN
    static bool s_bootSeenHigh = false;
    static bool s_bootDebRaw = true;
    static bool s_bootDebStable = true;
    static uint32_t s_bootDebMs = 0;

    bool bootHigh = (digitalRead(BOOT_BTN_PIN) != LOW);
    if (!s_bootSeenHigh) {
        if (bootHigh) {
            s_bootSeenHigh = true;
            s_bootDebRaw = true;
            s_bootDebStable = true;
            s_bootDebMs = nowMs;
        }
    } else {
        if (bootHigh != s_bootDebRaw) {
            s_bootDebRaw = bootHigh;
            s_bootDebMs = nowMs;
        }
        if ((nowMs - s_bootDebMs) >= 30 && bootHigh != s_bootDebStable) {
            s_bootDebStable = bootHigh;
            if (bootHigh) {
                if (flushDisk2BeforeSwitch(params) && menuCycleOrSwapDisks()) {
                    logButtonEvent("GPIO 0 short press: disk swap/cycle");
                }
            }
        }
    }
#endif
}
#endif

#if defined(BOARD_S3CAM)
static void updateStatusRgbLed(uint32_t nowMs, uint32_t lastDriveActivityMs, bool hasSeenDriveActivity) {
    static int16_t lastR = -1, lastG = -1, lastB = -1;
    uint8_t r = 0, g = 0, b = 0;

    if (hasSeenDriveActivity && (nowMs - lastDriveActivityMs) < 250) {
        // Flash red while emulated drive is being accessed
        r = ((nowMs / 80) & 1) ? 48 : 8;
#if HAS_WIFI
    } else if (webServerIsStaConnected()) {
        // Slow blink green when WiFi STA is connected
        g = ((nowMs / 1000) & 1) ? 24 : 2;
#endif
    } else {
        // Blink dim blue while joining WiFi
        b = ((nowMs / 250) & 1) ? 16 : 0;
    }

    if (r != lastR || g != lastG || b != lastB) {
        lastR = r;
        lastG = g;
        lastB = b;
        rgbLedWrite(RGB_LED_PIN, r, g, b);
    }
}
#endif

// This is the actual task itself that runs on the other core
static void processSdTaskCommand(SdTaskParams* sdTaskParams);

// Core 0 hold of the Core 1 drive loops (see core1WaitSdFinished() in SDTask.h)
static SdTaskParams* s_holdParams = nullptr;
static volatile bool s_inSdCommand = false; // true while processSdTaskCommand() runs: its own op is in flight

bool sdTaskHoldCore1(uint32_t timeoutMs) {
    if (!s_holdParams) return true;
    volatile SdTaskInterface* sti = s_holdParams->sdTaskInterface;
    if (!sti->initDone) return true; // Core 1 is not in a drive loop yet
    sti->menuCommitAck = false;
    __sync_synchronize();
    sti->menuCommitHold = true;
    __sync_synchronize();
    uint32_t startMs = millis();
    while (!sti->menuCommitAck) {
        // Run an op Core 1 posted before it parked. Not from inside processSdTaskCommand(): that
        // op is the one in flight, and Core 1 acks from its wait spin.
        if (!s_inSdCommand && sti->start) {
            processSdTaskCommand(s_holdParams);
            continue;
        }
        if ((millis() - startMs) >= timeoutMs) {
            __sync_synchronize();
            sti->menuCommitHold = false;
            __sync_synchronize();
#if HAS_WIFI
            webLog("Core 1 hold: no ack in %lu ms, change skipped", (unsigned long)timeoutMs);
#else
            Serial.printf("Core 1 hold: no ack in %lu ms, change skipped\n", (unsigned long)timeoutMs);
#endif
            return false;
        }
        vTaskDelay(1);
    }
    __sync_synchronize();
    // Core 1 is parked and posts nothing more. An op it posted just before parking runs now,
    // against the image it was meant for.
    if (!s_inSdCommand && sti->start) {
        processSdTaskCommand(s_holdParams);
    }
    return true;
}

void sdTaskReleaseCore1() {
    if (!s_holdParams) return;
    __sync_synchronize();
    s_holdParams->sdTaskInterface->menuCommitHold = false;
    __sync_synchronize();
}

#if defined(BOARD_S3CAM)
// Posts a Core 0 eject or flush request only into an empty request slot.
// A plain store replaced a request Core 1 had not taken yet: an EjectInvalidate posted by a slot
// change (Core 1 then kept serving the old image's track buffer for the new image, and a host
// write flushed that stale track into the new image) or a 3.5" host eject Core 1 posted itself.
// Core 1 writes this field too, so the store is a compare-and-swap from EjectNone. Runs SD ops
// Core 1 posts while it waits. False when the slot stayed busy for timeoutMs (nothing posted).
static_assert(sizeof(EjectType) == sizeof(uint32_t), "ejectRequested must be one 32-bit word");
bool sdTaskPostEject(uint32_t drive, EjectType req, uint32_t timeoutMs) {
    volatile uint32_t* slot = (volatile uint32_t*)&getTrackParams(drive)->ejectRequested;
    uint32_t startMs = millis();
    while (true) {
        if (__sync_bool_compare_and_swap(slot, (uint32_t)EjectNone, (uint32_t)req)) {
            return true;
        }
        if ((millis() - startMs) >= timeoutMs) {
            return false;
        }
        if (s_holdParams && !s_inSdCommand && s_holdParams->sdTaskInterface->start) {
            processSdTaskCommand(s_holdParams);
        }
        vTaskDelay(1);
    }
}
#endif

void sdCardTask(void* params) {
    uint32_t tBoot = millis();
    SdTaskParams* sdTaskParams = (SdTaskParams*)params; // First, cast the params pointer from void to the correct type (SdTaskParams)
    s_holdParams = sdTaskParams;
#if defined(BOARD_S3CAM)
    s_sdTaskParams = sdTaskParams;
    rgbLedWrite(RGB_LED_PIN, 0, 0, 16); // Clear any latched power-on color while booting
    if (!rawDataBuffer) {
        rawDataBuffer = (uint8_t*)ps_malloc(23552);
        if (!rawDataBuffer) rawDataBuffer = (uint8_t*)malloc(23552);
    }
#if ENABLE_SONY
    if (!rawTagBuffer) {
        rawTagBuffer = (uint8_t*)ps_malloc(2048);
        if (!rawTagBuffer) rawTagBuffer = (uint8_t*)malloc(2048);
    }
#endif
#endif
    Serial.begin(115200); // Serial is handled from this task, so start it here
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0); // Make sure that serial doesn't block if nothing is reading from the other end
#endif
    Serial.println("Starting ESFloppy...");
#if !USE_SDMMC
    SD_SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS); // Start comms with the SD card using our hardware SPI instance
#endif
#if ENABLE_OLED_UI
#if HAS_OLED_BUTTONS
    // Now initialize the OLED
    Wire.begin(OLED_SDA, OLED_SCL); // Start the I2C bus for the OLED
    // And now, we would normally just call OLED.begin() to initialize it
    // But it takes 300ms longer than it should because of a delay in the library that waits for the OLED to reset, even if we don't have a reset pin
    // So we need to replace u8g2's gpio_and_delay_cb callback with our own that ignores the delay, call OLED.begin(), and then restore the original callback
    originalU8g2Callback = OLED.getU8x8()->gpio_and_delay_cb; // Save the original callback
    OLED.getU8x8()->gpio_and_delay_cb = ignoreDelaysU8g2Callback; // Replace it with our own
    OLED.begin(); // Init the OLED (which will now take about 35ms instead of 300ms)
    OLED.getU8x8()->gpio_and_delay_cb = originalU8g2Callback; // And then put the original one back
#else
    OLED.getU8x8()->byte_cb = dummyU8x8ByteCb;
    OLED.getU8x8()->gpio_and_delay_cb = ignoreDelaysU8g2Callback;
    OLED.begin();
#endif
    // Clear the display since there might be garbage on it after reset
    OLED.clearBuffer();
    // Set the default font and text settings for the OLED
    //OLED.setFont(u8g2_font_Untitled16PixelSansSerifBitmap_tr);
    OLED.setFont(u8g2_font_profont6_tr); // u8g2_font_profont11_tf
    OLED.setFontRefHeightExtendedText(); // Not sure what this one does; I copy-pasted it from one of the u8g2 examples
    OLED.setDrawColor(1);
    OLED.setFontPosTop(); // Same goes for this one
    OLED.setFontDirection(0);
#endif
    // And now move onto the SD card
#if USE_SDMMC
    bool sdOk = sdmmcCard.begin() && mountSdmmcVolume();
#else
    bool sdOk = SDCard.begin(SD_CONFIG);
#endif
    if (!sdOk) { // Initialize the SD card
        Serial.println("SD card initialization failed! Halting..."); // And print an error/go into an infinite loop on failure
#if defined(BOARD_S3CAM)
        maybeRollbackIfPending("SD init failed on pending OTA");
#endif
#if ENABLE_OLED_UI
        // Display an error message and the "bad SD card" icon on the OLED as well
        OLED.clearBuffer();
        OLED.drawStr(((OLED.getDisplayWidth() - OLED.getStrWidth("SD card init failed!")) / 2), 0, "SD card init failed!");
        OLED.drawStr(((OLED.getDisplayWidth() - OLED.getStrWidth("Is a card inserted?")) / 2), MENU_ITEM_HEIGHT * 1, "Is a card inserted?");
        drawSDErrorIcon(((128 - SD_ERROR_ICON_WIDTH) / 2), ((MENU_ITEM_HEIGHT * 2) + (OLED.getDisplayHeight() - (MENU_ITEM_HEIGHT * 2) - SD_ERROR_ICON_HEIGHT) / 2));
        OLED.sendBuffer();
#endif
        while(1) {
            // Make sure to call vTaskDelay instead of just a plain while(1) loop so that the watchdog doesn't reset the ESP32
#if defined(BOARD_S3CAM)
            rgbLedWrite(RGB_LED_PIN, ((millis() / 200) & 1) ? 48 : 0, 0, 0);
            handleSerialConsole();
#endif
            vTaskDelay(1);
        }
    }
#if USE_SDMMC
    card = &sdmmcCard;
#else
    card = SDCard.card(); // Now that the card is initialized, store a pointer to its object
#endif
    // Now try to open the SD card's root directory as an experiment to make sure that we can actually read from it
    if (!rootDir.open("/")) {
        // If we fail, then the SD card is bad or maybe has an unsupported filesystem, so print an error just like we did earlier and halt
        Serial.println("Failed to open SD card root directory! Halting...");
#if defined(BOARD_S3CAM)
        maybeRollbackIfPending("SD root open failed on pending OTA");
#endif
#if ENABLE_OLED_UI
        OLED.clearBuffer();
        OLED.drawStr(((OLED.getDisplayWidth() - OLED.getStrWidth("Can't open SD root!")) / 2), 0, "Can't open SD root!");
        OLED.drawStr(((OLED.getDisplayWidth() - OLED.getStrWidth("Make sure it's FAT32.")) / 2), MENU_ITEM_HEIGHT * 1, "Make sure it's FAT32.");
        drawSDErrorIcon(((128 - SD_ERROR_ICON_WIDTH) / 2), ((MENU_ITEM_HEIGHT * 2) + (OLED.getDisplayHeight() - (MENU_ITEM_HEIGHT * 2) - SD_ERROR_ICON_HEIGHT) / 2));
        OLED.sendBuffer();
#endif
        while(1) {
#if defined(BOARD_S3CAM)
            if ((millis() / 250) & 1) {
                rgbLedWrite(RGB_LED_PIN, 48, 0, 0);
            } else {
                rgbLedWrite(RGB_LED_PIN, 40, 20, 0);
            }
            handleSerialConsole();
#endif
            vTaskDelay(1);
        }
    }
    uint32_t tSd = millis();
#if HAS_WIFI
    // Finish a web upload that a power loss cut off while it was put in place, before anything
    // reads the card (the update file or a disk image may be the file it replaces) or the boot
    // menu holds one. Before initDone, and it only touches the SD card (no flash)
    webServerRecoverUpload();
#endif
    // Now that we know we can talk to the SD card, check for a firmware update file and if it's present, update the firmware
    attemptFirmwareUpdate();
    uint32_t tFw = millis();
#if defined(BOARD_S3CAM)
    const esp_partition_t* runningPart = esp_ota_get_running_partition();
    if (runningPart && runningPart->label[0]) {
        strlcpy(s_otaRunningLabel, runningPart->label, sizeof(s_otaRunningLabel));
    }
    const esp_partition_t* nextPart = esp_ota_get_next_update_partition(NULL);
    s_otaNextSlotSize = nextPart ? nextPart->size : 0;
#endif
    // If we end up here, then there was no firmware update to do (the ESP will reboot if there was one)
    // So now go ahead and deal with the config settings stored in NVS
    initConfig();
    // Start by checking the magic number in RTC memory to see if the config settings have been changed and need to be written out to NVS
    // We do that here during the next reboot instead of immediately when the settings are changed since writes to NVS require interrupts to be enabled on BOTH cores
    // Also check that the reset reason was a software reset as opposed to a crash or something, just to be safe
    if (rtcStaging.magicNumber == RTC_MAGIC_NUMBER && esp_reset_reason() == ESP_RST_SW) {
        // If the magic number is correct, then we need to write the config settings to NVS
        writeConfig(rtcStaging.settings);
    }
    rtcStaging.magicNumber = 0; // Clear the magic number in RTC memory so we only write the config settings to NVS once per change
    configSettings = readConfig(); // And now read in whatever the current settings are from NVS into our configSettings struct
    closeConfig();
#if !ENABLE_MAC_LISA && ENABLE_SONY
    // Only mode 11 (IIgs) uses the 3.5" drives, so mode 10 (IIc)
    // skips the LEDC and the decoded sector buffer. Done before initPins()
    // and before any image opens, as setup() did before.
    if (configSettings.emulMode == ModeApple2gsUnified) {
#if defined(BOARD_S3CAM)
        size_t sonyDecodedBytes = sizeof(DecodedSonyTwiggySector) * 2 * SONY_MAX_SECTORS;
        void* sonyDecodedRaw = ps_malloc(sonyDecodedBytes);
        if (!sonyDecodedRaw) {
            sonyDecodedRaw = malloc(sonyDecodedBytes);
        }
        if (sonyDecodedRaw) {
            memset(sonyDecodedRaw, 0, sonyDecodedBytes);
        } else {
            sdTaskParams->sdTaskInterface->sonyBufferAllocFailed = true;
            Serial.println("ERROR: Sony trackBufferDecoded allocation failed");
        }
        sdTaskParams->trackBufferDecoded = (DecodedSonyTwiggySector (*)[SONY_MAX_SECTORS])sonyDecodedRaw;
#endif
        initLEDC(RDA); // LEDC on the RDA pin for TACH pulses
        setDuty(128); // 50% duty cycle
        enableLEDCOutput(true); // Output on, not yet routed to the pin
    }
#endif
    uint32_t tNvs = millis();
#if ENABLE_OLED_UI
    // Set the OLED contrast to the saved brightness value we just read from NVS
    OLED.setContrast(configSettings.brightness);
#endif
    // And set the system type for all image metadata structs to the proper system type based on the NVS emulMode
    // Note that we don't do anything with driveType here; it gets auto-loaded from the disk image metadata whenever a disk is inserted
    // So the entire point of our emulMode setting is to prevent the UI from allowing the user to load a disk that doesn't match the desired type
#if ENABLE_MAC_LISA
    if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeTwiggy) {
        for (uint32_t i = 0; i < MAX_DRIVE_SLOTS; i++) {
            diskMetadataPointers[i]->systemType = SystemLisa;
        }
    } else if (configSettings.emulMode == ModeSonyMac || configSettings.emulMode == ModeDCD) {
        for (uint32_t i = 0; i < MAX_DRIVE_SLOTS; i++) {
            diskMetadataPointers[i]->systemType = SystemMac;
        }
    } else
#endif
    if (configSettings.emulMode == ModeSmartPortHD || configSettings.emulMode == ModeSmartPortFD 
            || configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII 
            || configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3
            || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
        for (uint32_t i = 0; i < MAX_DRIVE_SLOTS; i++) {
            diskMetadataPointers[i]->systemType = SystemAppleIIandIII;
        }
    }

    // Now that all of that stuff has been configured, let's initialize our GPIO pins
    // Since we reuse several of the same pins for different purposes depending on the emulation mode, we need to pass our emulMode into initPins
    initPins((EmulMode)configSettings.emulMode);

    readConfigFile(&diskAssignments); // Next, read the DCD/SmartPort disk image assignments from the config file (if there are any)
#if !ENABLE_MAC_LISA
    sdTaskParams->sdTaskInterface->pin9Ignore = !diskAssignments.pin9IsD2;
#endif
    for (uint32_t i = 0; i < MAX_DRIVE_SLOTS; i++) {
        sdTaskParams->diskMetadata[i]->driveIndex = i;
        uint32_t mapSlot = (i < 3) ? i : 2;
        sdTaskParams->diskMetadata[i]->wozTmap = tmap[mapSlot];
        sdTaskParams->diskMetadata[i]->disk2TrackBitCounts = disk2TrackBitCounts[mapSlot];
    }
    uint32_t tCfg = millis();

    // Now that we have the disk assignments, open the disk images that are assigned to the drives
    // If we're not in one of the modes that actually uses the diskAssignments, then this just won't do anything
    // Note that we need to do this now, BEFORE we show the welcome screen, so that we're able to respond to any rapid enumerations from the host
    // The Apple II in SmartPort mode and the Mac in DCD mode will enumerate drives very quickly after power-on, and we need to be able to respond well before the status screen shows up
    // If we miss the enumeration window, then too bad; the host won't ever see the drive
#if HAS_BUS_DIAG
    busDiagInit(configSettings.emulMode, (int)esp_reset_reason());
#endif
    uint32_t tBus = millis();
#if !ENABLE_MAC_LISA
    if (configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
        bool holdMenu = false;
#if ENABLE_OLED_UI && defined(MENU_BTN_PIN)
        holdMenu = (digitalRead(MENU_BTN_PIN) == LOW);
#endif
        menuArmVirtualDisks(holdMenu);
        if (!diskAssignments.bootMenu && !holdMenu) {
            // Boot menu off: serve the mounted images at once, as a menu
            // boot commit does, so the host boots its own first drive.
            menuCommitBootMounts();
        }
    } else {
        loadBootTimeImages();
    }
#else
    loadBootTimeImages();
#endif
    uint32_t tMenu = millis();

    // webServerStart() and OTA validation run before initDone = true because Core 1 calls noInterrupts()
    // right after initDone, and Flash writes in WiFi NVS init or otadata confirm need IPC while interrupts are on.
#if HAS_WIFI
    webServerStart(sdTaskParams);
    if (sdTaskParams->sdTaskInterface->sonyBufferAllocFailed) {
        webLog("ERROR: Sony 3.5\" trackBufferDecoded allocation failed; 3.5\" emulation disabled");
    }
    webLog("ESFloppy is ready!");
#else
    if (sdTaskParams->sdTaskInterface->sonyBufferAllocFailed) {
        Serial.println("ERROR: Sony 3.5\" trackBufferDecoded allocation failed; 3.5\" emulation disabled");
    }
    Serial.println("ESFloppy is ready!"); // We're pretty much ready to go at this point, so print a ready message
#endif
    uint32_t tWeb = millis();
#if defined(BOARD_S3CAM)
    if (s_otaLastStatus[0] == '\0' &&
        rtcStaging.otaStatusMagic == RTC_OTA_STATUS_MAGIC &&
        esp_reset_reason() == ESP_RST_SW) {
        rtcStaging.otaDetail[sizeof(rtcStaging.otaDetail) - 1] = '\0';
        snprintf(s_otaLastStatus, sizeof(s_otaLastStatus), "%s: %s",
                 (rtcStaging.otaResult == 1) ? "OK" : "ERR", rtcStaging.otaDetail);
    }
    rtcStaging.otaStatusMagic = 0;
#if HAS_WIFI
    if (s_otaLastStatus[0] != '\0') {
        webLog("Last OTA: %s", s_otaLastStatus);
    }
#endif
    if (runningPart) {
        esp_ota_img_states_t otaState = ESP_OTA_IMG_UNDEFINED;
        if (esp_ota_get_state_partition(runningPart, &otaState) == ESP_OK &&
            otaState == ESP_OTA_IMG_PENDING_VERIFY) {
#if HAS_WIFI
            // A new image is confirmed only once it is reachable again: with a WiFi config it
            // must get an IP within 30 s, or it rolls back to the previous image (which the user
            // can reach to try again). Still before initDone: the otadata write needs Core 1's
            // interrupts on. vTaskDelay keeps IDLE0 and the WiFi tasks running.
            if (!webServerIsRunning()) {
                maybeRollbackIfPending("HTTP server failed on pending OTA");
            } else if (!webServerWifiConfigured()) {
                esp_ota_mark_app_valid_cancel_rollback();
                webLog("OTA partition %s confirmed valid (no WiFi config)", s_otaRunningLabel);
            } else {
                uint32_t waitStartMs = millis();
                while (!webServerHasStaIp() && (millis() - waitStartMs) < 30000U) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                if (webServerHasStaIp()) {
                    esp_ota_mark_app_valid_cancel_rollback();
                    webLog("OTA partition %s confirmed valid (WiFi IP after %lu ms)", s_otaRunningLabel,
                           (unsigned long)(millis() - waitStartMs));
                } else {
                    recordOtaOutcome(2, "No WiFi IP in 30 s, rolled back");
                    maybeRollbackIfPending("no WiFi IP within 30 s on pending OTA");
                }
            }
#else
            esp_ota_mark_app_valid_cancel_rollback();
#endif
        }
    }
#if HAS_WIFI
    webLog("OTA slot: %s (next slot %lu bytes)", s_otaRunningLabel, (unsigned long)s_otaNextSlotSize);
#endif
#endif
    uint32_t tOta = millis();
    __sync_synchronize(); // And make sure that everything above here is truly done before we continue
    
    // Since the images are now loaded and emulation is ready to go even if the UI isn't up yet, we can tell the main core that we're ready to start emulating
    // From this moment onward, we should be able to respond to any enumerations that the host might try to send us
    // And hopefully we reach this point within no more than a couple hundred milliseconds after power-on...
    sdTaskParams->sdTaskInterface->initDone = true;
    uint32_t tInitDone = millis();

    uint32_t tScanStart = tInitDone;
#if !ENABLE_MAC_LISA
    if (configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
#if defined(BOARD_S3CAM)
        pumpSdTaskCommand(sdTaskParams);
#endif
        menuEnsureDirScanned();
#if defined(BOARD_S3CAM)
        pumpSdTaskCommand(sdTaskParams);
#endif
    }
#endif
    uint32_t tScanEnd = millis();
#if HAS_WIFI
    webLog("Boot ms: start=%lu sd=%lu fw=%lu nvs=%lu cfg=%lu bus=%lu menu=%lu web=%lu ota=%lu initDone=%lu scan=%lu",
           (unsigned long)tBoot,
           (unsigned long)(tSd - tBoot),
           (unsigned long)(tFw - tSd),
           (unsigned long)(tNvs - tFw),
           (unsigned long)(tCfg - tNvs),
           (unsigned long)(tBus - tCfg),
           (unsigned long)(tMenu - tBus),
           (unsigned long)(tWeb - tMenu),
           (unsigned long)(tOta - tWeb),
           (unsigned long)tInitDone,
           (unsigned long)(tScanEnd - tScanStart));
#else
    Serial.printf("Boot ms: start=%lu sd=%lu fw=%lu nvs=%lu cfg=%lu bus=%lu menu=%lu web=%lu ota=%lu initDone=%lu scan=%lu\n",
                  (unsigned long)tBoot,
                  (unsigned long)(tSd - tBoot),
                  (unsigned long)(tFw - tSd),
                  (unsigned long)(tNvs - tFw),
                  (unsigned long)(tCfg - tNvs),
                  (unsigned long)(tBus - tCfg),
                  (unsigned long)(tMenu - tBus),
                  (unsigned long)(tWeb - tMenu),
                  (unsigned long)(tOta - tWeb),
                  (unsigned long)tInitDone,
                  (unsigned long)(tScanEnd - tScanStart));
#endif

#if defined(BOARD_S3CAM)
    uint32_t lastSeenActivitySeq = sdTaskParams->sdTaskInterface->activitySeq;
    uint32_t lastDriveActivityMs = millis();
    bool hasSeenDriveActivity = false;
#endif

    // Initialization is done now, and we don't ever want this task to exit, so infinite-loop in here
    while (1) {
#if HAS_BUS_DIAG
        busDiagTickMs();
        busLogDrain();
#endif
        if (!sdTaskParams->sdTaskInterface->start) {
            // If we haven't been told to start processing a request, then just wait a little while and check again
            // While we're at it, might as well print out any debug messages that have been sent to us from the main core
            while ((debugTail != debugHead) && !sdTaskParams->sdTaskInterface->start) {
                Serial.print((const char*)debugRingBuf[debugTail]); // Print the next debug message in the ring buffer
#if HAS_WIFI
                webLogRaw((const char*)debugRingBuf[debugTail]);
#endif
                debugTail = (debugTail + 1) & 3; // And move the tail pointer to the next message in the ring buffer
            }
#if ENABLE_OLED_UI
            // Also call the uiUpdate function to update the OLED if necessary
            uiUpdate();
#endif
#if !ENABLE_MAC_LISA
            if (configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
                menuPollBootCommit(sdTaskParams->sdTaskInterface, getTrackParams(0));
            }
#endif
#if defined(BOARD_S3CAM)
            handleSerialConsole();
            uint32_t curSeq = sdTaskParams->sdTaskInterface->activitySeq;
            if (curSeq != lastSeenActivitySeq) {
                lastSeenActivitySeq = curSeq;
                lastDriveActivityMs = millis();
                hasSeenDriveActivity = true;
            }
            uint32_t nowMs = millis();
#if !ENABLE_MAC_LISA && ENABLE_OLED_UI
            pollHardwareButtons(sdTaskParams, nowMs);
#endif
            bool drivesIdle = (nowMs - lastDriveActivityMs) >= 500;
#if HAS_WIFI
            webServerPoll(drivesIdle);
#endif
            if (s_rebootRequested && drivesIdle && (int32_t)(nowMs - s_rebootNotBeforeMs) >= 0) {
                s_rebootRequested = false;
                safeReboot();
            }
            updateStatusRgbLed(nowMs, lastDriveActivityMs, hasSeenDriveActivity);
#endif
            vTaskDelay(1);
            continue;
        }
        processSdTaskCommand(sdTaskParams);
    }
}

static void processSdTaskCommand(SdTaskParams* sdTaskParams) {
        // Otherwise, we need to get to work processing the request
        // First, call __sync_synchronize to make sure that the compiler doesn't optimize/rearrange any of our accesses to the shared sdTaskInterface struct
        // Basically, it ensures that everything above __sync_synchronize is done before everything below it
        // If we put a corresponding call at the site where we set start = true, then we can be sure that optimization doesn't cause the two tasks to write the struct at the same time
        __sync_synchronize();
        bool prevInSdCommand = s_inSdCommand;
        s_inSdCommand = true;
#if HAS_BUS_DIAG
        uint32_t sdStartMs = millis();
        busDiagTickMs();
#endif
#if ENABLE_OLED_UI
        newCommand = true; // Don't forget to set our newCommand flag to true
#endif
#if HAS_WIFI
        // Stamp the drive the host is using for the Web UI marker
        {
            SdTaskCommand c = sdTaskParams->sdTaskInterface->command;
            if (c == WRITE_BLOCK || c == WRITE_READ_TRACK) {
                webNoteDriveAccess(sdTaskParams->sdTaskInterface->writeDrive);
            }
            if (c == READ_TRACK || c == WRITE_READ_TRACK || c == READ_BLOCK) {
                webNoteDriveAccess(sdTaskParams->sdTaskInterface->readDrive);
            }
        }
#endif
        // Things are pretty easy from here on; first check if we need to write a track, and if so, do it
        uint32_t m = configSettings.emulMode;
        auto isDisk2Slot = [&](uint32_t drv) -> bool {
            if (m == ModeSingleDiskII || m == ModeDualDiskII ||
                m == ModeIntDisk3 || m == ModeExtDisk3 || m == ModeApple2Unified) {
                return true;
            }
            if (m == ModeApple2gsUnified) {
                return drv < SP_SLOT_BASE;
            }
            return false;
        };
#if ENABLE_MAC_LISA
        uint8_t* disk2Staging = (uint8_t*)sdTaskParams->trackBufferDecoded;
        uint8_t* spBuf = (uint8_t*)sdTaskParams->trackBufferDecoded;
#else
        uint8_t* disk2Staging = sdTaskParams->disk2StagingBuffer;
        uint8_t* spBuf = sdTaskParams->spBlockBuffer;
#endif
#if !ENABLE_MAC_LISA
        if (menuIsBootCommitPending()) {
            // The first host read of a real boot track or block commits at once and is served
            // from the committed image. A 3.5" read counts only once the menu has fetched the
            // CMD_BOOT reply: the IIgs polls its 3.5" drives while the menu still runs.
            if ((sdTaskParams->sdTaskInterface->command == READ_TRACK &&
                 ((sdTaskParams->sdTaskInterface->readDrive == 0 && sdTaskParams->sdTaskInterface->readTrack < MENU_CMD_TRACK) ||
                  (sdTaskParams->sdTaskInterface->readDrive >= SONY_SLOT_BASE && menuIsBootReplyRead()))) ||
                (sdTaskParams->sdTaskInterface->command == READ_BLOCK &&
                 sdTaskParams->sdTaskInterface->readDrive == SP_SLOT_BASE &&
                 sdTaskParams->sdTaskInterface->readTrack == 0)) {
                menuCommitBootMounts();
            }
        }
#endif
        if (sdTaskParams->sdTaskInterface->command == WRITE_READ_TRACK) {
#if ENABLE_OLED_UI
            bufferWasDirty[sdTaskParams->sdTaskInterface->writeDrive] = true; // Mark that the buffer was dirty before we executed this command
#endif
            
            // Handle Disk II / /// vs Sony/Twiggy track writes per drive slot
            if (isDisk2Slot(sdTaskParams->sdTaskInterface->writeDrive)) {
                DiskImageMetadata* wrMeta = sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->writeDrive];
                uint32_t wrDrive = sdTaskParams->sdTaskInterface->writeDrive;
                uint32_t wrTrk = sdTaskParams->sdTaskInterface->writeTrack;
#if !ENABLE_MAC_LISA
                if (wrMeta->virtualMenu) {
                    memset(disk2DecodedBuffer, 0, sizeof(disk2DecodedBuffer));
                    uint32_t nSec = decodeDiskIITrackFromGCR(wrTrk, disk2Staging, disk2DecodedBuffer, wrMeta);
                    logDisk2TrackWrite(wrDrive, wrTrk, nSec, D2T_MENU);
                    if (wrTrk == MENU_CMD_TRACK) {
                        menuHandleDiskIIWriteTrack(disk2DecodedBuffer);
                    }
                } else
#endif
                {
                    ImageType imageType = wrMeta->imageType;
                    bool isRaw = (imageType == RAW_DO || imageType == RAW_PO || imageType == RAW_5and3);
                    if (isRaw) {
                        uint32_t nSec = decodeDiskIITrackFromGCR(sdTaskParams->sdTaskInterface->writeTrack, disk2Staging, disk2DecodedBuffer, wrMeta);
                        logDisk2TrackWrite(wrDrive, wrTrk, nSec, 0);
                    } else {
                        logDisk2TrackWrite(wrDrive, wrTrk, 0, D2T_NOT_RAW);
                    }
                    writeDiskIITrack(sdTaskParams->sdTaskInterface->writeTrack, &disk[sdTaskParams->sdTaskInterface->writeDrive], isRaw ? disk2DecodedBuffer : disk2Staging, wrMeta);
                }
#if ENABLE_SONY
            } else {
                if (sdTaskParams->trackBufferDecoded && sdTaskParams->trackBufferGCR && !sdTaskParams->sdTaskInterface->sonyBufferAllocFailed) {
                    decodeSonyTwiggyTrackFromGCR(sdTaskParams->sdTaskInterface->writeTrack, sdTaskParams->trackBufferGCR, sdTaskParams->trackBufferDecoded, sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->writeDrive]);
                    writeSonyTwiggyTrack(sdTaskParams->sdTaskInterface->writeTrack, &disk[sdTaskParams->sdTaskInterface->writeDrive], sdTaskParams->trackBufferDecoded, sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->writeDrive]);
                } else {
                    sdTaskParams->sdTaskInterface->resultCode = 2;
                }
#endif
            }
        }
        if (sdTaskParams->sdTaskInterface->command == READ_TRACK || sdTaskParams->sdTaskInterface->command == WRITE_READ_TRACK) {
            if (isDisk2Slot(sdTaskParams->sdTaskInterface->readDrive)) {
                DiskImageMetadata* rdMeta = sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive];
#if !ENABLE_MAC_LISA
                if (rdMeta->virtualMenu) {
                    if (!menuServeDiskIITrack((uint8_t)sdTaskParams->sdTaskInterface->readTrack, disk2DecodedBuffer)) {
                        for (uint32_t i = 0; i + 5 <= DISK_II_MAX_TRACK_SIZE; i += 5) {
                            memcpy(&disk2Staging[i], selfSync, 5);
                        }
                    } else {
                        encodeDiskIITrackToGCR((uint8_t)sdTaskParams->sdTaskInterface->readTrack, disk2DecodedBuffer, disk2Staging, rdMeta);
                        rdMeta->disk2TrackBitCounts[sdTaskParams->sdTaskInterface->readTrack] = DISK_II_TRACK_CELLS;
                    }
                } else
#endif
                {
                    ImageType imageType = rdMeta->imageType;
                    bool isRaw = (imageType == RAW_DO || imageType == RAW_PO || imageType == RAW_5and3);
                    if (!readDiskIITrack(sdTaskParams->sdTaskInterface->readTrack, &disk[sdTaskParams->sdTaskInterface->readDrive], isRaw ? disk2DecodedBuffer : disk2Staging, rdMeta)) {
                        for (uint32_t i = 0; i + 5 <= DISK_II_MAX_TRACK_SIZE; i += 5) {
                            memcpy(&disk2Staging[i], selfSync, 5);
                        }
                    } else if (isRaw) {
                        encodeDiskIITrackToGCR(sdTaskParams->sdTaskInterface->readTrack, disk2DecodedBuffer, disk2Staging, rdMeta);
                    }
                }
#if ENABLE_SONY
            } else {
                if (sdTaskParams->trackBufferDecoded && sdTaskParams->trackBufferGCR && !sdTaskParams->sdTaskInterface->sonyBufferAllocFailed) {
                    readSonyTwiggyTrack(sdTaskParams->sdTaskInterface->readTrack, &disk[sdTaskParams->sdTaskInterface->readDrive], sdTaskParams->trackBufferDecoded, sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive]);
                    encodeSonyTwiggyTrackToGCR(sdTaskParams->sdTaskInterface->readTrack, sdTaskParams->trackBufferDecoded, sdTaskParams->trackBufferGCR, sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive]);
                } else {
                    sdTaskParams->sdTaskInterface->resultCode = 2;
                }
#endif
            }
        }
        else if (sdTaskParams->sdTaskInterface->command == CLOSE_IMAGE) {
            bool closedWasVirtual = sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive]->virtualMenu;
            (void)closedWasVirtual;
            // If the command is to close the disk image for the currently-selected drive, then obey
            closeImage(&disk[sdTaskParams->sdTaskInterface->readDrive], sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive]);
            sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive]->virtualMenu = false;
            driveFilenames[sdTaskParams->sdTaskInterface->readDrive][0] = '\0';
            // If we're in SmartPort FD mode, then we also need to clear the disk assignment for that drive in the config file
            if (configSettings.emulMode == ModeSmartPortFD) {
                diskAssignments.spFdImagePaths[sdTaskParams->sdTaskInterface->readDrive][0] = '\0';
#if defined(BOARD_S3CAM)
                diskAssignments.spFdWp[sdTaskParams->sdTaskInterface->readDrive] = false;
#endif
                // And write the config back out to the SD card
                writeConfigFile(&diskAssignments);
            }
#if defined(BOARD_S3CAM) && !ENABLE_MAC_LISA
            // A host eject of a removable SmartPort unit in Modes 10 and 11 empties
            // the slot the same way, indexed by SmartPort unit, not raw slot. REM stays as set.
            else if ((configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) &&
                     sdTaskParams->sdTaskInterface->readDrive >= SP_SLOT_BASE &&
                     sdTaskParams->sdTaskInterface->readDrive < SP_SLOT_BASE + SP_MAX_UNITS &&
                     !menuIsTestAgentArmed()) {
                uint32_t spIdx = sdTaskParams->sdTaskInterface->readDrive - SP_SLOT_BASE;
                diskAssignments.spHdImagePaths[spIdx][0] = '\0';
                diskAssignments.spHdPathStatus[spIdx] = 1;
                diskAssignments.spHdWp[spIdx] = false;
                menuSyncSlotFromWeb((int)sdTaskParams->sdTaskInterface->readDrive, "", false);
                writeConfigFile(&diskAssignments);
            }
#if ENABLE_SONY
            // A 3.5" eject (IIgs host, web or UI) in Modes 10 and 11 empties the slot too, or the
            // disk came back on the next boot or menu commit. The config file is on the SD card.
            else if ((configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) &&
                     sdTaskParams->sdTaskInterface->readDrive >= SONY_SLOT_BASE &&
                     sdTaskParams->sdTaskInterface->readDrive < SONY_SLOT_BASE + SONY_MAX_DRIVES &&
                     !closedWasVirtual && !menuIsTestAgentArmed() && !closeKeepsAssignments()) {
                uint32_t sIdx = sdTaskParams->sdTaskInterface->readDrive - SONY_SLOT_BASE;
                diskAssignments.sony35ImagePaths[sIdx][0] = '\0';
                diskAssignments.sony35PathStatus[sIdx] = 1;
                diskAssignments.sony35Wp[sIdx] = false;
                menuSyncSlotFromWeb((int)sdTaskParams->sdTaskInterface->readDrive, "", false);
                writeConfigFile(&diskAssignments);
            }
#endif
#endif
        } else if (sdTaskParams->sdTaskInterface->command == READ_BLOCK) {
            // If the command is a block read for the DCD/SmartPort modes, then read the requested block into the block buffer
            DiskImageMetadata* rdMeta = sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->readDrive];
            if (rdMeta->diskInserted) {
#if !ENABLE_MAC_LISA
                if (rdMeta->virtualMenu) {
                    sdTaskParams->sdTaskInterface->resultCode = menuServeSmartPortBlock(sdTaskParams->sdTaskInterface->readTrack, spBuf) ? 0 : 1;
                } else
#endif
                if (readLBA(sdTaskParams->sdTaskInterface->readTrack, &disk[sdTaskParams->sdTaskInterface->readDrive], spBuf, rdMeta)) {
                    sdTaskParams->sdTaskInterface->resultCode = 0; // If the read succeeded, set the result code to 0 to indicate success
                } else {
                    // Otherwise, the block was out of range, so set the result code to 1 to indicate this
                    sdTaskParams->sdTaskInterface->resultCode = 1;
                }
            } else {
                // If the disk isn't inserted, then we can't read anything, so set the result code to 2 to indicate this
                sdTaskParams->sdTaskInterface->resultCode = 2;
            }
        } else if (sdTaskParams->sdTaskInterface->command == WRITE_BLOCK) {
            // And same deal with a block write with the same result codes as for the read
            DiskImageMetadata* wrMeta = sdTaskParams->diskMetadata[sdTaskParams->sdTaskInterface->writeDrive];
            if (wrMeta->diskInserted) {
#if !ENABLE_MAC_LISA
                if (wrMeta->virtualMenu) {
                    sdTaskParams->sdTaskInterface->resultCode = menuHandleSmartPortWriteBlock(sdTaskParams->sdTaskInterface->writeTrack, spBuf) ? 0 : 1;
                } else
#endif
                if (writeLBA(sdTaskParams->sdTaskInterface->writeTrack, &disk[sdTaskParams->sdTaskInterface->writeDrive], spBuf, wrMeta)) {
                    sdTaskParams->sdTaskInterface->resultCode = 0;
                } else {
                    sdTaskParams->sdTaskInterface->resultCode = 1;
                }
            } else {
                sdTaskParams->sdTaskInterface->resultCode = 2;
            }
        }
        // Now that we're done, synchronize again to make sure that everything above here is truly done before we say we're done
#if HAS_BUS_DIAG
        busDiagTickMs();
        busLogDrain();
        uint32_t sdDurMs = millis() - sdStartMs;
        if (sdDurMs >= 20U) {
            uint8_t slowDev = (sdTaskParams->sdTaskInterface->command == WRITE_READ_TRACK)
                ? (uint8_t)sdTaskParams->sdTaskInterface->writeDrive
                : (uint8_t)sdTaskParams->sdTaskInterface->readDrive;
            uint32_t slowAddr = (sdTaskParams->sdTaskInterface->command == WRITE_BLOCK)
                ? sdTaskParams->sdTaskInterface->writeTrack
                : sdTaskParams->sdTaskInterface->readTrack;
            uint16_t durCap = (sdDurMs > 65535U) ? (uint16_t)65535U : (uint16_t)sdDurMs;
            busLogPushC0(BUS_EVT_SD_SLOW, slowDev, durCap, slowAddr, (uint32_t)sdTaskParams->sdTaskInterface->command);
        }
#endif
        s_inSdCommand = prevInSdCommand;
        __sync_synchronize();
        // And finally, set finished high and start low to tell the main core that we're done
        sdTaskParams->sdTaskInterface->start = false;
        sdTaskParams->sdTaskInterface->finished = true;
}