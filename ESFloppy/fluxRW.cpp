#include "board.h"
#if ENABLE_SONY
#include <Arduino.h>
#include <esp_cpu.h>
#include "GCRLib.h"
#include "GPIO.h"
#include "SDTask.h"
#include "fluxRW.h"
#include "types.h"

// Routines for reading and writing flux data on Sony and Twiggy interfaces

#if ENABLE_MAC_LISA
#define SEEK_LEADIN_SECTORS 5 // How many sectors before sector 0 to reset the sector counter to when seeking to a new track on Twiggy

#define TWIGGY_SECTOR_LENGTH 780 // The length of a base Twiggy sector in GCR bytes; it's a bit shorter than a Sony one since there are fewer sync bytes

uint32_t targetTrackLength[2][47] = {
    { // Side 0 (upper/rear head); carriage position holds track 45 - T
         11715,  11715,  11715,  11715,  12496,  12496, // Carriage 0-5, track 45-40
         12496,  12496,  12496,  12496,  12496,  13276, // Carriage 6-11, track 39-34
         13276,  13276,  13276,  13276,  13276,  14057, // Carriage 12-17, track 33-28
         14057,  14057,  14057,  14057,  14057,  14837, // Carriage 18-23, track 27-22
         14837,  14837,  14837,  14837,  14837,  15617, // Carriage 24-29, track 21-16
         15617,  15617,  15617,  15617,  15617,  16397, // Carriage 30-35, track 15-10
         16397,  16397,  16397,  16397,  16397,  16397, // Carriage 36-41, track 9-4
         17177,  17177,  17177,  17177,                 // Carriage 42-45, track 3-0
         11781                                          // Carriage -1, the side of the timing track that gets 14/15 sectors
    },
    { // Side 1 (lower/front head); carriage position holds track T
         17177,  17177,  17177,  17177,  16397,  16397, // Carriage 0-5, track 45-40
         16397,  16397,  16397,  16397,  16397,  15617, // Carriage 6-11, track 39-34
         15617,  15617,  15617,  15617,  15617,  14837, // Carriage 12-17, track 33-28
         14837,  14837,  14837,  14837,  14837,  14057, // Carriage 18-23, track 27-22
         14057,  14057,  14057,  14057,  14057,  13276, // Carriage 24-29, track 21-16
         13276,  13276,  13276,  13276,  13276,  12496, // Carriage 30-35, track 15-10
         12496,  12496,  12496,  12496,  12496,  12496, // Carriage 36-41, track 9-4
         11715,  11715,  11715,  11715,                 // Carriage 42-45, track 3-0
         17266                                          // Carriage -1, the side of the timing track that gets 21 sectors
    }
};
#endif

// Stash entry for write sectors received while Core 0 owns the track buffer
struct SectorStashEntry {
    WriteState state;
    int32_t track;
    uint32_t drive;
    uint32_t gpio;
    uint8_t data[704];
};

static SectorStashEntry sectorStash[16];
static uint8_t stashOrder[16] = {0};
static uint8_t stashOrderCount = 0;

// File-static format context shared between direct writes and stash drains
static bool s_lastWriteWasHeader[2] = {false, false};
static uint32_t s_prevSideNum[2] = {0, 0};
static uint32_t s_prevFormat[2] = {0, 0};
static uint32_t s_prevSlot[2] = {0, 0};
static uint32_t s_firstSectorWritten[2] = {0, 0};
static uint32_t lostSectorCount = 0;

uint32_t sectorAccumulator[2] = {0, 0};

static inline __attribute__((always_inline__)) bool fluxPinHigh(uint32_t pin, uint32_t gpioInReg) {
    if (pin >= 32) {
        return (REG_READ(GPIO_IN1_REG) & (1U << (pin - 32))) != 0;
    }
    return (gpioInReg & (1U << pin)) != 0;
}

__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashHasEntriesForDrive(uint32_t drive) {
    for (uint8_t i = 0; i < stashOrderCount; i++) {
        if (sectorStash[stashOrder[i]].drive == drive) {
            return true;
        }
    }
    return false;
}

__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashHasEntriesForDriveTrack(uint32_t drive, int32_t track) {
    for (uint8_t i = 0; i < stashOrderCount; i++) {
        if (sectorStash[stashOrder[i]].drive == drive && sectorStash[stashOrder[i]].track == track) {
            return true;
        }
    }
    return false;
}

__attribute__((optimize("Ofast"))) IRAM_ATTR bool sonyStashPeekForDrive(uint32_t drive, int32_t* trackOut) {
    for (uint8_t i = 0; i < stashOrderCount; i++) {
        uint8_t idx = stashOrder[i];
        if (sectorStash[idx].drive == drive) {
            if (trackOut) {
                *trackOut = sectorStash[idx].track;
            }
            return true;
        }
    }
    return false;
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDropStashForDrive(uint32_t drive, BufferStatus* bufferStatus) {
    uint8_t keep = 0;
    for (uint8_t i = 0; i < stashOrderCount; i++) {
        uint8_t idx = stashOrder[i];
        if (sectorStash[idx].drive != drive) {
            stashOrder[keep++] = idx;
        }
    }
    stashOrderCount = keep;
    if (bufferStatus) {
        bufferStatus->stashCount = keep;
    }
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyResetStash() {
    stashOrderCount = 0;
    for (int i = 0; i < 2; i++) {
        s_lastWriteWasHeader[i] = false;
        s_prevSideNum[i] = 0;
        s_prevFormat[i] = 0;
        s_prevSlot[i] = 0;
        s_firstSectorWritten[i] = 0;
        sectorAccumulator[i] = 0;
    }
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void transmitTrack(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, DiskImageMetadata* metadata, uint32_t activeEnablePin, bool checkEn35) {
    static uint32_t prevBitTime = 0;
    static uint32_t prevTxDrive = 0xFFFFFFFF;
    static uint32_t currentSector = 0;
    static uint32_t inSectorIndex = 0;
    static uint32_t sectorsPerTrack[2] = {1, 1};
    static bool paddingSync = false;
    static bool trackBufferValid = false;

    if (prevTxDrive != trackParams->drive) {
        if (metadata->driveType == Drive400 || metadata->driveType == Drive800) {
            uint32_t trk = (trackParams->currentTrack < 0) ? 0 : ((trackParams->currentTrack > 79) ? 79 : (uint32_t)trackParams->currentTrack);
            sectorsPerTrack[0] = sectorsPerTrackSony[trk];
            sectorsPerTrack[1] = sectorsPerTrack[0];
        }
        if (currentSector >= sectorsPerTrack[trackParams->side]) {
            currentSector = 0;
            inSectorIndex = 0;
        }
        trackBufferValid = sdTaskInterface->finished && !trackParams->pendingDispatch && (bufferStatus->bufferOwnerDrive == trackParams->drive) && (bufferStatus->bufferOwnerTrack == trackParams->currentTrack);
        prevTxDrive = trackParams->drive;
    }

    uint32_t currentTime = esp_cpu_get_cycle_count();
    uint32_t timeAway = currentTime - prevBitTime;
    if (timeAway > 480 && trackParams->trackChanged == false) {
        writeRDA(true);
        inSectorIndex += timeAway / 480;
        if (inSectorIndex >= BITS_PER_SECTOR) {
#if ENABLE_MAC_LISA
            if (metadata->driveType == DriveTwiggy) {
                inSectorIndex += ((sizeof(trackBufferGCR[trackParams->side][0]) << 3) - (TWIGGY_SECTOR_LENGTH << 3));
            }
#endif
            currentSector = (currentSector + (inSectorIndex / BITS_PER_SECTOR)) % sectorsPerTrack[trackParams->side];
            inSectorIndex %= BITS_PER_SECTOR;
            trackBufferValid = sdTaskInterface->finished && !trackParams->pendingDispatch && (bufferStatus->bufferOwnerDrive == trackParams->drive) && (bufferStatus->bufferOwnerTrack == trackParams->currentTrack);
        }
        prevBitTime = currentTime;
    } else if (trackParams->trackChanged == true) {
        if (metadata->driveType == Drive400 || metadata->driveType == Drive800) {
            uint32_t trk = (trackParams->currentTrack < 0) ? 0 : ((trackParams->currentTrack > 79) ? 79 : (uint32_t)trackParams->currentTrack);
            sectorsPerTrack[0] = sectorsPerTrackSony[trk];
            sectorsPerTrack[1] = sectorsPerTrack[0];
        } else {
#if ENABLE_MAC_LISA
            if (trackParams->currentTrack >= 0 && trackParams->currentTrack <= 45) {
                sectorsPerTrack[0] = sectorsPerTrackTwiggy[45 - trackParams->currentTrack];
                sectorsPerTrack[1] = sectorsPerTrackTwiggy[trackParams->currentTrack];
            } else {
                sectorsPerTrack[0] = (sectorAccumulator[0] > 0) ? sectorAccumulator[0] : 1;
                sectorsPerTrack[1] = (sectorAccumulator[1] > 0) ? sectorAccumulator[1] : 1;
            }
#endif
        }
        InterleaveTable interleaveTable = getSonyTwiggyInterleaveTable(metadata, 0, true);
        uint32_t sector0Slot = 0;
        for (uint32_t i = 0; i < sectorsPerTrack[trackParams->side]; i++) {
            if (interleaveTable[sectorsPerTrack[trackParams->side]][i] == 0) {
                sector0Slot = i;
                break;
            }
        }
#if ENABLE_MAC_LISA
        uint32_t leadInAmount = (metadata->driveType == DriveTwiggy) ? SEEK_LEADIN_SECTORS : 0;
        inSectorIndex = (metadata->driveType == DriveTwiggy) ? ((sizeof(trackBufferGCR[trackParams->side][0]) << 3) - (TWIGGY_SECTOR_LENGTH << 3)) : 0;
#else
        uint32_t leadInAmount = 0;
        inSectorIndex = 0;
#endif
        currentSector = (sector0Slot + sectorsPerTrack[trackParams->side] - leadInAmount) % sectorsPerTrack[trackParams->side];
        paddingSync = false;

        trackBufferValid = sdTaskInterface->finished && !trackParams->pendingDispatch && (bufferStatus->bufferOwnerDrive == trackParams->drive) && (bufferStatus->bufferOwnerTrack == trackParams->currentTrack);

        prevBitTime = currentTime;
        trackParams->trackChanged = false;
    }

    while (1) {
        if (metadata->driveType == Drive400 || metadata->driveType == Drive800) {
            uint32_t gpioIn = REG_READ(GPIO_IN_REG);
            trackParams->side = (gpioIn & (1U << HDS)) ? 1 : 0;
            if (!(gpioIn & 1 << PH2 && !(gpioIn & 1 << PH1) && !(gpioIn & 1 << PH0)) ||
                (gpioIn & 1 << PH3) || !(gpioIn & 1 << WRQ) ||
                fluxPinHigh(activeEnablePin, gpioIn) ||
                (checkEn35 && (gpioIn & (1U << EN35)))) {
                return;
            }
        }

#if ENABLE_MAC_LISA
        if (metadata->driveType == DriveTwiggy && trackParams->currentTrack < 0) {
            sectorsPerTrack[0] = (sectorAccumulator[0] > 0) ? sectorAccumulator[0] : 1;
            sectorsPerTrack[1] = (sectorAccumulator[1] > 0) ? sectorAccumulator[1] : 1;
        }

        static uint32_t targetLength = 0;
        static uint32_t paddingLength = 0;
        if (metadata->driveType == DriveTwiggy && currentSector == 0 && (inSectorIndex == (sizeof(trackBufferGCR[0][0]) << 3) - (TWIGGY_SECTOR_LENGTH << 3)) && !paddingSync) {
            targetLength = targetTrackLength[trackParams->side][(trackParams->currentTrack < 0) ? 46 : trackParams->currentTrack];
            paddingLength = (targetLength > (sectorsPerTrack[trackParams->side] * TWIGGY_SECTOR_LENGTH)) ? ((targetLength - (sectorsPerTrack[trackParams->side] * TWIGGY_SECTOR_LENGTH)) << 3) : 0;
            if (paddingLength > 0) {
                paddingSync = true;
            }
        }
#endif
        static const DRAM_ATTR uint8_t syncPattern[5] = {0xFF, 0x3F, 0xCF, 0xF3, 0xFC};
        uint8_t currentByte;
        if (trackBufferValid && !paddingSync) {
            uint32_t slot = (currentSector < sectorsPerTrack[trackParams->side]) ? currentSector : 0;
            currentByte = ((uint8_t*)&trackBufferGCR[trackParams->side][slot])[inSectorIndex >> 3];
        } else {
            currentByte = syncPattern[(inSectorIndex >> 3) % 5];
#if ENABLE_MAC_LISA
            if (paddingSync) {
                paddingLength--;
                currentSector = 0;
                if (paddingLength == 0) {
                    paddingSync = false;
                    inSectorIndex = (sizeof(trackBufferGCR[0][0]) << 3) - (TWIGGY_SECTOR_LENGTH << 3);
                    currentSector = 0;
                    trackBufferValid = sdTaskInterface->finished && !trackParams->pendingDispatch && (bufferStatus->bufferOwnerDrive == trackParams->drive) && (bufferStatus->bufferOwnerTrack == trackParams->currentTrack);
                }
            }
#endif
        }
        bool bit = (currentByte >> (7 - (inSectorIndex & 0x07))) & 0x01;

        uint32_t writeReg = bit ? GPIO_OUT_W1TC_REG : GPIO_OUT_W1TS_REG;

        prevBitTime += 240;
        while ((int32_t)(esp_cpu_get_cycle_count() - prevBitTime) < 0);
        REG_WRITE(writeReg, 1 << RDA);
        
        prevBitTime += 240;
        while ((int32_t)(esp_cpu_get_cycle_count() - prevBitTime) < 0);
        writeRDA(true);
        
        inSectorIndex++;
        if (!paddingSync && inSectorIndex >= BITS_PER_SECTOR) {
            currentSector++;
            trackBufferValid = sdTaskInterface->finished && !trackParams->pendingDispatch && (bufferStatus->bufferOwnerDrive == trackParams->drive) && (bufferStatus->bufferOwnerTrack == trackParams->currentTrack);
            if (currentSector >= sectorsPerTrack[trackParams->side]) {
                currentSector = 0;
            }
#if ENABLE_MAC_LISA
            inSectorIndex = (metadata->driveType == DriveTwiggy) ? ((sizeof(trackBufferGCR[trackParams->side][0]) << 3) - (TWIGGY_SECTOR_LENGTH << 3)) : 0;
#else
            inSectorIndex = 0;
#endif
        }
#if ENABLE_MAC_LISA
        if (metadata->driveType == DriveTwiggy) {
            return;
        }
#endif
    }
}

// This helper function gets called by receiveSector to interpret the raw data coming from the Lisa, extract prologues, and stick everything into the data buffer
// It returns true once the full header or sector data has been received, and false if we need to keep receiving more data
// It also modifies the writeState variable to indicate to the caller whether we're still in the prologue, reading the header, or reading the data
__attribute__((optimize("Ofast"))) IRAM_ATTR bool processRawWriteData(uint32_t rawInputData, uint8_t* dataBuffer, WriteState& writeState, bool newReception) {
    static uint32_t bitCounter = 0; // This keeps track of how many bits we've received so far for the current byte
    static uint32_t byteCounter = 0; // And how many bytes we've received so far in total

    if (newReception) {
        // If this is the start of a new reception, then we need to reset the bit and byte counters back to 0
        // We have to do this because they're static and would persist otherwise
        // And we can't rely on just resetting them in the "return true" case below because there's a chance that we only get a partial/corrupt sector and never get there
        bitCounter = 0;
        byteCounter = 0;
    }

    if (writeState == PROLOGUE) {
        // If we're in the prologue state, then we need to check if the data matches the header or data prologue
        if ((rawInputData & 0xFFFFFF) == DATA_PROLOGUE) {
            writeState = DATA; // Update the writeState accordingly
        } else if ((rawInputData & 0xFFFFFF) == HEADER_PROLOGUE) {
            writeState = HEADER;
        }
    } else if (writeState == DATA || writeState == HEADER) {
        // If we're in the data or header state, then we need to check two things
        // First, we need to check if we've received enough data to form a full byte to copy into the data buffer
        // And second, we need to check if we've received enough data to have the full header or sector data, and exit if so
        bitCounter++; // Increment the bit counter since we just received a bit
        // Start with the first check; if we've received 8 bits, then it's time to copy a byte into the buffer
        if (bitCounter == 8) {
            dataBuffer[byteCounter] = rawInputData & 0xFF; // Copy the LSB of rawInputData into the data buffer
            bitCounter = 0; // Reset the bit counter back to the start of the next byte
            byteCounter++; // And the byte counter since we just received a full byte
            // Now check to see if we've received enough bytes to have the full header or sector data
            if ((writeState == DATA && byteCounter >= 704) || (writeState == HEADER && byteCounter >= 5)) {
                // If so, then we can return true to indicate that we're done receiving data
                return true;
            }
        }
    }
    return false; // Return false if we haven't filled up the header/data buffer yet
}

// Applies one decoded data/header record from dataBuffer into trackBufferGCR
__attribute__((optimize("Ofast"))) static IRAM_ATTR void applySonySectorWrite(
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
    BufferStatus* bufferStatus,
    DiskImageMetadata* metadata,
    int32_t currentTrack,
    const uint32_t sectorsPerTrack[2],
    WriteState writeState,
    uint32_t gpioData,
    const uint8_t* dataBuffer,
    bool& lastWriteWasHeader,
    uint32_t& prevSideNum,
    uint32_t& prevFormat,
    uint32_t prevSlot[2],
    uint32_t firstSectorWritten[2]) {
    if (writeState == DATA) {
        uint32_t sectorNum = gcr_8to6[dataBuffer[0]];
        uint32_t sideNum = (lastWriteWasHeader) ? (prevSideNum) : ((gpioData & (1 << HDS)) ? 1 : 0);
        uint32_t slot = 0xFFFFFFFF;
        uint32_t currentFormat = (lastWriteWasHeader) ? prevFormat : gcr_8to6[trackBufferGCR[0][0].format];
        InterleaveTable interleaveTable = getSonyTwiggyInterleaveTable(metadata, currentFormat, false);
        if (currentTrack == -1 && lastWriteWasHeader) {
            slot = prevSlot[sideNum];
        } else {
            for (uint32_t i = 0; i < sectorsPerTrack[sideNum]; i++) {
                if (interleaveTable[sectorsPerTrack[sideNum]][i] == sectorNum) {
                    slot = i;
                    break;
                }
            }
        }
        lastWriteWasHeader = false;
        if (slot == 0xFFFFFFFF || slot >= SONY_MAX_SECTORS) {
            return;
        }
        memcpy(&trackBufferGCR[sideNum][slot].sector_again, &dataBuffer[0], 704);
        if (currentTrack >= 0) {
            bufferStatus->bufferDirty = true;
        }
    } else if (writeState == HEADER) {
        uint8_t validGCR = gcr_8to6[dataBuffer[0]] | gcr_8to6[dataBuffer[1]] | gcr_8to6[dataBuffer[2]] | gcr_8to6[dataBuffer[3]] | gcr_8to6[dataBuffer[4]];
        if (validGCR & 0xC0) {
            return;
        }
        uint32_t sideNum = (metadata->driveType == DriveTwiggy) ? (gcr_8to6[dataBuffer[2]]) : ((gcr_8to6[dataBuffer[2]] & (1 << 5)) ? 1 : 0);
        prevSideNum = sideNum;
        int32_t headerTrack = gcr_8to6[dataBuffer[0]];
        int32_t headerCarriagePos;
        if (metadata->driveType == DriveTwiggy) {
            headerCarriagePos = (headerTrack == 0x3F) ? -1 : (sideNum == 0) ? (45 - headerTrack) : headerTrack;
        } else {
            headerCarriagePos = headerTrack | ((gcr_8to6[dataBuffer[2]] & 1) << 6);
        }
        if (headerCarriagePos != currentTrack) {
            return;
        }
        uint32_t sectorNum = gcr_8to6[dataBuffer[1]];
        prevFormat = gcr_8to6[dataBuffer[3]];
        if (currentTrack != -1 || sectorNum == firstSectorWritten[sideNum]) {
            sectorAccumulator[sideNum] = 0;
        }
        if (sectorAccumulator[sideNum] == 0) {
            firstSectorWritten[sideNum] = sectorNum;
        }
        uint32_t slot = 0xFFFFFFFF;
        InterleaveTable interleaveTable = getSonyTwiggyInterleaveTable(metadata, prevFormat, false);
        if (currentTrack == -1) {
            slot = sectorAccumulator[sideNum];
        } else {
            for (uint32_t i = 0; i < sectorsPerTrack[sideNum]; i++) {
                if (interleaveTable[sectorsPerTrack[sideNum]][i] == sectorNum) {
                    slot = i;
                    break;
                }
            }
        }
        if (slot == 0xFFFFFFFF || slot >= SONY_MAX_SECTORS) {
            return;
        }
        prevSlot[sideNum] = slot;
        sectorAccumulator[sideNum]++;
        for (uint32_t i = 0; i < sectorsPerTrack[sideNum]; i++) {
            trackBufferGCR[sideNum][i].format = dataBuffer[3];
            trackBufferGCR[sideNum][i].headerChecksum = gcr_6to8[gcr_8to6[trackBufferGCR[sideNum][i].loTrack] ^ gcr_8to6[trackBufferGCR[sideNum][i].sector] ^ gcr_8to6[trackBufferGCR[sideNum][i].hiTrackSide] ^ gcr_8to6[trackBufferGCR[sideNum][i].format]];
        }
        memcpy(&trackBufferGCR[sideNum][slot].loTrack, &dataBuffer[0], 5);
        lastWriteWasHeader = true;
        if (currentTrack >= 0) {
            bufferStatus->bufferDirty = true;
        }
    }
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void receiveSector(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, TrackParams* trackParams, BufferStatus* bufferStatus, DiskImageMetadata* metadata, uint32_t activeEnablePin, bool checkEn35) {
    WriteState writeState = PROLOGUE;
    uint32_t currTime = 0;
    uint32_t prevTime = esp_cpu_get_cycle_count();
    bool firstTime = true;
    uint32_t gpioData = REG_READ(GPIO_IN_REG);
    bool prevWRD = gpioData & (1 << WRD);
    bool currWRD = prevWRD;

    uint32_t rawInputData = 0;
    uint8_t dataBuffer[704];
    uint32_t ctxIdx = (trackParams->drive >= SONY_SLOT_BASE) ? ((trackParams->drive - SONY_SLOT_BASE) & 1U) : (trackParams->drive & 1U);

#if ENABLE_MAC_LISA
    static uint32_t prevDrive = 1;
    if (metadata->driveType == DriveTwiggy && trackParams->drive != prevDrive) {
        s_lastWriteWasHeader[ctxIdx] = false;
        s_prevSideNum[ctxIdx] = 0;
        s_prevFormat[ctxIdx] = 0;
        s_prevSlot[0] = 0;
        s_prevSlot[1] = 0;
        s_firstSectorWritten[0] = 0;
        s_firstSectorWritten[1] = 0;
        sectorAccumulator[0] = 0;
        sectorAccumulator[1] = 0;
    }
    prevDrive = trackParams->drive;
#endif

    // Capture live sector if WRQ is low on a writable disk
    if (!(gpioData & (1 << WRQ)) && !metadata->readOnly) {
        writeRDA(false);
        while (1) {
            gpioData = REG_READ(GPIO_IN_REG);
            if ((gpioData & (1 << WRQ)) || (checkEn35 && ((gpioData & (1U << EN35)) || fluxPinHigh(activeEnablePin, gpioData)))) {
                return;
            }
            prevWRD = currWRD;
            currWRD = gpioData & (1 << WRD);
            if (currWRD == prevWRD) {
                continue;
            }
            if (firstTime) {
                rawInputData = (rawInputData << 1) | 1;
                prevTime = esp_cpu_get_cycle_count();
                processRawWriteData(rawInputData, dataBuffer, writeState, true);
                firstTime = false;
            } else {
                currTime = esp_cpu_get_cycle_count();
                if (currTime - prevTime < BIT_TIME_1) {
                    rawInputData = (rawInputData << 1) | 1;
                    prevTime = currTime;
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                } else if (currTime - prevTime < BIT_TIME_01) {
                    rawInputData = (rawInputData << 1);
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                    rawInputData = (rawInputData << 1) | 1;
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                    prevTime = currTime;
                } else if (currTime - prevTime < BIT_TIME_001) {
                    rawInputData = (rawInputData << 1);
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                    rawInputData = (rawInputData << 1);
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                    rawInputData = (rawInputData << 1) | 1;
                    if (processRawWriteData(rawInputData, dataBuffer, writeState, false)) {
                        break;
                    }
                    prevTime = currTime;
                } else {
                    s_lastWriteWasHeader[ctxIdx] = false;
                    return;
                }
            }
        }
        if (writeState == HEADER && (metadata->driveType == Drive400 || metadata->driveType == Drive800)) {
            trackParams->trackChanged = true;
        }
        // Stash if the buffer does not belong to this drive/track, SD task is busy, or stash already holds entries for this drive
        if ((bufferStatus->bufferOwnerDrive != trackParams->drive) ||
            (bufferStatus->bufferOwnerTrack != trackParams->currentTrack) ||
            !sdTaskInterface->finished ||
            sonyStashHasEntriesForDrive(trackParams->drive)) {
            if ((bufferStatus->bufferOwnerDrive != trackParams->drive) ||
                (bufferStatus->bufferOwnerTrack != trackParams->currentTrack)) {
                trackParams->pendingDispatch = true;
            }
            if (stashOrderCount >= 16) {
                lostSectorCount++;
                return;
            }
            bool used[16] = {false};
            for (uint8_t i = 0; i < stashOrderCount; i++) {
                used[stashOrder[i]] = true;
            }
            uint8_t freeSlot = 0;
            while (freeSlot < 16 && used[freeSlot]) freeSlot++;
            memcpy(sectorStash[freeSlot].data, dataBuffer, 704);
            sectorStash[freeSlot].state = writeState;
            sectorStash[freeSlot].gpio = gpioData;
            sectorStash[freeSlot].track = trackParams->currentTrack;
            sectorStash[freeSlot].drive = trackParams->drive;
            stashOrder[stashOrderCount++] = freeSlot;
            bufferStatus->stashCount = stashOrderCount;
            return;
        }
        uint32_t sectorsPerTrack[2] = {1, 1};
        if (metadata->driveType == Drive400 || metadata->driveType == Drive800) {
            int32_t trk = (trackParams->currentTrack < 0) ? 0 : ((trackParams->currentTrack > 79) ? 79 : trackParams->currentTrack);
            sectorsPerTrack[0] = sectorsPerTrackSony[trk];
            sectorsPerTrack[1] = sectorsPerTrack[0];
        }
#if ENABLE_MAC_LISA
        else if (metadata->driveType == DriveTwiggy) {
            if (trackParams->currentTrack >= 0 && trackParams->currentTrack <= 45) {
                sectorsPerTrack[0] = sectorsPerTrackTwiggy[45 - trackParams->currentTrack];
                sectorsPerTrack[1] = sectorsPerTrackTwiggy[trackParams->currentTrack];
            } else {
                sectorsPerTrack[0] = (sectorAccumulator[0] > 0) ? sectorAccumulator[0] : 1;
                sectorsPerTrack[1] = (sectorAccumulator[1] > 0) ? sectorAccumulator[1] : 1;
            }
        }
#endif
        applySonySectorWrite(trackBufferGCR, bufferStatus, metadata, trackParams->currentTrack,
                             sectorsPerTrack, writeState, gpioData, dataBuffer,
                             s_lastWriteWasHeader[ctxIdx], s_prevSideNum[ctxIdx], s_prevFormat[ctxIdx],
                             s_prevSlot, s_firstSectorWritten);
        return;
    }

    // Drain path when WRQ is high (or called from housekeeping)
    sonyDrainStash(trackBufferGCR, sdTaskInterface, bufferStatus, metadata);
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void sonyDrainStash(GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS], volatile SdTaskInterface *sdTaskInterface, BufferStatus* bufferStatus, DiskImageMetadata* metadata) {
    if (!sdTaskInterface->finished || stashOrderCount == 0) {
        return;
    }

    // Find the oldest stashed entry matching the current buffer owner drive and track
    for (uint8_t pos = 0; pos < stashOrderCount; pos++) {
        uint8_t idx = stashOrder[pos];
        if (sectorStash[idx].drive != bufferStatus->bufferOwnerDrive ||
            sectorStash[idx].track != bufferStatus->bufferOwnerTrack) {
            continue;
        }
        uint32_t sectorsPerTrack[2] = {1, 1};
        if (metadata->driveType == Drive400 || metadata->driveType == Drive800) {
            int32_t trk = (bufferStatus->bufferOwnerTrack < 0) ? 0 : ((bufferStatus->bufferOwnerTrack > 79) ? 79 : bufferStatus->bufferOwnerTrack);
            sectorsPerTrack[0] = sectorsPerTrackSony[trk];
            sectorsPerTrack[1] = sectorsPerTrack[0];
        }
#if ENABLE_MAC_LISA
        else if (metadata->driveType == DriveTwiggy && bufferStatus->bufferOwnerTrack >= 0 && bufferStatus->bufferOwnerTrack <= 45) {
            sectorsPerTrack[0] = sectorsPerTrackTwiggy[45 - bufferStatus->bufferOwnerTrack];
            sectorsPerTrack[1] = sectorsPerTrackTwiggy[bufferStatus->bufferOwnerTrack];
        }
#endif
        uint32_t ctxIdx = (sectorStash[idx].drive >= SONY_SLOT_BASE) ? ((sectorStash[idx].drive - SONY_SLOT_BASE) & 1U) : (sectorStash[idx].drive & 1U);
        applySonySectorWrite(trackBufferGCR, bufferStatus, metadata, bufferStatus->bufferOwnerTrack,
                             sectorsPerTrack, sectorStash[idx].state, sectorStash[idx].gpio,
                             sectorStash[idx].data, s_lastWriteWasHeader[ctxIdx], s_prevSideNum[ctxIdx],
                             s_prevFormat[ctxIdx], s_prevSlot, s_firstSectorWritten);
        // Remove pos from stashOrder
        for (uint8_t k = pos; (uint8_t)(k + 1) < stashOrderCount; k++) {
            stashOrder[k] = stashOrder[k + 1];
        }
        stashOrderCount--;
        bufferStatus->stashCount = stashOrderCount;
        return; // Drain one entry per call to keep Core 1 latency low
    }
}
#endif
