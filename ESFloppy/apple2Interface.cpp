#include <Arduino.h>
#include "apple2Interface.h"
#if !ENABLE_MAC_LISA
#include "BusDiag.h"
#include "disk2Interface.h"
#include "smartPortInterface.h"
#if ENABLE_SONY
#include "sonyInterface.h"
#endif
#include "types.h"
#include "en35PhaseHold.h"

// Unified Core 1 Apple II loop arbitration state (kept in internal DRAM)
static bool apple2IgnoreEN35 = true;
static uint8_t busOwner = BUS_OWNER_IDLE;
static uint32_t spReleaseCycle = 0;
static bool spSuppressActive = false;
static bool prevEn35Low = false;
static bool prevEn35Valid = false;
static En35PhaseHold en35Hold = {false, 0};
#if HAS_BUS_DIAG
static DRAM_ATTR uint32_t prevWatchedGpio = 0;
static DRAM_ATTR uint32_t prevAckEn = 0;
static DRAM_ATTR uint32_t d2PassPrevCyc = 0;
static DRAM_ATTR bool d2PassValid = false;
static DRAM_ATTR bool busWatchInit = false;
#endif

__attribute__((optimize("Ofast"))) static IRAM_ATTR void releaseBusOwner(
    uint8_t oldOwner,
    volatile SdTaskInterface* sdTaskInterface,
    uint8_t spBlockBuffer[SP_BLOCK_BUFFER_SIZE],
    DiskImageMetadata* metadata[],
    uint32_t spGpio) {
    if (oldOwner == BUS_OWNER_SMARTPORT) {
        smartPortStep(sdTaskInterface, spBlockBuffer, &metadata[SP_SLOT_BASE], spGpio);
        REG_WRITE(GPIO_ENABLE_W1TC_REG, (1U << RDA) | (1U << WRPROT));
        spReleaseCycle = esp_cpu_get_cycle_count();
        spSuppressActive = true;
    } else if (oldOwner == BUS_OWNER_DISK2) {
        disk2ForceDeselect();
#if ENABLE_SONY
    } else if (oldOwner == BUS_OWNER_SONY) {
        sonyDualForceDeselect();
#endif
    }
}

__attribute__((optimize("Ofast"))) static IRAM_ATTR void switchBusOwner(
    uint8_t newOwner,
    volatile SdTaskInterface* sdTaskInterface,
    uint8_t spBlockBuffer[SP_BLOCK_BUFFER_SIZE],
    DiskImageMetadata* metadata[],
    uint32_t spGpio,
    uint32_t rawPH) {
    if (busOwner == newOwner) {
        return;
    }
    uint8_t oldOwner = busOwner;
    releaseBusOwner(oldOwner, sdTaskInterface, spBlockBuffer, metadata, spGpio);
    busOwner = newOwner;
#if HAS_BUS_DIAG
    g_busLive.owner = newOwner;
    busLogPushC1(BUS_EVT_OWNER, newOwner, 0, oldOwner, rawPH);
    d2PassValid = false;
#else
    (void)rawPH;
#endif
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void apple2Loop(
    volatile SdTaskInterface* sdTaskInterface,
    uint8_t disk2StagingBuffer[DISK_II_TRACK_BUFFER_SIZE],
    uint8_t disk2GCRBuffer[DISK_II_TRACK_BUFFER_SIZE],
    uint8_t spBlockBuffer[SP_BLOCK_BUFFER_SIZE],
#if ENABLE_SONY
    GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS],
#endif
    DiskImageMetadata* metadata[],
    bool enableSony) {
    busOwner = BUS_OWNER_IDLE;
    spReleaseCycle = 0;
    spSuppressActive = false;
    apple2IgnoreEN35 = !enableSony;
    prevEn35Valid = false;
    prevEn35Low = false;
    en35Hold.active = false;
    en35Hold.heldPH = 0;
    smartPortInit(&metadata[SP_SLOT_BASE]);
    disk2Init(2);
#if ENABLE_SONY
    if (enableSony) {
        sonyDualInit(IIGS_SONY_TACH_FLUTTER != 0, metadata);
    }
#endif
#if ENABLE_SONY
    // Pass counter for the check in the Disk II branch, a local so the
    // count costs no memory barrier
    uint32_t sonyReqTick = 0;
#endif

    while (1) {
#if HAS_BUS_DIAG
        busDiagUpdateTickC1();
#endif
        if (sdTaskInterface->menuCommitHold && !(busOwner == BUS_OWNER_SMARTPORT && smartPortIsActive())) {
            // Core 0 is closing and reopening drive images. Release the bus and park: no SD
            // dispatch, no housekeeping, no buffer or metadata access until the hold drops.
            // A dirty Disk II buffer only gets pendingDispatch here; it is written after the hold.
            // Not in the middle of a SmartPort command. Releasing the bus
            // here reset the SmartPort state (smartPortStep with the phases low) and let ACK go
            // high mid-handshake, so the host lost the command. Instead the SmartPort branch
            // below keeps stepping it: the command ends within its own bus timeouts, and its
            // waits (ACK low after a command packet, SD waits) ack the hold where they are.
            // Disk II and 3.5" were already deselected when SmartPort took the bus.
            switchBusOwner(BUS_OWNER_IDLE, sdTaskInterface, spBlockBuffer, metadata, 0U, 0U);
            disk2ForceDeselect();
#if ENABLE_SONY
            if (enableSony) {
                sonyDualForceDeselect();
            }
#endif
            __sync_synchronize();
            sdTaskInterface->menuCommitAck = true;
            continue;
        }
        if (sdTaskInterface->menuCommitAck) {
            sdTaskInterface->menuCommitAck = false;
        }

        uint32_t gpioInReg = REG_READ(GPIO_IN_REG);
        uint32_t gpioIn1Reg = REG_READ(GPIO_IN1_REG);
        // With pin9d2=0, DB-19 pin 9 (ENABLE2) reads as never
        // asserted, so it can not select drive 2 (on the IIc it is /EXTINT)
        if (sdTaskInterface->pin9Ignore) {
#if DR0_ENABLE2 >= 32
            gpioIn1Reg |= (1U << (ENABLE2 - 32));
#else
            gpioInReg |= (1U << ENABLE2);
#endif
        }

#if HAS_BUS_DIAG
        g_busLive.heartbeat = g_busLive.heartbeat + 1U;
        uint32_t watchMask = (1U << PH0) | (1U << PH1) | (1U << PH2) | (1U << PH3) |
                             (1U << ENABLE1) | (1U << WRQ) | (1U << WRPROT) | (1U << EN35);
#if DR0_ENABLE2 < 32
        watchMask |= (1U << ENABLE2);
#endif
        uint32_t watchedNow = gpioInReg & watchMask;
        uint32_t ackEnNow = REG_READ(GPIO_ENABLE_REG) & (1U << WRPROT);
        if (!busWatchInit || watchedNow != prevWatchedGpio || ackEnNow != prevAckEn) {
            busWatchInit = true;
            prevWatchedGpio = watchedNow;
            prevAckEn = ackEnNow;
            g_busLive.lastBusChangeMs = g_busTickMs;
            g_busLive.hasBusChange = 1;
        }
#endif

        if (apple2IgnoreEN35 && (gpioInReg & (1U << EN35))) {
            apple2IgnoreEN35 = false;
        }

        bool en35Low = !apple2IgnoreEN35 && ((gpioInReg & (1U << EN35)) == 0);
        uint32_t rawPH = ((gpioInReg & (1U << PH0)) ? 1U : 0U) | ((gpioInReg & (1U << PH1)) ? 2U : 0U) |
                         ((gpioInReg & (1U << PH2)) ? 4U : 0U) | ((gpioInReg & (1U << PH3)) ? 8U : 0U);
        bool en35PhHeld = en35PhaseHoldUpdate(&en35Hold, en35Low, rawPH);
        bool en1Low = (gpioInReg & (1U << ENABLE1)) == 0;
#if DR0_ENABLE2 >= 32
        bool en2Low = (gpioIn1Reg & (1U << (ENABLE2 - 32))) == 0;
#else
        bool en2Low = (gpioInReg & (1U << ENABLE2)) == 0;
#endif

        if (!apple2IgnoreEN35) {
            if (!prevEn35Valid || en35Low != prevEn35Low) {
                prevEn35Valid = true;
                prevEn35Low = en35Low;
#if HAS_BUS_DIAG
                uint32_t enMask = (en1Low ? 1U : 0U) | (en2Low ? 2U : 0U);
                busLogPushC1(BUS_EVT_EN35, en35Low ? 1U : 0U, 0, rawPH, enMask);
#endif
            }
        }

        // Mask SmartPort phase lines while /EN3.5 is asserted low
        uint32_t spGpio = gpioInReg;
        if (en35Low) {
            spGpio &= ~((1U << PH3) | (1U << PH2) | (1U << PH1) | (1U << PH0));
        }

        bool ph3 = (spGpio & (1U << PH3)) != 0;
        bool ph2 = (spGpio & (1U << PH2)) != 0;
        bool ph1 = (spGpio & (1U << PH1)) != 0;
        bool ph0 = (spGpio & (1U << PH0)) != 0;
        bool spReset = (!ph3 && ph2 && !ph1 && ph0);
        bool spBusEnable = (ph3 && ph1);

        if (spSuppressActive && ((uint32_t)(esp_cpu_get_cycle_count() - spReleaseCycle) >= (50U * 240U))) {
            spSuppressActive = false;
        }

        if (spReset || spBusEnable || smartPortIsActive()) {
            switchBusOwner(BUS_OWNER_SMARTPORT, sdTaskInterface, spBlockBuffer, metadata, spGpio, rawPH);
            smartPortStep(sdTaskInterface, spBlockBuffer, &metadata[SP_SLOT_BASE], spGpio);
            spReleaseCycle = esp_cpu_get_cycle_count();
            spSuppressActive = true;
#if ENABLE_SONY
        } else if (enableSony && ISS140_NOSONY != 3 && en35Low && (en1Low || en2Low)) {
            switchBusOwner(BUS_OWNER_SONY, sdTaskInterface, spBlockBuffer, metadata, spGpio, rawPH);
            uint32_t sonyIdx = en1Low ? 0U : 1U;
            sonyDualStep(sonyIdx, gpioInReg, gpioIn1Reg, sdTaskInterface, trackBufferGCR, metadata);
#endif
        } else if (!en35Low && (en1Low || en2Low)) {
            switchBusOwner(BUS_OWNER_DISK2, sdTaskInterface, spBlockBuffer, metadata, spGpio, rawPH);
            bool suppressStep = en35PhHeld ||
                                (spSuppressActive &&
                                 (rawPH == 8U || rawPH == 2U || rawPH == 10U || rawPH == 11U));
            disk2Step(sdTaskInterface, disk2StagingBuffer, disk2GCRBuffer, metadata, gpioInReg, gpioIn1Reg, apple2IgnoreEN35, suppressStep);
#if HAS_BUS_DIAG && ISS140_DIAG
            // Time from one Disk II pass to the next. The first pass after a
            // change of owner has no start time and is skipped.
            {
                uint32_t nowCyc = esp_cpu_get_cycle_count();
                if (d2PassValid) {
                    uint32_t dt = nowCyc - d2PassPrevCyc;
                    if (dt > g_busLive.d2PassMaxCyc) {
                        g_busLive.d2PassMaxCyc = dt;
                    }
                    if (dt > 2U * 960U) {
                        g_busLive.d2PassSlips = g_busLive.d2PassSlips + 1U;
                    }
                }
                d2PassPrevCyc = nowCyc;
                d2PassValid = true;
            }
#endif
#if ENABLE_SONY
            // A host that keeps a Disk II drive enabled (the IIgs holds the enable
            // for about 1 s after motor off, so a 400 ms poll never lets go) never reaches
            // the idle branch, and a Web UI eject or flush of a 3.5" drive timed out. Take
            // such a request here too. Only while one is pending, so Disk II timing is
            // untouched the rest of the time.
            // Reading the two requests on every pass made Disk II read edges late
            // in Mode 11 (2 to 16 bad sectors a track), so look once in 512 passes (about
            // 16 ms at a byte or more per pass), well inside the 2 s web job limit.
            sonyReqTick++;
            if (enableSony && ISS140_NOSONY != 6 && (sonyReqTick & 0x1FFU) == 0U &&
                (sonyDualUiTrackParams[0]->ejectRequested != EjectNone ||
                               sonyDualUiTrackParams[1]->ejectRequested != EjectNone)) {
#if HAS_BUS_DIAG && ISS140_DIAG
                uint32_t hkStart = esp_cpu_get_cycle_count();
                g_busLive.d2SonyHkCalls = g_busLive.d2SonyHkCalls + 1U;
                g_busLive.d2SonyHkReq = (uint8_t)sonyDualUiTrackParams[0]->ejectRequested |
                                        (uint8_t)(sonyDualUiTrackParams[1]->ejectRequested << 4);
#endif
                sonyDualHousekeeping(gpioInReg, sdTaskInterface, trackBufferGCR, metadata);
#if HAS_BUS_DIAG && ISS140_DIAG
                uint32_t hkCyc = esp_cpu_get_cycle_count() - hkStart;
                if (hkCyc > g_busLive.d2SonyHkMaxCyc) {
                    g_busLive.d2SonyHkMaxCyc = hkCyc;
                }
#endif
            }
#endif
        } else {
            switchBusOwner(BUS_OWNER_IDLE, sdTaskInterface, spBlockBuffer, metadata, spGpio, rawPH);
            disk2Step(sdTaskInterface, disk2StagingBuffer, disk2GCRBuffer, metadata, gpioInReg, gpioIn1Reg, apple2IgnoreEN35, true);
#if ENABLE_SONY
            if (enableSony && ISS140_NOSONY != 2) {
                sonyDualHousekeeping(gpioInReg, sdTaskInterface, trackBufferGCR, metadata);
            }
#endif
        }
    }
}
#endif
