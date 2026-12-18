#pragma once

#include <stdint.h>
#include <stddef.h>
#include "board.h"

#if !ENABLE_MAC_LISA && defined(BOARD_S3CAM) && !defined(MENU_MAILBOX_HOST_TEST)
#define HAS_BUS_DIAG 1
#include <Arduino.h>
#else
#define HAS_BUS_DIAG 0
#endif

// Core 1 Disk II timing and buffer probes (pass timer, load copy
// counts, RDA snapshot). Off by default, on with -DISS140_DIAG=1.
#ifndef ISS140_DIAG
#define ISS140_DIAG 0
#endif
// 1 runs Mode 11 with the 3.5" (Sony) branch of apple2Loop off,
// 2 keeps it but skips the 3.5" housekeeping in the idle branch, 3 never takes the
// 3.5" branch (the host sees no 3.5" drive) but keeps /EN3.5 and the Sony init,
// 6 keeps all of it except the 3.5" request check in the Disk II branch
#ifndef ISS140_NOSONY
#define ISS140_NOSONY 0
#endif

enum BusOwner : uint8_t {
    BUS_OWNER_IDLE = 0,
    BUS_OWNER_SMARTPORT = 1,
    BUS_OWNER_DISK2 = 2,
    BUS_OWNER_SONY = 3
};

enum SpSubState : uint8_t {
    SP_SUB_NONE = 0,
    SP_SUB_RX_CMD = 1,
    SP_SUB_RX_DATA = 2,
    SP_SUB_TX_PKT = 3,
    SP_SUB_SD_WAIT_PRE = 4,
    SP_SUB_SD_WAIT_OP = 5,
    SP_SUB_HOST_READY = 6
};

enum BusEventType : uint8_t {
    BUS_EVT_BOOT = 1,
    BUS_EVT_OWNER = 2,
    BUS_EVT_SP_RESET = 3,
    BUS_EVT_SP_INIT = 4,
    BUS_EVT_SP_UNITS = 5,
    BUS_EVT_SP_CMD = 6,
    BUS_EVT_SP_DISKSW = 7,
    BUS_EVT_SP_TIMEOUT = 8,
    BUS_EVT_SP_ABORT = 9,
    BUS_EVT_SP_ERR = 10,
    BUS_EVT_MENU_CMD = 11,
    BUS_EVT_BOOT_COMMIT = 12,
    BUS_EVT_D2_ENABLE = 13,
    BUS_EVT_D2_LOAD = 14,
    BUS_EVT_WIFI = 15,
    BUS_EVT_SD_SLOW = 16,
    BUS_EVT_EN35 = 17,
    BUS_EVT_SONY_REG = 18,
    BUS_EVT_SONY_STEP = 19,
    BUS_EVT_SONY_LOAD = 20,
    BUS_EVT_SONY_EJECT = 21,
    // One record per Disk II write gate session (Core 1) and one per
    // written track decoded on the SD task (Core 0).
    BUS_EVT_D2_WRITE = 22,
    BUS_EVT_D2_TRKWR = 23,
    // A 3.5" sense answer (registers 1, 3, 6 and 13), logged only when
    // the level the board drives for that drive and register changes.
    BUS_EVT_SONY_SENSE = 24,
    // A SmartPort command packet was taken for one of our units, but the command
    // ended (abort, timeout, bus drop, host reset) before its reply was accepted, so no
    // SP_CMD record follows. One record per run of the same command (unit, opcode, block or
    // status code), so a host retry loop does not flood the ring. dev = unit index, subUs =
    // time since the command packet started, arg0 = block number or status/control code,
    // arg1 = opcode << 24 | commandPhase << 16 | handshake state << 8 | reply tries.
    BUS_EVT_SP_UNFIN = 25,
    // 2.1.15: a Web UI mount, eject or write protect job finished (Core 0). dev =
    // drive slot, arg0 = kind (1 mount, 2 eject, 3 WP) | 0x100 job ok | 0x200 job flag (WP
    // on, or SD card lost for an eject), arg1 = slot state after the job: bit 0 disk
    // inserted, bit 1 read only. With the menu up a mount or eject only changes the pending
    // slot, so bit 0 shows the menu disk, not the image.
    BUS_EVT_WEB_DRIVE = 26
};

// BUS_EVT_D2_WRITE flags (arg0 bits 8 to 15)
#define D2W_CAPTURED  0x01U  // flux stored in the track buffer
#define D2W_OWNER     0x02U  // drive owned the track buffer
#define D2W_SELECTED  0x04U  // drive truly selected
#define D2W_READONLY  0x08U  // image is write protected
#define D2W_EDGES     0x10U  // at least one WRD edge seen

// BUS_EVT_D2_TRKWR flags (arg1 bits 24 to 31)
#define D2T_MENU      0x01U  // virtual menu disk (mailbox track)
#define D2T_NOT_RAW   0x02U  // WOZ or NIB image, written as flux, not decoded

struct BusLogRecord {
    uint32_t tsMs;
    uint16_t subUs;
    uint8_t type;
    uint8_t dev;
    uint32_t arg0;
    uint32_t arg1;
};
static_assert(sizeof(BusLogRecord) == 16, "BusLogRecord must be 16 bytes");

struct BusLiveState {
    volatile uint32_t heartbeat;
    volatile uint32_t lastBusChangeMs;
    volatile uint32_t lastSpCmdMs;
    volatile uint32_t lastCommand;
    volatile uint32_t lastUnit;
    volatile uint32_t lastBlock;
    volatile uint32_t lastResult;
    volatile uint32_t cmdCount;
    volatile uint32_t checksumErrCount;
    volatile uint32_t dataTimeoutCount;
    volatile uint32_t ackTimeoutCount;
    volatile uint32_t resetCount;
    volatile uint32_t initCount;
    volatile uint32_t spAbortCount;
    volatile uint32_t retryCountTotal;
    volatile uint32_t unitNumbers[4];
    volatile uint8_t hasBusChange;
    volatile uint8_t hasSpCmd;
    volatile uint8_t owner;
    volatile uint8_t handshakeState;
    volatile uint8_t commandState;
    volatile uint8_t commandPhase;
    volatile uint8_t spSubState;
    volatile uint8_t lastValidUnitIdx;
    volatile uint8_t disk2SelDrive;
    volatile uint8_t disk2Track[2];
    volatile uint8_t sonySelDrive;
    volatile uint8_t sonyTrack[2];
    volatile uint8_t sonyMotor[2];
    volatile uint8_t sonySwitched[2];
    volatile uint8_t inReset;
    volatile uint8_t reserved;
    // Core 1 pass time while Disk II owns the bus, in CPU cycles.
    // Max since boot, and passes longer than 2 bit cells (the flux sender
    // resyncs then and drops bits).
    volatile uint32_t d2PassMaxCyc;
    volatile uint32_t d2PassSlips;
    // Disk II track buffer state. Loads copied to the live buffer,
    // passes where a finished load waited on WRQ low, and the live buffer's
    // owner and pending flag as of the last pass.
    volatile uint32_t d2LoadCopies;
    volatile uint32_t d2CopyWrqWait;
    volatile uint8_t d2LoadPending;
    volatile uint8_t d2SdFinished;
    volatile uint8_t d2BufDrive;
    volatile uint8_t d2BufTrack;
    // RDA pin as seen on the last pass with a Disk II drive selected:
    // GPIO matrix output select (256 = plain GPIO, 73 = LEDC tach) and output enable.
    volatile uint16_t d2RdaOutSel;
    volatile uint8_t d2RdaOe;
    volatile uint8_t d2Inserted;
    volatile uint32_t d2LateMax;
    volatile uint32_t d2LateCount;
    volatile uint32_t d2SonyHkCalls;
    volatile uint32_t d2SonyHkMaxCyc;
    volatile uint8_t d2SonyHkReq;
};

static inline __attribute__((always_inline)) uint16_t busCyclesToUsCapped(uint32_t cycles) {
    uint32_t us = cycles / 240U;
    return (us > 65535U) ? (uint16_t)65535U : (uint16_t)us;
}

#if HAS_BUS_DIAG

extern BusLiveState g_busLive;
extern volatile uint32_t g_busTickMs;

// Lock-free Core 1 IRAM event push into DRAM SPSC ring and cycle-derived millisecond clock
__attribute__((optimize("Ofast"))) void busDiagUpdateTickC1();
__attribute__((optimize("Ofast"))) void busLogPushC1(uint8_t type, uint8_t dev, uint16_t subUs, uint32_t arg0, uint32_t arg1);

// Core 0 initialization, ring drain, SD flush, and diagnostics APIs
void busDiagInit(uint32_t emulMode, int resetReason);
void busDiagTickMs();
void busLogPushC0(uint8_t type, uint8_t dev, uint16_t subUs, uint32_t arg0, uint32_t arg1);
void busLogDrain();
void busLogFlushToSd(bool forceAll);
uint32_t busLogGetBootNum();
void busLogGetStats(uint32_t* totalOut, uint32_t* availOut, uint32_t* flushedOut, uint32_t* droppedOut);
size_t busLogCopyLiveRange(uint32_t startSeq, BusLogRecord* out, size_t maxCount, uint32_t* actualStartOut, uint32_t* totalOut, bool* timedOutOut = nullptr);
void busDiagAppendStatusJson(String& j);

#else

static inline void busDiagUpdateTickC1() {}
static inline void busLogPushC1(uint8_t, uint8_t, uint16_t, uint32_t, uint32_t) {}
static inline void busDiagInit(uint32_t, int) {}
static inline void busDiagTickMs() {}
static inline void busLogPushC0(uint8_t, uint8_t, uint16_t, uint32_t, uint32_t) {}
static inline void busLogDrain() {}
static inline void busLogFlushToSd(bool) {}
static inline uint32_t busLogGetBootNum() { return 0; }
static inline void busLogGetStats(uint32_t* t, uint32_t* a, uint32_t* f, uint32_t* d) {
    if (t) *t = 0;
    if (a) *a = 0;
    if (f) *f = 0;
    if (d) *d = 0;
}

#endif
