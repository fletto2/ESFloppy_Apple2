#include "BusDiag.h"

#if HAS_BUS_DIAG

#include <SdFat.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <esp_cpu.h>
#include "soc/gpio_reg.h"
#include "soc/gpio_periph.h"
#include "types.h"
#include "WebServer.h"
#if ENABLE_SONY
#include "sonyInterface.h"
#endif

extern SdFat32 SDCard;

#define BUS_C1_RING_CAP 512U
#define BUS_PSRAM_RING_CAP 16384U
#define BUS_FALLBACK_RING_CAP 1024U
#define BUS_LOG_DIR "/esfloppy_log"
#define BUS_LOG_KEEP_FILES 64U

DRAM_ATTR BusLiveState g_busLive = {};
DRAM_ATTR volatile uint32_t g_busTickMs = 0;

static DRAM_ATTR uint32_t s_c1LastMsCycle = 0;
static BusLogRecord s_c1Ring[BUS_C1_RING_CAP]; // Internal RAM without DRAM_ATTR too, which would store 8 KB of zeros in flash
static DRAM_ATTR volatile uint32_t s_c1Head = 0;
static DRAM_ATTR volatile uint32_t s_c1Tail = 0;
static DRAM_ATTR volatile uint32_t s_c1Dropped = 0;

static BusLogRecord* s_psramRing = nullptr;
static uint32_t s_psramCap = 0;
static uint32_t s_psramTotal = 0;
static uint32_t s_psramFlushed = 0;
static uint32_t s_psramDropped = 0;
static uint32_t s_bootNum = 1;
static uint32_t s_lastFlushMs = 0;
static bool s_logDirReady = false;
static bool s_busDiagReady = false;
static SemaphoreHandle_t s_busLogMutex = nullptr;

// Advances the shared millisecond timestamp purely from Core 1 cycle count
__attribute__((optimize("Ofast"))) IRAM_ATTR void busDiagUpdateTickC1() {
    uint32_t now = esp_cpu_get_cycle_count();
    uint32_t delta = (uint32_t)(now - s_c1LastMsCycle);
    if (delta >= 240000U) {
        uint32_t ms = delta / 240000U;
        g_busTickMs = g_busTickMs + ms;
        s_c1LastMsCycle = s_c1LastMsCycle + ms * 240000U;
    }
}

// Pushes one 16-byte bus event record from Core 1 IRAM without locks or Flash calls
__attribute__((optimize("Ofast"))) IRAM_ATTR void busLogPushC1(uint8_t type, uint8_t dev, uint16_t subUs, uint32_t arg0, uint32_t arg1) {
    busDiagUpdateTickC1();
    uint32_t head = s_c1Head;
    uint32_t tail = s_c1Tail;
    if ((uint32_t)(head - tail) >= BUS_C1_RING_CAP) {
        s_c1Dropped = s_c1Dropped + 1U;
        return;
    }
    BusLogRecord* slot = &s_c1Ring[head & (BUS_C1_RING_CAP - 1U)];
    slot->tsMs = g_busTickMs;
    slot->subUs = subUs;
    slot->type = type;
    slot->dev = dev;
    slot->arg0 = arg0;
    slot->arg1 = arg1;
    __sync_synchronize();
    s_c1Head = head + 1U;
}

static void resetLiveStateDefaults() {
    memset(&g_busLive, 0, sizeof(g_busLive));
    g_busLive.lastCommand = 0xFFFFFFFFU;
    g_busLive.lastUnit = 0xFFFFFFFFU;
    for (int i = 0; i < 4; i++) {
        g_busLive.unitNumbers[i] = 0xFFFFFFFFU;
    }
    g_busLive.lastValidUnitIdx = 0xFFU;
    g_busLive.disk2SelDrive = 0xFFU;
    g_busLive.sonySelDrive = 0xFFU;
    s_c1Head = 0;
    s_c1Tail = 0;
    s_c1Dropped = 0;
}

static bool parseBootFileNum(const char* name, uint32_t* numOut) {
    if (!name || strncasecmp(name, "bus_", 4) != 0) return false;
    const char* p = name + 4;
    if (!isdigit((unsigned char)*p)) return false;
    uint32_t val = 0;
    while (isdigit((unsigned char)*p)) {
        val = val * 10U + (uint32_t)(*p - '0');
        p++;
    }
    if (strcasecmp(p, ".bin") != 0) return false;
    if (numOut) *numOut = val;
    return true;
}

static void pruneOldBusLogs(uint32_t keepCount) {
    if (!s_logDirReady || keepCount == 0U) return;
    uint32_t total = 0;
    File32 dir;
    if (!dir.open(BUS_LOG_DIR) || !dir.isDir()) {
        dir.close();
        return;
    }
    File32 ent;
    char name[96];
    uint32_t* keepNums = (uint32_t*)malloc(keepCount * sizeof(uint32_t));
    if (!keepNums) {
        dir.close();
        return;
    }
    uint32_t keepUsed = 0;
    while (ent.openNext(&dir, O_RDONLY)) {
        if (!ent.isDir() && ent.getName(name, sizeof(name))) {
            uint32_t n = 0;
            if (parseBootFileNum(name, &n)) {
                total++;
                if (keepUsed < keepCount) {
                    keepNums[keepUsed++] = n;
                } else {
                    uint32_t minIdx = 0;
                    for (uint32_t i = 1; i < keepUsed; i++) {
                        if (keepNums[i] < keepNums[minIdx]) minIdx = i;
                    }
                    if (n > keepNums[minIdx]) keepNums[minIdx] = n;
                }
            }
        }
        ent.close();
    }
    if (total > keepCount) {
        dir.rewind();
        char path[128];
        while (ent.openNext(&dir, O_RDONLY)) {
            if (!ent.isDir() && ent.getName(name, sizeof(name))) {
                uint32_t n = 0;
                if (parseBootFileNum(name, &n)) {
                    bool keep = false;
                    for (uint32_t i = 0; i < keepUsed; i++) {
                        if (keepNums[i] == n) {
                            keep = true;
                            break;
                        }
                    }
                    if (!keep) {
                        snprintf(path, sizeof(path), BUS_LOG_DIR "/%s", name);
#if HAS_WIFI
                        webServerRemoveFile(path); // Not SDCard.remove: after a power loss in it the next one frees clusters of another file
#else
                        SDCard.remove(path);
#endif
                    }
                }
            }
            ent.close();
        }
    }
    free(keepNums);
    dir.close();
}

static uint32_t scanNextBootNumber() {
    uint32_t maxNum = 0;
    File32 dir;
    if (!dir.open(BUS_LOG_DIR)) {
        return 1;
    }
    if (!dir.isDir()) {
        dir.close();
        return 1;
    }
    s_logDirReady = true;
    File32 ent;
    char name[96];
    while (ent.openNext(&dir, O_RDONLY)) {
        if (!ent.isDir() && ent.getName(name, sizeof(name))) {
            uint32_t n = 0;
            if (parseBootFileNum(name, &n) && n > maxNum) {
                maxNum = n;
            }
        }
        ent.close();
    }
    dir.close();
    pruneOldBusLogs(BUS_LOG_KEEP_FILES);
    return maxNum + 1U;
}

static void appendToPsramLocked(const BusLogRecord& rec) {
    if (!s_psramRing || s_psramCap == 0U) return;
    if ((uint32_t)(s_psramTotal - s_psramFlushed) >= s_psramCap) {
        s_psramFlushed = s_psramTotal - s_psramCap + 1U;
        s_psramDropped++;
    }
    s_psramRing[s_psramTotal % s_psramCap] = rec;
    s_psramTotal++;
}

void busDiagTickMs() {
    // Baseline is set in busDiagInit(); Core 1 updates g_busTickMs lock-free via busDiagUpdateTickC1().
}

void busDiagInit(uint32_t emulMode, int resetReason) {
    if (!s_busLogMutex) {
        s_busLogMutex = xSemaphoreCreateMutex();
    }
    resetLiveStateDefaults();
    g_busTickMs = millis();
    s_c1LastMsCycle = esp_cpu_get_cycle_count();

    if (!s_psramRing) {
        s_psramCap = BUS_PSRAM_RING_CAP;
        s_psramRing = (BusLogRecord*)ps_malloc(s_psramCap * sizeof(BusLogRecord));
        if (!s_psramRing) {
            s_psramCap = BUS_FALLBACK_RING_CAP;
            s_psramRing = (BusLogRecord*)malloc(s_psramCap * sizeof(BusLogRecord));
        }
        if (!s_psramRing) {
            s_psramCap = 0;
        }
    }

    s_psramTotal = 0;
    s_psramFlushed = 0;
    s_psramDropped = 0;
    s_logDirReady = false;
    s_lastFlushMs = millis();
    s_bootNum = scanNextBootNumber();
    s_busDiagReady = true;

    busLogPushC0(BUS_EVT_BOOT, (uint8_t)(emulMode & 0xFFU), 0, s_bootNum, (uint32_t)resetReason);
}

void busLogPushC0(uint8_t type, uint8_t dev, uint16_t subUs, uint32_t arg0, uint32_t arg1) {
    if (!s_busDiagReady || !s_psramRing || !s_busLogMutex) return;
    busLogDrain();
    BusLogRecord rec;
    rec.tsMs = g_busTickMs;
    rec.subUs = subUs;
    rec.type = type;
    rec.dev = dev;
    rec.arg0 = arg0;
    rec.arg1 = arg1;
    if (xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        appendToPsramLocked(rec);
        xSemaphoreGive(s_busLogMutex);
    }
}

void busLogDrain() {
    if (!s_busDiagReady || !s_psramRing || !s_busLogMutex) return;
    uint32_t head = s_c1Head;
    uint32_t tail = s_c1Tail;
    if (tail == head) return;
    __sync_synchronize();
    if (xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;
    while (tail != head) {
        BusLogRecord rec = s_c1Ring[tail & (BUS_C1_RING_CAP - 1U)];
        appendToPsramLocked(rec);
        tail++;
        __sync_synchronize();
        s_c1Tail = tail;
    }
    xSemaphoreGive(s_busLogMutex);
}

void busLogFlushToSd(bool forceAll) {
    if (!s_busDiagReady || !s_psramRing || !s_busLogMutex || s_psramCap == 0U) return;
    uint32_t nowMs = millis();
    if (!forceAll && (uint32_t)(nowMs - s_lastFlushMs) < 500U) {
        return;
    }

    BusLogRecord chunk[128];
    while (true) {
        uint32_t count = 0;
        uint32_t batchStart = 0;
        if (xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;
        uint32_t availStart = (s_psramTotal > s_psramCap) ? (s_psramTotal - s_psramCap) : 0U;
        if (s_psramFlushed < availStart) {
            s_psramFlushed = availStart;
        }
        batchStart = s_psramFlushed;
        uint32_t pending = s_psramTotal - s_psramFlushed;
        if (pending > 0U) {
            uint32_t take = (pending > 128U) ? 128U : pending;
            for (uint32_t i = 0; i < take; i++) {
                chunk[i] = s_psramRing[(s_psramFlushed + i) % s_psramCap];
            }
            count = take;
        }
        xSemaphoreGive(s_busLogMutex);

        if (count == 0U) {
            break;
        }

        if (!s_logDirReady) {
            if (!SDCard.exists(BUS_LOG_DIR)) {
                SDCard.mkdir(BUS_LOG_DIR);
            }
            s_logDirReady = SDCard.exists(BUS_LOG_DIR);
            if (!s_logDirReady) {
                s_lastFlushMs = nowMs;
                return;
            }
        }

        char path[64];
        snprintf(path, sizeof(path), BUS_LOG_DIR "/bus_%04lu.bin", (unsigned long)s_bootNum);
        File32 f;
        if (!f.open(path, O_WRONLY | O_CREAT | O_APPEND)) {
            s_logDirReady = false; // another card may be in now: check for the folder again
            s_lastFlushMs = nowMs;
            return;
        }
        size_t need = (size_t)count * sizeof(BusLogRecord);
        size_t wrote = f.write((const uint8_t*)chunk, need);
        f.sync();
        f.close();
        if (wrote != need) {
            s_lastFlushMs = nowMs;
            return;
        }

        if (xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            uint32_t targetFlushed = batchStart + count;
            if ((int32_t)(targetFlushed - s_psramFlushed) > 0) {
                s_psramFlushed = targetFlushed;
            }
            xSemaphoreGive(s_busLogMutex);
        }
        s_lastFlushMs = nowMs;
        if (!forceAll && count < 128U) {
            break;
        }
        if (!forceAll) {
            // Bound periodic flush work to one 2 KB batch per idle tick
            break;
        }
    }
}

uint32_t busLogGetBootNum() {
    return s_bootNum;
}

void busLogGetStats(uint32_t* totalOut, uint32_t* availOut, uint32_t* flushedOut, uint32_t* droppedOut) {
    uint32_t total = 0;
    uint32_t avail = 0;
    uint32_t flushed = 0;
    uint32_t dropped = s_c1Dropped;
    if (s_busDiagReady && s_busLogMutex && xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        total = s_psramTotal;
        uint32_t oldest = (s_psramTotal > s_psramCap) ? (s_psramTotal - s_psramCap) : 0U;
        avail = s_psramTotal - oldest;
        flushed = s_psramFlushed;
        dropped += s_psramDropped;
        xSemaphoreGive(s_busLogMutex);
    }
    if (totalOut) *totalOut = total;
    if (availOut) *availOut = avail;
    if (flushedOut) *flushedOut = flushed;
    if (droppedOut) *droppedOut = dropped;
}

size_t busLogCopyLiveRange(uint32_t startSeq, BusLogRecord* out, size_t maxCount, uint32_t* actualStartOut, uint32_t* totalOut, bool* timedOutOut) {
    if (timedOutOut) *timedOutOut = false;
    if (!out || maxCount == 0 || !s_busDiagReady || !s_psramRing || !s_busLogMutex || s_psramCap == 0U) {
        if (actualStartOut) *actualStartOut = 0;
        if (totalOut) *totalOut = 0;
        return 0;
    }
    if (xSemaphoreTake(s_busLogMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        if (timedOutOut) *timedOutOut = true;
        if (actualStartOut) *actualStartOut = 0;
        if (totalOut) *totalOut = 0;
        return 0;
    }
    uint32_t total = s_psramTotal;
    uint32_t oldest = (total > s_psramCap) ? (total - s_psramCap) : 0U;
    uint32_t seq = (startSeq < oldest) ? oldest : startSeq;
    size_t got = 0;
    if (seq < total) {
        uint32_t avail = total - seq;
        got = (avail < (uint32_t)maxCount) ? (size_t)avail : maxCount;
        for (size_t i = 0; i < got; i++) {
            out[i] = s_psramRing[(seq + (uint32_t)i) % s_psramCap];
        }
    }
    xSemaphoreGive(s_busLogMutex);
    if (actualStartOut) *actualStartOut = seq;
    if (totalOut) *totalOut = total;
    return got;
}

static const char* ownerNameStr(uint8_t owner) {
    switch (owner) {
        case BUS_OWNER_SMARTPORT: return "smartport";
        case BUS_OWNER_DISK2: return "disk2";
        case BUS_OWNER_SONY: return "sony";
        default: return "idle";
    }
}

static const char* spHandshakeNameStr(uint8_t st) {
    switch (st) {
        case 0: return "IDLE";
        case 1: return "XFER";
        case 2: return "DONE";
        case 3: return "READY";
        default: return "UNK";
    }
}

static const char* spCommandNameStr(uint8_t cmdState) {
    switch (cmdState) {
        case 0: return "IDLE";
        case 1: return "STATUS";
        case 2: return "READ";
        case 3: return "WRITE";
        case 4: return "FORMAT";
        case 5: return "CONTROL";
        case 6: return "INIT";
        case 7: return "UNKNOWN";
        default: return "UNK";
    }
}

static const char* spSubStateNameStr(uint8_t sub) {
    switch (sub) {
        case SP_SUB_NONE: return "NONE";
        case SP_SUB_RX_CMD: return "RX_CMD";
        case SP_SUB_RX_DATA: return "RX_DATA";
        case SP_SUB_TX_PKT: return "TX_PKT";
        case SP_SUB_SD_WAIT_PRE: return "SD_WAIT_PRE";
        case SP_SUB_SD_WAIT_OP: return "SD_WAIT_OP";
        case SP_SUB_HOST_READY: return "HOST_READY";
        default: return "UNK";
    }
}

static const char* spLastCmdNameStr(uint32_t cmd) {
    switch (cmd & 0xBFU) {
        case 0x00: return (cmd & 0x40U) ? "EXT_STATUS" : "STATUS";
        case 0x01: return (cmd & 0x40U) ? "EXT_READ" : "READ";
        case 0x02: return (cmd & 0x40U) ? "EXT_WRITE" : "WRITE";
        case 0x03: return (cmd & 0x40U) ? "EXT_FORMAT" : "FORMAT";
        case 0x04: return (cmd & 0x40U) ? "EXT_CONTROL" : "CONTROL";
        case 0x05: return (cmd & 0x40U) ? "EXT_INIT" : "INIT";
        default: return "UNKNOWN";
    }
}

// Building blocks of the status reply. Kept out of line: a String sum per field took 10 KB of flash
static void __attribute__((noinline)) addText(String& j, const char* key, const char* value, bool quoted) {
    const char* quote = quoted ? "\"" : "";
    j += '"';
    j += key;
    j += "\":";
    j += quote;
    j += value;
    j += quote;
    j += ',';
}

static void __attribute__((noinline)) addNum(String& j, const char* key, uint32_t value) {
    char num[12];
    snprintf(num, sizeof(num), "%lu", (unsigned long)value);
    addText(j, key, num, false);
}

// A negative value shows as the text ifNegative
static void addSigned(String& j, const char* key, int32_t value, const char* ifNegative) {
    if (value < 0) addText(j, key, ifNegative, false);
    else addNum(j, key, (uint32_t)value);
}

static void __attribute__((noinline)) addPair(String& j, const char* key, uint32_t a, uint32_t b) {
    char pair[28];
    snprintf(pair, sizeof(pair), "[%lu,%lu]", (unsigned long)a, (unsigned long)b);
    addText(j, key, pair, false);
}

void busDiagAppendStatusJson(String& j) {
    uint32_t in0 = REG_READ(GPIO_IN_REG);
    uint32_t in1 = REG_READ(GPIO_IN1_REG);
    uint32_t en0 = REG_READ(GPIO_ENABLE_REG);
    uint32_t nowMs = millis();

    uint8_t ph = ((in0 & (1U << PH0)) ? 1U : 0U) |
                 ((in0 & (1U << PH1)) ? 2U : 0U) |
                 ((in0 & (1U << PH2)) ? 4U : 0U) |
                 ((in0 & (1U << PH3)) ? 8U : 0U);
    char phBits[5];
    phBits[0] = (ph & 8U) ? '1' : '0';
    phBits[1] = (ph & 4U) ? '1' : '0';
    phBits[2] = (ph & 2U) ? '1' : '0';
    phBits[3] = (ph & 1U) ? '1' : '0';
    phBits[4] = '\0';

    bool ackDriven = (en0 & (1U << WRPROT)) != 0U;
    bool ackPin = (in0 & (1U << WRPROT)) != 0U;
    bool en1High = (in0 & (1U << ENABLE1)) != 0U;
#if DR0_ENABLE2 >= 32
    bool en2High = (in1 & (1U << (ENABLE2 - 32))) != 0U;
#else
    (void)in1;
    bool en2High = (in0 & (1U << ENABLE2)) != 0U;
#endif
    bool wrqHigh = (in0 & (1U << WRQ)) != 0U;
    bool en35High = (in0 & (1U << EN35)) != 0U;

    uint32_t hb = g_busLive.heartbeat;
    uint32_t lastBusMs = g_busLive.lastBusChangeMs;
    uint32_t lastSpMs = g_busLive.lastSpCmdMs;
    uint8_t hasBus = g_busLive.hasBusChange;
    uint8_t hasSp = g_busLive.hasSpCmd;
    uint8_t owner = g_busLive.owner;
    uint8_t spState = g_busLive.handshakeState;
    uint8_t spCmdState = g_busLive.commandState;
    uint8_t spPhase = g_busLive.commandPhase;
    uint8_t spSub = g_busLive.spSubState;
    uint32_t lastCmd = g_busLive.lastCommand;
    uint32_t lastUnit = g_busLive.lastUnit;
    uint32_t lastBlock = g_busLive.lastBlock;
    uint32_t lastResult = g_busLive.lastResult;
    uint8_t lastValidIdx = g_busLive.lastValidUnitIdx;
    uint8_t d2Sel = g_busLive.disk2SelDrive;
    uint8_t d2Trk0 = g_busLive.disk2Track[0];
    uint8_t d2Trk1 = g_busLive.disk2Track[1];
    uint8_t sSel = g_busLive.sonySelDrive;
    uint8_t sTrk0 = g_busLive.sonyTrack[0];
    uint8_t sTrk1 = g_busLive.sonyTrack[1];
    uint8_t sMot0 = g_busLive.sonyMotor[0];
    uint8_t sMot1 = g_busLive.sonyMotor[1];
    uint8_t sSw0 = g_busLive.sonySwitched[0];
    uint8_t sSw1 = g_busLive.sonySwitched[1];
    uint32_t units[4];
    for (int i = 0; i < 4; i++) units[i] = g_busLive.unitNumbers[i];

    int32_t msBus = -1;
    if (hasBus) {
        int32_t d = (int32_t)(nowMs - lastBusMs);
        msBus = (d < 0) ? 0 : d;
    }
    int32_t msSp = -1;
    if (hasSp) {
        int32_t d = (int32_t)(nowMs - lastSpMs);
        msSp = (d < 0) ? 0 : d;
    }

    j += ",\"bus\":{";
    addText(j, "owner", ownerNameStr(owner), true);
    addNum(j, "ownerId", owner);
    addNum(j, "spState", spState);
    addText(j, "spStateName", spHandshakeNameStr(spState), true);
    addNum(j, "spCmdState", spCmdState);
    addText(j, "spCmdStateName", spCommandNameStr(spCmdState), true);
    addNum(j, "spPhase", spPhase);
    addNum(j, "spSubState", spSub);
    addText(j, "spSubStateName", spSubStateNameStr(spSub), true);
    addNum(j, "heartbeat", hb);
    addNum(j, "ph", ph);
    addText(j, "phBits", phBits, true);
    addText(j, "ackDriven", ackDriven ? "true" : "false", false);
    addText(j, "ackPin", ackPin ? "true" : "false", false);
    addText(j, "en1High", en1High ? "true" : "false", false);
    addText(j, "en2High", en2High ? "true" : "false", false);
    addText(j, "wrqHigh", wrqHigh ? "true" : "false", false);
    addText(j, "en35High", en35High ? "true" : "false", false);
    if (lastCmd == 0xFFFFFFFFU) {
        j += "\"lastCmd\":null,\"lastCmdName\":null,";
    } else {
        addNum(j, "lastCmd", lastCmd);
        addText(j, "lastCmdName", spLastCmdNameStr(lastCmd), true);
    }
    if (lastUnit == 0xFFFFFFFFU) addText(j, "lastUnit", "-1", false);
    else addNum(j, "lastUnit", lastUnit);
    addNum(j, "lastBlock", lastBlock);
    addNum(j, "lastResult", lastResult);
    addSigned(j, "msSinceBusChange", msBus, "null");
    addSigned(j, "msSinceSpCmd", msSp, "null");
    j += "\"counts\":{";
    addNum(j, "cmd", g_busLive.cmdCount);
    addNum(j, "csumErr", g_busLive.checksumErrCount);
    addNum(j, "dataTo", g_busLive.dataTimeoutCount);
    addNum(j, "ackTo", g_busLive.ackTimeoutCount);
    addNum(j, "reset", g_busLive.resetCount);
    addNum(j, "init", g_busLive.initCount);
    addNum(j, "abort", g_busLive.spAbortCount);
    addNum(j, "retry", g_busLive.retryCountTotal);
    addNum(j, "c1Drop", s_c1Dropped);
    j += "\"psramDrop\":" + String((unsigned long)s_psramDropped) + "},";
    j += "\"units\":[";
    for (int i = 0; i < 4; i++) {
        if (i) j += ",";
        j += (units[i] == 0xFFFFFFFFU) ? String("-1") : String((unsigned long)units[i]);
    }
    j += "],";
    addSigned(j, "lastValidUnitIdx", lastValidIdx == 0xFFU ? -1 : (int32_t)lastValidIdx, "-1");
    addSigned(j, "d2Sel", d2Sel == 0xFFU ? -1 : (int32_t)d2Sel, "-1");
    addPair(j, "d2Track", d2Trk0, d2Trk1);
    addSigned(j, "sonySel", sSel == 0xFFU ? -1 : (int32_t)sSel, "-1");
    addPair(j, "sonyTrack", sTrk0, sTrk1);
    addPair(j, "sonyMotor", sMot0, sMot1);
    addPair(j, "sonySwitched", sSw0, sSw1);
    addNum(j, "d2PassMaxCyc", g_busLive.d2PassMaxCyc);
    addNum(j, "d2PassSlips", g_busLive.d2PassSlips);
    addNum(j, "d2LoadCopies", g_busLive.d2LoadCopies);
    addNum(j, "d2CopyWrqWait", g_busLive.d2CopyWrqWait);
    addNum(j, "d2LoadPending", g_busLive.d2LoadPending);
    addNum(j, "d2SdFinished", g_busLive.d2SdFinished);
    addNum(j, "d2BufDrive", g_busLive.d2BufDrive);
    addNum(j, "d2BufTrack", g_busLive.d2BufTrack);
    addNum(j, "d2RdaOutSel", g_busLive.d2RdaOutSel);
    addNum(j, "d2RdaOe", g_busLive.d2RdaOe);
    addNum(j, "d2Inserted", g_busLive.d2Inserted);
    addNum(j, "d2LateMax", g_busLive.d2LateMax);
    addNum(j, "d2LateCount", g_busLive.d2LateCount);
    j += "\"d2SonyHk\":[" + String((unsigned)g_busLive.d2SonyHkCalls) + "," +
         String((unsigned)g_busLive.d2SonyHkMaxCyc) + "," + String((unsigned)g_busLive.d2SonyHkReq) + "],";
    // Full pin setup now: GPIO matrix out config, GPIO pin config
    // (pad driver), IO MUX config, for RDA and WRPROT
    {
        char pinBuf[160];
        snprintf(pinBuf, sizeof(pinBuf),
                 "\"pinRda\":[%lu,%lu,%lu],\"pinWrprot\":[%lu,%lu,%lu]",
                 (unsigned long)REG_READ(GPIO_FUNC0_OUT_SEL_CFG_REG + (RDA * 4)),
                 (unsigned long)REG_READ(GPIO_PIN0_REG + (RDA * 4)),
                 (unsigned long)REG_READ(GPIO_PIN_MUX_REG[RDA]),
                 (unsigned long)REG_READ(GPIO_FUNC0_OUT_SEL_CFG_REG + (WRPROT * 4)),
                 (unsigned long)REG_READ(GPIO_PIN0_REG + (WRPROT * 4)),
                 (unsigned long)REG_READ(GPIO_PIN_MUX_REG[WRPROT]));
        j += pinBuf;
    }
#if ENABLE_SONY
    // Pending 3.5" eject or flush request per drive (EjectType, 0 = none)
    j += ",\"sonyEjReq\":[" + String((unsigned)sonyDualUiTrackParams[0]->ejectRequested) + "," +
         String((unsigned)sonyDualUiTrackParams[1]->ejectRequested) + "]";
#endif
    j += "}";
}

#endif
