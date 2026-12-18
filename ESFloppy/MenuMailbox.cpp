#include "MenuMailbox.h"
#include "BusDiag.h"

#if !ENABLE_MAC_LISA || defined(MENU_MAILBOX_HOST_TEST)

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef MENU_MAILBOX_HOST_TEST
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <chrono>
#else
#include <Arduino.h>
#include <SdFat.h>
#include "configFileSD.h"
#include "diskLib.h"
#include "fwVersion.h"
#include "SDTask.h"
#include "smartPortInterface.h"
#if ENABLE_SONY
#include "sonyInterface.h"
#endif
#if HAS_WIFI
#include "WebServer.h"
#endif
#endif

#include "MenuImage.h"
#include "TestAgentImage.h"

#ifdef MENU_MAILBOX_HOST_TEST

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "2.1.6"
#endif

// Host test stubs mirror ESFloppy globals so the exact same MenuMailbox logic runs natively
extern SdTaskInterface hostSdTaskInterface;
extern DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS];
extern TrackParams* getTrackParams(uint32_t drive);
extern DiskConfig diskAssignments;
extern ConfigSettings configSettings;
extern char driveFilenames[MAX_DRIVE_SLOTS][1024];
extern bool hostOpenImage(const char* path, int slot, DiskImageMetadata* meta, bool wp);
extern void hostCloseImage(int slot, DiskImageMetadata* meta);
extern void hostWriteConfigFile(DiskConfig* cfg);
extern uint32_t hostMillis();
extern bool hostHoldCore1();
extern void hostReleaseCore1();
extern bool hostDrivesClean();
extern void hostAcceptCommit(int slotLimit);

static char s_hostRoot[512] = "/tmp";
static char s_hostWifiIp[16] = "";
static bool s_hostWifiConnected = false;

void menuHostSetRoot(const char* rootPath) {
    if (rootPath && rootPath[0]) {
        snprintf(s_hostRoot, sizeof(s_hostRoot), "%s", rootPath);
    }
}

void menuHostSetWifiIp(const char* ipStr, bool connected) {
    s_hostWifiConnected = connected;
    if (ipStr) {
        snprintf(s_hostWifiIp, sizeof(s_hostWifiIp), "%s", ipStr);
    } else {
        s_hostWifiIp[0] = '\0';
    }
}

void menuHostSetBootConfigPath(const char* cfgPath) {
    (void)cfgPath;
}

static uint32_t mbMillis() {
    return hostMillis();
}

static void mbCloseSlot(int slot) {
    hostCloseImage(slot, diskMetadataPointers[slot]);
    driveFilenames[slot][0] = '\0';
}

static bool mbOpenSlot(int slot, const char* path, bool wp) {
    if (hostOpenImage(path, slot, diskMetadataPointers[slot], wp)) {
        snprintf(driveFilenames[slot], 1024, "%s", path);
        return true;
    }
    return false;
}

static void mbWriteConfig(DiskConfig* cfg) {
    hostWriteConfigFile(cfg);
}

static bool mbIsWifiConnected(char* ipOut, size_t cap) {
    if (s_hostWifiConnected) {
        snprintf(ipOut, cap, "%s", s_hostWifiIp);
        return true;
    }
    if (cap > 0) ipOut[0] = '\0';
    return false;
}

static bool mbIsSdPresent() {
    return true;
}

static void* mbPsramAlloc(size_t sz) {
    return malloc(sz);
}

static bool mbHoldCore1() {
    return hostHoldCore1();
}

static void mbReleaseCore1() {
    hostReleaseCore1();
}

static bool mbDrivesClean() {
    return hostDrivesClean();
}

#else

extern SdFat32 SDCard;
extern File32 disk[MAX_DRIVE_SLOTS];
extern DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS];
extern char driveFilenames[MAX_DRIVE_SLOTS][1024];
extern DiskConfig diskAssignments;
extern ConfigSettings configSettings;
extern uint8_t tmap[3][160];
extern uint16_t disk2TrackBitCounts[3][160];

static uint32_t mbMillis() {
    return millis();
}

static void mbCloseSlot(int slot) {
    closeImage(&disk[slot], diskMetadataPointers[slot]);
    driveFilenames[slot][0] = '\0';
}

static bool mbOpenSlot(int slot, const char* path, bool wp) {
    if (!path || !path[0]) return false;
    char tmpPath[1024];
    strlcpy(tmpPath, path, sizeof(tmpPath));
    if (openImage(tmpPath, &disk[slot], diskMetadataPointers[slot], wp) == ResultSuccess) {
        strlcpy(driveFilenames[slot], path, sizeof(driveFilenames[slot]));
        return true;
    }
    return false;
}

static void mbWriteConfig(DiskConfig* cfg) {
    writeConfigFile(cfg);
}

static bool mbIsWifiConnected(char* ipOut, size_t cap) {
#if HAS_WIFI
    if (webServerIsStaConnected()) {
        webServerGetIpString(ipOut, cap);
        return true;
    }
#endif
    if (cap > 0) ipOut[0] = '\0';
    return false;
}

static bool mbIsSdPresent() {
#if defined(BOARD_S3CAM) && USE_SDMMC
    extern bool sdCardPresent();
    return sdCardPresent();
#else
    return true;
#endif
}

static void* mbPsramAlloc(size_t sz) {
    void* p = ps_malloc(sz);
    return p ? p : malloc(sz);
}

// How long Core 0 waits for Core 1 to park before it gives up on a slot change
#define MENU_CORE1_HOLD_TIMEOUT_MS 1500U

static bool mbHoldCore1() {
    return sdTaskHoldCore1(MENU_CORE1_HOLD_TIMEOUT_MS);
}

static void mbReleaseCore1() {
    sdTaskReleaseCore1();
}

extern BufferStatus* disk2UiBufferStatus;
#if ENABLE_SONY
extern BufferStatus* sonyDualUiBufferStatus;
#endif

// With Core 1 parked: true when no track buffer holds unwritten data for a real image. Slot
// changes invalidate the Disk II and 3.5" buffers, so a dirty one would be lost. A dirty buffer
// of the virtual menu disk does not count (its writes are mailbox traffic, already handled).
static bool mbDrivesClean() {
    const BufferStatus* d2 = disk2UiBufferStatus;
    if (d2 && d2->bufferDirty && d2->bufferOwnerDrive < SP_SLOT_BASE &&
        !diskMetadataPointers[d2->bufferOwnerDrive]->virtualMenu) {
        return false;
    }
#if ENABLE_SONY
    if (configSettings.emulMode == ModeApple2gsUnified) {
        const BufferStatus* s = sonyDualUiBufferStatus;
        if (s && (s->stashCount > 0 ||
                  (s->bufferDirty && s->bufferOwnerDrive < MAX_DRIVE_SLOTS && disk[s->bufferOwnerDrive].isOpen()))) {
            return false;
        }
    }
#endif
    return true;
}

#endif

// True while Core 1 still has an eject or flush to do on a track-based slot. Core 1 may be
// parked in the middle of one (waiting on the SD task): it would close or write the slot after
// the swap, so a slot change must wait until it is done.
static int activeSlotCount();

static bool mbEjectInFlight() {
    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s >= SP_SLOT_BASE && s < SONY_SLOT_BASE) continue;
        EjectType req = getTrackParams((uint32_t)s)->ejectRequested;
        if (req == EjectForce || req == EjectNormal
#if defined(BOARD_S3CAM)
            || req == EjectFlush
#endif
            ) {
            return true;
        }
    }
    return false;
}

// Hold Core 1 for a slot change. Never nested: a change started from inside another one (an SD
// op run while waiting for the ack) fails and is retried later by its caller. Fails, with Core 1
// released again, when an eject or flush is still in flight, or (needClean) a real image has
// unwritten track data.
static bool s_holdBusy = false;

static bool menuHoldBegin(bool needClean) {
    if (s_holdBusy) return false;
    s_holdBusy = true;
    if (!mbHoldCore1()) {
        s_holdBusy = false;
        return false;
    }
    if (mbEjectInFlight() || (needClean && !mbDrivesClean())) {
        mbReleaseCore1();
        s_holdBusy = false;
        return false;
    }
    return true;
}

static void menuHoldEnd() {
    mbReleaseCore1();
    s_holdBusy = false;
}

// Physical-to-logical DOS 3.3 sector order matching diskLib.cpp
static const uint8_t kDosPhysToLog[16] = {
    0, 7, 14, 6, 13, 5, 12, 4, 11, 3, 10, 2, 9, 1, 8, 15
};

struct MenuDirEntry {
    char rawName[192];
    char dispName[39];
    uint8_t nameLen;
    uint8_t flags;
    uint32_t fileSize;
};

static MenuDirEntry* s_dirEntries = nullptr;
static uint16_t s_dirCount = 0;

static uint8_t* s_overrideTracks = nullptr;
static bool s_hasOverride = false;

static uint8_t s_replyBuf[4096];
static char s_currentDir[256] = "/";
static char s_pendingPaths[MAX_DRIVE_SLOTS][1024];
static bool s_pendingWp[MAX_DRIVE_SLOTS] = {false};
static uint8_t s_pendingAutoBootSec = 5;

static bool s_menuActive = false;
// True while menuCommitBootMounts() swaps the slots. Core 1 holds
// a SmartPort reply (ACK low) until it clears.
volatile bool g_menuCommitBusy = false;
static bool s_bootCommitPending = false;
static bool s_lastMailboxViaSp = true;
// The last command packet taken from the bus mailbox. A write that
// repeats it byte for byte within 5 s is a host retry: drop it, keep the reply.
static uint8_t s_lastCmd[256];
static bool s_lastCmdValid = false;
static uint32_t s_lastCmdMs = 0;
static uint32_t s_bootCommitMs = 0;
static bool s_bootReplyRead = false;
static uint32_t s_bootReplyReadMs = 0;
static bool s_d1MotorWasOn = false;
static uint32_t s_d1MotorOffMs = 0;
static bool s_holdButton = false;
static bool s_dirScanned = false;
static bool s_configDirty = false;

static bool s_testAgentArmed = false;
static bool s_testSlotsMounted = false;
static bool s_testViaSmartPort = true;
static uint16_t s_testNextJobId = 1;
static bool s_testHasPendingJob = false;
static MenuTestJobRequest s_testPendingJob = {};
static MenuTestJobRequest s_testActiveJob = {};
static MenuTestResultState s_testState = {};

static int activeSlotCount() {
#if ENABLE_SONY
    if (configSettings.emulMode == ModeApple2gsUnified && MAX_DRIVE_SLOTS > SONY_SLOT_BASE) {
        return MAX_DRIVE_SLOTS;
    }
#endif
    return (MAX_DRIVE_SLOTS >= 6) ? 6 : MAX_DRIVE_SLOTS;
}

int menuGetActiveSlotCount() {
    return activeSlotCount();
}

static void copyBounded(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static int strCaseCmp(const char* a, const char* b) {
    while (*a && *b) {
        int ca = tolower((unsigned char)*a);
        int cb = tolower((unsigned char)*b);
        if (ca != cb) return ca - cb;
        a++;
        b++;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}

static int endsWithNoCase(const char* s, const char* ext) {
    size_t ls = strlen(s);
    size_t le = strlen(ext);
    if (ls < le) return 0;
    return strCaseCmp(s + ls - le, ext) == 0;
}

static bool isHiddenOrInternalName(const char* name) {
    if (!name || !name[0]) return true;
    if (name[0] == '.') return true;
    if (strCaseCmp(name, "System Volume Information") == 0) return true;
    if (strCaseCmp(name, "ESFloppy.cfg") == 0) return true;
    if (strCaseCmp(name, "esfloppy_menu.dsk") == 0) return true;
    if (strCaseCmp(name, "esfloppy_fw.bin") == 0) return true;
    if (strCaseCmp(name, "esfloppy_s3cam_fw.bin") == 0) return true;
    if (strCaseCmp(name, "esfloppy_log") == 0) return true;
    // The WiFi password file and the web upload work files
    if (strCaseCmp(name, "esfloppy_wifi.txt") == 0) return true;
    if (strCaseCmp(name, "esfloppy_wifi_log.txt") == 0) return true;
    if (strCaseCmp(name, "esf_up.tmp") == 0) return true;
    if (strCaseCmp(name, "esf_fw.tmp") == 0) return true;
    if (strCaseCmp(name, "esf_up.jnl") == 0) return true;
    // The upload work files of firmware before 2.1.17, which a card may still hold (the dot
    // rule above covers three of them; named here too so it does not hang on the dot alone)
    if (strCaseCmp(name, "esfloppy_fw.tmp") == 0) return true;
    if (strCaseCmp(name, ".esfloppy_upload.tmp") == 0) return true;
    if (strCaseCmp(name, ".esfloppy_upload.old") == 0) return true;
    if (strCaseCmp(name, ".esfloppy_upload.dst") == 0) return true;
    return false;
}

static uint8_t classifyEntry(const char* name, bool isDir, uint32_t fileSize) {
    if (isDir) return MENU_ITEM_DIR;
    uint8_t flags = 0;
    if (endsWithNoCase(name, ".woz") || endsWithNoCase(name, ".do") || endsWithNoCase(name, ".nib")) {
        flags |= MENU_ITEM_DISK2;
    } else if (endsWithNoCase(name, ".dsk")) {
        if (fileSize <= 204800U) {
            flags |= MENU_ITEM_DISK2;
        } else if (fileSize == DATA_SIZE_400K || fileSize == DATA_SIZE_800K) {
            flags |= MENU_ITEM_SONY35;
        }
    } else if (endsWithNoCase(name, ".po")) {
        if (fileSize <= 204800U) {
            flags |= MENU_ITEM_DISK2;
        }
        // A 140K .po is block order, so it also serves as a 280 block SmartPort unit
        if (fileSize >= 512U && (fileSize % 512U) == 0U) {
            flags |= MENU_ITEM_SMARTPORT;
        }
        if (fileSize == DATA_SIZE_400K || fileSize == DATA_SIZE_800K) {
            flags |= MENU_ITEM_SONY35;
        }
    } else if (endsWithNoCase(name, ".hdv")) {
        if (fileSize >= 512U && (fileSize % 512U) == 0U) {
            flags |= MENU_ITEM_SMARTPORT;
        }
    } else if (endsWithNoCase(name, ".2mg") || endsWithNoCase(name, ".2img")) {
        if (fileSize <= 204800U) {
            flags |= MENU_ITEM_DISK2;
        } else {
            flags |= MENU_ITEM_SMARTPORT;
            if ((fileSize >= (DATA_SIZE_400K + 64U) && fileSize <= (DATA_SIZE_400K + 2048U)) ||
                (fileSize >= (DATA_SIZE_800K + 64U) && fileSize <= (DATA_SIZE_800K + 2048U))) {
                flags |= MENU_ITEM_SONY35;
            }
        }
    } else if (endsWithNoCase(name, ".dc42") || endsWithNoCase(name, ".img")) {
        if (fileSize == DATA_SIZE_400K || fileSize == DATA_SIZE_800K ||
            fileSize == (DATA_SIZE_400K + 84U) || fileSize == (DATA_SIZE_400K + TAG_SIZE_400K + 84U) ||
            fileSize == (DATA_SIZE_800K + 84U) || fileSize == (DATA_SIZE_800K + TAG_SIZE_800K + 84U)) {
            flags |= MENU_ITEM_SONY35;
        }
    }
    return flags;
}

static void formatDisplay(const char* src, char* dst, size_t maxChars, uint8_t* outLen) {
    size_t i = 0;
    while (src[i] && i < maxChars) {
        unsigned char c = (unsigned char)src[i];
        // Case kept, the 6502 menu shows capitals when
        // MENU_FLAG_UPPER is set (II, II Plus).
        if (c < 0x20 || c >= 0x7F) c = '?';
        dst[i] = (char)c;
        i++;
    }
    dst[i] = '\0';
    if (outLen) *outLen = (uint8_t)i;
}

static void basenameFromPath(const char* path, char* out, size_t maxChars) {
    if (!path || !path[0]) {
        if (maxChars > 0) out[0] = '\0';
        return;
    }
    const char* slash = strrchr(path, '/');
    const char* base = slash ? (slash + 1) : path;
    formatDisplay(base, out, maxChars, nullptr);
}

static int dirEntryCompare(const void* pa, const void* pb) {
    const MenuDirEntry* a = (const MenuDirEntry*)pa;
    const MenuDirEntry* b = (const MenuDirEntry*)pb;
    bool aDir = (a->flags & MENU_ITEM_DIR) != 0;
    bool bDir = (b->flags & MENU_ITEM_DIR) != 0;
    if (aDir != bDir) return aDir ? -1 : 1;
    return strCaseCmp(a->rawName, b->rawName);
}

static bool ensureDirCacheAllocated() {
    if (!s_dirEntries) {
        s_dirEntries = (MenuDirEntry*)mbPsramAlloc(sizeof(MenuDirEntry) * MENU_MAX_DIR_ENTRIES);
    }
    return s_dirEntries != nullptr;
}

static void scanCurrentDirectory() {
    s_dirCount = 0;
    s_dirScanned = true;
    if (!ensureDirCacheAllocated()) return;

    bool allowSony35 = (activeSlotCount() > SONY_SLOT_BASE);
#ifdef MENU_MAILBOX_HOST_TEST
    char hostDir[768];
    if (strcmp(s_currentDir, "/") == 0) {
        snprintf(hostDir, sizeof(hostDir), "%s", s_hostRoot);
    } else {
        snprintf(hostDir, sizeof(hostDir), "%s%s", s_hostRoot, s_currentDir);
    }
    DIR* d = opendir(hostDir);
    if (!d) return;
    struct dirent* ent;
    while ((ent = readdir(d)) != nullptr && s_dirCount < MENU_MAX_DIR_ENTRIES) {
        const char* name = ent->d_name;
        if (isHiddenOrInternalName(name)) continue;
        if (strlen(name) >= sizeof(s_dirEntries[0].rawName)) continue;
        char full[1024];
        snprintf(full, sizeof(full), "%s/%s", hostDir, name);
        struct stat st;
        if (stat(full, &st) != 0) continue;
        bool isDir = S_ISDIR(st.st_mode);
        uint8_t flags = classifyEntry(name, isDir, isDir ? 0U : (uint32_t)st.st_size);
        if (!allowSony35) flags &= ~MENU_ITEM_SONY35;
        if (flags == 0) continue;
        MenuDirEntry& dst = s_dirEntries[s_dirCount++];
        memset(&dst, 0, sizeof(dst));
        snprintf(dst.rawName, sizeof(dst.rawName), "%s", name);
        dst.flags = flags;
        dst.fileSize = isDir ? 0U : (uint32_t)st.st_size;
        formatDisplay(name, dst.dispName, 38, &dst.nameLen);
    }
    closedir(d);
#else
    File32 dir;
    if (!dir.open(s_currentDir) || !dir.isDir()) {
        if (dir.isOpen()) dir.close();
        return;
    }
    File32 entry;
    char nameBuf[256];
    while (entry.openNext(&dir, O_RDONLY) && s_dirCount < MENU_MAX_DIR_ENTRIES) {
        if (!entry.getName(nameBuf, sizeof(nameBuf))) {
            entry.close();
            continue;
        }
        bool isDir = entry.isDir();
        uint32_t fsize = isDir ? 0U : (uint32_t)entry.fileSize();
        entry.close();
        if (isHiddenOrInternalName(nameBuf)) continue;
        if (strlen(nameBuf) >= sizeof(s_dirEntries[0].rawName)) continue;
        uint8_t flags = classifyEntry(nameBuf, isDir, fsize);
        if (!allowSony35) flags &= ~MENU_ITEM_SONY35;
        if (flags == 0) continue;
        MenuDirEntry& dst = s_dirEntries[s_dirCount++];
        memset(&dst, 0, sizeof(dst));
        snprintf(dst.rawName, sizeof(dst.rawName), "%s", nameBuf);
        dst.flags = flags;
        dst.fileSize = fsize;
        formatDisplay(nameBuf, dst.dispName, 38, &dst.nameLen);
    }
    dir.close();
#endif

    if (s_dirCount > 1) {
        qsort(s_dirEntries, s_dirCount, sizeof(MenuDirEntry), dirEntryCompare);
    }
}

// Returns false when the path does not fit, so callers refuse it
// instead of using a silently cut path.
static bool buildFullChildPath(const char* name, char* out, size_t cap) {
    int n;
    if (strcmp(s_currentDir, "/") == 0) {
        n = snprintf(out, cap, "/%s", name);
    } else {
        n = snprintf(out, cap, "%s/%s", s_currentDir, name);
    }
    return n >= 0 && (size_t)n < cap;
}

// True for "/a/b" style paths: starts with '/', no empty, "." or ".." parts,
// no trailing '/'. FAT matches names without case, so compare such paths with strCaseCmp.
static bool isPlainAbsPath(const char* p) {
    if (!p || p[0] != '/' || p[1] == '\0') return false;
    const char* seg = p + 1;
    while (true) {
        const char* end = strchr(seg, '/');
        size_t len = end ? (size_t)(end - seg) : strlen(seg);
        if (len == 0) return false;
        if (len == 1 && seg[0] == '.') return false;
        if (len == 2 && seg[0] == '.' && seg[1] == '.') return false;
        // 2.1.13: SdFat drops leading spaces and trailing dots and spaces from a name, so
        // "/a.po." and "/ a.po" open "/a.po". A FAT name cannot hold them (same rule as the
        // Web UI's canonicalizePath)
        if (seg[0] == ' ' || seg[len - 1] == ' ' || seg[len - 1] == '.') return false;
        if (!end) return true;
        seg = end + 1;
    }
}

#ifdef MENU_MAILBOX_HOST_TEST
static char s_hostDlPath[512] = "";

void menuHostSetDownloading(const char* path) {
    copyBounded(s_hostDlPath, sizeof(s_hostDlPath), path ? path : "");
}

// Two menu paths name one file: the same inode under the host root
static bool mbSameFile(const char* a, const char* b) {
    char pa[1280];
    char pb[1280];
    snprintf(pa, sizeof(pa), "%.*s%.*s", 511, s_hostRoot, 760, a);
    snprintf(pb, sizeof(pb), "%.*s%.*s", 511, s_hostRoot, 760, b);
    struct stat sa;
    struct stat sb;
    if (stat(pa, &sa) != 0 || stat(pb, &sb) != 0) return false;
    return sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino;
}

static bool mbIsBeingDownloaded(const char* path) {
    return s_hostDlPath[0] && (strCaseCmp(path, s_hostDlPath) == 0 || mbSameFile(path, s_hostDlPath));
}
#else
// Two menu paths name one file on the card. Each file has its own cluster chain, so the same
// first sector is the same file: catches 8.3 short names ("/GAME~1.PO") and other aliases
static bool mbSameFile(const char* a, const char* b) {
    File32 fa;
    File32 fb;
    bool same = fa.open(a, O_RDONLY) && fb.open(b, O_RDONLY) &&
                fa.firstSector() != 0 && fa.firstSector() == fb.firstSector();
    fa.close();
    fb.close();
    return same;
}

// A web download reads this file: the boot commit must not mount it writable
static bool mbIsBeingDownloaded(const char* path) {
#if HAS_WIFI
    return webServerFileIsDownloading(path);
#else
    (void)path;
    return false;
#endif
}
#endif

// True when another active slot already has this image pending, under this or another name
static bool pathPendingInOtherSlot(int slot, const char* path, int slotCount) {
    for (int s = 0; s < slotCount && s < MAX_DRIVE_SLOTS; s++) {
        if (s != slot && s_pendingPaths[s][0] &&
            (strCaseCmp(s_pendingPaths[s], path) == 0 || mbSameFile(s_pendingPaths[s], path))) {
            return true;
        }
    }
    return false;
}

// outOpenFailed (optional) is set when the file could not be opened, so the
// menu can tell "cannot open" from "does not fit this slot".
static bool validateTargetFileForSlot(int slot, const char* path, uint8_t* outFlags, bool* outOpenFailed = nullptr) {
    if (outOpenFailed) *outOpenFailed = false;
    if (!path || path[0] != '/') return false;
#ifdef MENU_MAILBOX_HOST_TEST
    char hostPath[1280];
    snprintf(hostPath, sizeof(hostPath), "%.*s%.*s", 511, s_hostRoot, 760, path);
    struct stat st;
    if (stat(hostPath, &st) != 0 || S_ISDIR(st.st_mode)) {
        if (outOpenFailed) *outOpenFailed = true;
        return false;
    }
    uint32_t fsize = (uint32_t)st.st_size;
#else
    File32 f;
    if (!f.open(path, O_RDONLY) || f.isDir()) {
        if (f.isOpen()) f.close();
        if (outOpenFailed) *outOpenFailed = true;
        return false;
    }
    uint32_t fsize = (uint32_t)f.fileSize();
    f.close();
#endif
    const char* slash = strrchr(path, '/');
    const char* base = slash ? (slash + 1) : path;
    // 2.1.13: the board's own files (WiFi password, update and web upload work files) are not
    // listed, and never mounted from a typed path either. Their 8.3 short names keep the
    // extension (.TXT, .TMP, .JNL, .OLD, .DST, .BIN), which classifyEntry already refuses
    if (isHiddenOrInternalName(base) && base[0] != '\0') {
        if (outFlags) *outFlags = 0;
        return false;
    }
    uint8_t flags = classifyEntry(base, false, fsize);
    if (outFlags) *outFlags = flags;
    if (slot >= 0 && slot < SP_SLOT_BASE) {
        return (flags & MENU_ITEM_DISK2) != 0;
    }
    if (slot >= SP_SLOT_BASE && slot < SP_SLOT_BASE + SP_MAX_UNITS) {
        return (flags & MENU_ITEM_SMARTPORT) != 0;
    }
    if (slot >= SONY_SLOT_BASE && slot < activeSlotCount()) {
        return (flags & MENU_ITEM_SONY35) != 0;
    }
    return false;
}

static void syncConfigFromPending() {
    for (int i = 0; i < 2; i++) {
        copyBounded(diskAssignments.disk2ImagePaths[i], sizeof(diskAssignments.disk2ImagePaths[i]), s_pendingPaths[i]);
        diskAssignments.disk2PathStatus[i] = s_pendingPaths[i][0] ? 0 : 1;
#if defined(BOARD_S3CAM)
        diskAssignments.disk2Wp[i] = s_pendingWp[i];
#endif
    }
    for (int i = 0; i < SP_MAX_UNITS; i++) {
        int s = SP_SLOT_BASE + i;
        copyBounded(diskAssignments.spHdImagePaths[i], sizeof(diskAssignments.spHdImagePaths[i]), s_pendingPaths[s]);
        diskAssignments.spHdPathStatus[i] = s_pendingPaths[s][0] ? 0 : 1;
#if defined(BOARD_S3CAM)
        diskAssignments.spHdWp[i] = s_pendingWp[s];
#endif
    }
#if ENABLE_SONY
    if (activeSlotCount() > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            int s = SONY_SLOT_BASE + i;
            copyBounded(diskAssignments.sony35ImagePaths[i], sizeof(diskAssignments.sony35ImagePaths[i]), s_pendingPaths[s]);
            diskAssignments.sony35PathStatus[i] = s_pendingPaths[s][0] ? 0 : 1;
            diskAssignments.sony35Wp[i] = s_pendingWp[s];
        }
    }
#endif
#if defined(BOARD_S3CAM)
    diskAssignments.autoBootTimeoutSec = s_pendingAutoBootSec;
#endif
    mbWriteConfig(&diskAssignments);
    s_configDirty = false;
}

void menuEnsureDirScanned() {
    if (!s_dirScanned) {
        scanCurrentDirectory();
    }
}

// In Modes 10 and 11 the size of the image sets the SmartPort unit type (as Core 1
// does, spUnitRemovable). True when the slot's pending image holds 1.44 MB of data or less.
// Used only for the REM marker of the menu's slot list. A 2MG header (64 bytes) is not data.
static bool pendingSpImageIsFloppy(int slot) {
    const char* path = s_pendingPaths[slot];
    if (!path[0]) return false;
#ifdef MENU_MAILBOX_HOST_TEST
    char hostPath[1280];
    snprintf(hostPath, sizeof(hostPath), "%.*s%.*s", 511, s_hostRoot, 760, path);
    struct stat st;
    if (stat(hostPath, &st) != 0 || S_ISDIR(st.st_mode)) return false;
    uint32_t fsize = (uint32_t)st.st_size;
#else
    File32 f;
    if (!f.open(path, O_RDONLY) || f.isDir()) {
        if (f.isOpen()) f.close();
        return false;
    }
    uint32_t fsize = (uint32_t)f.fileSize();
    f.close();
#endif
    if ((endsWithNoCase(path, ".2mg") || endsWithNoCase(path, ".2img")) && fsize > 64U) {
        fsize -= 64U;
    }
    return fsize <= DATA_SIZE_1440K;
}

// Tell Core 1 that the slots it finds after this hold are the boot commit,
// not a disk swap: no SmartPort unit and no 3.5" drive starts with "disk switched" set.
// Call with Core 1 held, after the slots are filled and the invalidates are requested.
static void mbAcceptCommit(int limit) {
#ifdef MENU_MAILBOX_HOST_TEST
    hostAcceptCommit(limit);
#else
    if (limit > SP_SLOT_BASE) {
        smartPortAcceptCommit(&diskMetadataPointers[SP_SLOT_BASE]);
    }
#if ENABLE_SONY
    if (limit > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            sonyDualAcceptCommit((uint32_t)i);
        }
    }
#endif
#endif
}

static void loadOverrideMenuImage() {
    s_hasOverride = false;
#ifdef MENU_MAILBOX_HOST_TEST
    char hostPath[768];
    snprintf(hostPath, sizeof(hostPath), "%s/esfloppy_menu.dsk", s_hostRoot);
    FILE* fp = fopen(hostPath, "rb");
    if (!fp) return;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    if (sz >= MENU_OVERRIDE_SIZE) {
        if (!s_overrideTracks) {
            s_overrideTracks = (uint8_t*)mbPsramAlloc(MENU_OVERRIDE_SIZE);
        }
        if (s_overrideTracks) {
            fseek(fp, 0, SEEK_SET);
            if (fread(s_overrideTracks, 1, MENU_OVERRIDE_SIZE, fp) == MENU_OVERRIDE_SIZE) {
                s_hasOverride = true;
            }
        }
    }
    fclose(fp);
#else
    File32 f;
    if (!f.open("/esfloppy_menu.dsk", O_RDONLY) || f.isDir()) {
        if (f.isOpen()) f.close();
        return;
    }
    if (f.fileSize() >= MENU_OVERRIDE_SIZE) {
        if (!s_overrideTracks) {
            s_overrideTracks = (uint8_t*)mbPsramAlloc(MENU_OVERRIDE_SIZE);
        }
        if (s_overrideTracks) {
            if (f.read(s_overrideTracks, MENU_OVERRIDE_SIZE) == MENU_OVERRIDE_SIZE) {
                s_hasOverride = true;
            }
        }
    }
    f.close();
#endif
}

static void installVirtualDrives() {
    const char* vlabel = s_testAgentArmed ? "[Test Agent]" : "[Boot Menu]";
    for (int s = 0; s < MAX_DRIVE_SLOTS; s++) {
        mbCloseSlot(s);
        DiskImageMetadata* m = diskMetadataPointers[s];
        m->driveIndex = (uint32_t)s;
        m->diskInserted = false;
        m->virtualMenu = false;
        m->readOnly = false;
#if defined(BOARD_S3CAM)
        m->imageReadOnly = false;
        m->userWriteProtect = false;
#endif
    }

    // Slot 0: Virtual Disk II menu/agent disk (36 tracks, DOS 3.3 sector order, volume 254)
    DiskImageMetadata* d1 = diskMetadataPointers[0];
    d1->driveIndex = 0;
    d1->driveType = DriveDiskII;
    d1->systemType = SystemAppleIIandIII;
    d1->imageType = RAW_DO;
    d1->volumeNumber = 254;
    d1->partitionStart = 0;
    d1->partitionSize = 36U * 16U * 256U;
    d1->imageSize = 36U * 16U * 256U;
    d1->readOnly = false;
#if defined(BOARD_S3CAM)
    d1->imageReadOnly = false;
    d1->userWriteProtect = false;
#endif
    d1->virtualMenu = true;
    d1->diskInserted = true;
    for (int t = 0; t < 160; t++) {
        d1->disk2TrackBitCounts[t] = DISK_II_TRACK_CELLS;
    }
    snprintf(driveFilenames[0], 1024, "%s", vlabel);

    // Slot 2 (SP_SLOT_BASE): Virtual SmartPort menu/agent unit (288 blocks).
    // The IIgs (mode 11) boots the menu from Disk II only by design,
    // And it gets no SmartPort menu unit, and S5D1/S5D2 stay empty.
    // The test agent keeps its SmartPort unit 1, the test rig numbers its
    // SmartPort jobs from it.
    if (s_testAgentArmed || configSettings.emulMode != ModeApple2gsUnified) {
        DiskImageMetadata* sp1 = diskMetadataPointers[SP_SLOT_BASE];
        sp1->driveIndex = SP_SLOT_BASE;
        sp1->driveType = DriveSmartPortHD;
        sp1->systemType = SystemAppleIIandIII;
        sp1->imageType = RAW;
        sp1->partitionStart = 0;
        sp1->partitionSize = MENU_SP_TOTAL_BLOCKS * 512U;
        sp1->imageSize = MENU_SP_TOTAL_BLOCKS * 512U;
        sp1->readOnly = false;
#if defined(BOARD_S3CAM)
        sp1->imageReadOnly = false;
        sp1->userWriteProtect = false;
#endif
        sp1->virtualMenu = true;
        sp1->diskInserted = true;
        snprintf(driveFilenames[SP_SLOT_BASE], 1024, "%s", vlabel);
    }

    getTrackParams(0)->ejectRequested = EjectInvalidate;
    getTrackParams(1)->ejectRequested = EjectInvalidate;
#if ENABLE_SONY
    if (activeSlotCount() > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            getTrackParams(SONY_SLOT_BASE + i)->ejectRequested = EjectInvalidate;
        }
    }
#endif
}

// What each slot is meant to hold, from the saved config
static void loadSavedSlots() {
    memset(s_pendingPaths, 0, sizeof(s_pendingPaths));
    memset(s_pendingWp, 0, sizeof(s_pendingWp));

    for (int i = 0; i < 2; i++) {
        if (diskAssignments.disk2PathStatus[i] == 0 && diskAssignments.disk2ImagePaths[i][0]) {
            snprintf(s_pendingPaths[i], sizeof(s_pendingPaths[i]), "%s", diskAssignments.disk2ImagePaths[i]);
        }
#if defined(BOARD_S3CAM)
        s_pendingWp[i] = diskAssignments.disk2Wp[i];
#endif
    }
    for (int i = 0; i < SP_MAX_UNITS && (SP_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
        if (diskAssignments.spHdPathStatus[i] == 0 && diskAssignments.spHdImagePaths[i][0]) {
            snprintf(s_pendingPaths[SP_SLOT_BASE + i], sizeof(s_pendingPaths[SP_SLOT_BASE + i]), "%s", diskAssignments.spHdImagePaths[i]);
        }
#if defined(BOARD_S3CAM)
        s_pendingWp[SP_SLOT_BASE + i] = diskAssignments.spHdWp[i];
#endif
    }
    s_configDirty = false;
#if ENABLE_SONY
    if (activeSlotCount() > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            if (diskAssignments.sony35PathStatus[i] == 0 && diskAssignments.sony35ImagePaths[i][0]) {
                snprintf(s_pendingPaths[SONY_SLOT_BASE + i], sizeof(s_pendingPaths[SONY_SLOT_BASE + i]), "%s", diskAssignments.sony35ImagePaths[i]);
            }
            s_pendingWp[SONY_SLOT_BASE + i] = diskAssignments.sony35Wp[i];
        }
    }
#endif
}

void menuArmVirtualDisks(bool holdButton) {
    loadSavedSlots();
#if defined(BOARD_S3CAM)
    s_pendingAutoBootSec = diskAssignments.autoBootTimeoutSec;
#else
    s_pendingAutoBootSec = 5;
#endif
    s_holdButton = holdButton;
    s_bootCommitPending = false;
    s_bootReplyRead = false;
    s_lastCmdValid = false;
    s_menuActive = true;
    s_testAgentArmed = false;
    s_testSlotsMounted = false;
    s_dirCount = 0;
    s_dirScanned = false;
    s_configDirty = false;
    snprintf(s_currentDir, sizeof(s_currentDir), "/");
    memset(s_replyBuf, 0, sizeof(s_replyBuf));

    loadOverrideMenuImage();
    // Runs at power-on before initDone, so the hold is granted at once
    if (menuHoldBegin(false)) {
        installVirtualDrives();
        menuHoldEnd();
    }
}

// Returns false (nothing changed) when Core 1 did not park in time or a real image still has
// unwritten track data. Flush first (EjectFlush), then call this.
bool menuReArmVirtualDisks() {
    // SD reads before the hold, so Core 1 is parked only for the slot swap
    loadOverrideMenuImage();
    scanCurrentDirectory();
    if (!menuHoldBegin(true)) {
        return false;
    }
    s_bootCommitPending = false;
    s_bootReplyRead = false;
    s_lastCmdValid = false;
    s_menuActive = true;
    // The test jobs put their own images in the slots. Do not let the menu save those
    if (s_testAgentArmed) loadSavedSlots();
    s_testAgentArmed = false;
    s_testSlotsMounted = false;
    // A stale reply from the last session must not be served.
    memset(s_replyBuf, 0, sizeof(s_replyBuf));
    installVirtualDrives();
    menuHoldEnd();
    return true;
}

bool menuIsMenuActive() {
    return s_menuActive;
}

bool menuIsBootCommitPending() {
    return s_bootCommitPending;
}

static uint8_t computeActiveSlotMask() {
    uint8_t mask = 0;
    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s_pendingPaths[s][0]) mask |= (uint8_t)(1U << s);
    }
    return mask;
}

// Asks Core 1 to write back the unwritten tracks of the real images. An idle host never steps, so
// without this a boot after a 3.5" write in the test agent would be retried for ever
static void requestFlush() {
#if defined(BOARD_S3CAM)
    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s >= SP_SLOT_BASE && s < SONY_SLOT_BASE) continue;
        if (!diskMetadataPointers[s]->diskInserted || diskMetadataPointers[s]->virtualMenu) continue;
        volatile uint32_t* req = (volatile uint32_t*)&getTrackParams((uint32_t)s)->ejectRequested;
        __sync_bool_compare_and_swap(req, (uint32_t)EjectNone, (uint32_t)EjectFlush);
    }
#endif
}

// Returns false when the commit did not happen (Core 1 did not park in time, or a drive eject or
// flush is still running): nothing changed, a pending boot stays pending and is retried.
bool menuCommitBootMounts() {
    uint32_t startMs = mbMillis();
    if (mbEjectInFlight()) return false; // retried later, before Core 1 is held at all
    g_menuCommitBusy = true;
    // Core 1 parks (no SD op, no buffer or metadata access) while the slots
    // are closed and reopened. On a timeout nothing changes.
    // A real image with unwritten track data blocks it too (the swap would drop that data):
    // Core 1 writes it back once released, and the commit is retried.
    if (!menuHoldBegin(true)) {
        g_menuCommitBusy = false;
        // 0 = start, 1 = done, 2 = skipped (Core 1 busy or unwritten track data)
        busLogPushC0(BUS_EVT_BOOT_COMMIT, 2, 0, computeActiveSlotMask(), mbMillis() - startMs);
        if (!mbDrivesClean()) requestFlush();
        return false;
    }
    s_bootCommitPending = false;
    s_bootReplyRead = false;
    s_lastCmdValid = false;
    s_menuActive = false;
    s_testAgentArmed = false;
    s_testSlotsMounted = false;

    busLogPushC0(BUS_EVT_BOOT_COMMIT, 0, 0, computeActiveSlotMask(), 0);

    for (int s = 0; s < MAX_DRIVE_SLOTS; s++) {
        mbCloseSlot(s);
        DiskImageMetadata* m = diskMetadataPointers[s];
        m->driveIndex = (uint32_t)s;
        m->diskInserted = false;
        m->virtualMenu = false;
        m->readOnly = false;
#if defined(BOARD_S3CAM)
        m->imageReadOnly = false;
        m->userWriteProtect = false;
#endif
    }

    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s_pendingPaths[s][0]) {
            if (!mbOpenSlot(s, s_pendingPaths[s], s_pendingWp[s])) {
                s_pendingPaths[s][0] = '\0';
                s_pendingWp[s] = false;
                s_configDirty = true;
            }
        }
    }

    if (s_configDirty) {
        syncConfigFromPending();
    }
    getTrackParams(0)->ejectRequested = EjectInvalidate;
    getTrackParams(1)->ejectRequested = EjectInvalidate;
#if ENABLE_SONY
    if (limit > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            getTrackParams(SONY_SLOT_BASE + i)->ejectRequested = EjectInvalidate;
        }
    }
#endif
    // The host has read none of these images yet (it only ran the menu), so
    // nothing it saw was swapped: no "disk switched" from this commit
    mbAcceptCommit(limit);
    menuHoldEnd();
    busLogPushC0(BUS_EVT_BOOT_COMMIT, 1, 0, computeActiveSlotMask(), mbMillis() - startMs);
    g_menuCommitBusy = false;
    return true;
}

bool menuIsBootReplyRead() {
    return s_bootCommitPending && s_bootReplyRead;
}

void menuPollBootCommit(volatile SdTaskInterface* sdTaskInterface, TrackParams* d1Params) {
    if (!s_bootCommitPending || !sdTaskInterface) return;
    uint32_t now = mbMillis();

    // Commit only after the host has the CMD_BOOT reply. SmartPort:
    // the host read block 280. Disk II: track 35 was served after CMD_BOOT,
    // then D1 went idle or 1500 ms passed. The first host read of a real
    // track or block commits at once (SDTask.cpp). No blind timer: a menu
    // that missed the reply sends another command, which cancels the boot.
    bool d1MotorOn = d1Params ? d1Params->motorOn : false;
    if (d1MotorOn) {
        s_d1MotorWasOn = true;
        s_d1MotorOffMs = now;
    }
    if (!s_bootReplyRead || !sdTaskInterface->finished) return;

    bool tryNow = (!d1MotorOn && s_d1MotorWasOn && (now - s_d1MotorOffMs) >= 50U);
    uint32_t settleMs = s_lastMailboxViaSp ? 50U : 1500U;
    if (!tryNow && (now - s_bootReplyReadMs) >= settleMs) {
        tryNow = true;
    }
    if (tryNow && !menuCommitBootMounts()) {
        // Not committed (Core 1 busy, or an eject still running): wait a settle time, then retry
        s_d1MotorWasOn = false;
        s_bootReplyReadMs = mbMillis();
    }
}

static uint8_t calcXor(const uint8_t* buf, size_t len) {
    uint8_t x = 0;
    for (size_t i = 0; i < len; i++) x ^= buf[i];
    return x;
}

uint16_t menuCrc16Ccitt(const uint8_t* data, size_t len, uint16_t init) {
    uint16_t crc = init;
    if (!data) return crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline uint8_t expectedTestByte(uint32_t seed, uint16_t relUnit, uint16_t byteOff) {
    uint8_t page = (uint8_t)((byteOff >> 8) & 1U);
    uint8_t lo = (uint8_t)(byteOff & 0xFFU);
    return (uint8_t)(((seed + relUnit + page) & 0xFFU) ^
                     ((lo + ((seed >> 8) & 0xFFU)) & 0xFFU) ^
                     ((seed >> 16) & 0xFFU));
}

static bool isSafeTestPath(const char* path) {
    return path && strncmp(path, "/test/", 6) == 0 && strstr(path, "..") == nullptr;
}

static void mountTestNonMailboxSlots() {
    if (s_testSlotsMounted) return;
    if (!menuHoldBegin(false)) return; // Core 1 busy: the next TEST_NEXT tries again
    int mbSlot = s_testViaSmartPort ? SP_SLOT_BASE : 0;
    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s == mbSlot) continue;
        mbCloseSlot(s);
        if (s_pendingPaths[s][0]) {
            mbOpenSlot(s, s_pendingPaths[s], s_pendingWp[s]);
        }
    }
    if (mbSlot != 0) getTrackParams(0)->ejectRequested = EjectInvalidate;
    getTrackParams(1)->ejectRequested = EjectInvalidate;
#if ENABLE_SONY
    if (limit > SONY_SLOT_BASE) {
        for (int i = 0; i < SONY_MAX_DRIVES && (SONY_SLOT_BASE + i) < MAX_DRIVE_SLOTS; i++) {
            getTrackParams(SONY_SLOT_BASE + i)->ejectRequested = EjectInvalidate;
        }
    }
#endif
    s_testSlotsMounted = true;
    menuHoldEnd();
}

static bool verifyTestImageRangeOnSd(
    int slot,
    const char* explicitPath,
    uint32_t dataByteOffset,
    uint32_t unitSize,
    uint16_t unitCount,
    bool verifyPattern,
    uint32_t seed,
    uint16_t* outCrc,
    uint16_t* outBadIdx) {
    const char* path = (explicitPath && explicitPath[0]) ? explicitPath
                       : ((slot >= 0 && slot < MAX_DRIVE_SLOTS && driveFilenames[slot][0] && driveFilenames[slot][0] == '/')
                              ? driveFilenames[slot]
                              : ((slot >= 0 && slot < MAX_DRIVE_SLOTS) ? s_pendingPaths[slot] : ""));
    if (!path || path[0] != '/') return false;

    uint8_t hdr[84];
    uint32_t fileSize = 0;
    uint32_t dataBase = 0;

#ifdef MENU_MAILBOX_HOST_TEST
    char hostPath[1280];
    snprintf(hostPath, sizeof(hostPath), "%.*s%.*s", 511, s_hostRoot, 760, path);
    FILE* fp = fopen(hostPath, "rb");
    if (!fp) return false;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    if (sz < 0) {
        fclose(fp);
        return false;
    }
    fileSize = (uint32_t)sz;
    fseek(fp, 0, SEEK_SET);
    size_t hdrRead = fread(hdr, 1, sizeof(hdr), fp);
#else
    File32 f;
    if (!f.open(path, O_RDONLY) || f.isDir()) {
        if (f.isOpen()) f.close();
        return false;
    }
    fileSize = (uint32_t)f.fileSize();
    int hdrRead = f.read(hdr, sizeof(hdr));
    if (hdrRead < 0) hdrRead = 0;
#endif

    if (hdrRead >= 64 && memcmp(hdr, "2IMG", 4) == 0) {
        dataBase = (uint32_t)hdr[24] | ((uint32_t)hdr[25] << 8) | ((uint32_t)hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
    } else if (hdrRead >= 84 && hdr[82] == 0x01 && hdr[83] == 0x00 &&
               (endsWithNoCase(path, ".dc42") || endsWithNoCase(path, ".img"))) {
        dataBase = 84U;
    }

    uint64_t startAbs = (uint64_t)dataBase + (uint64_t)dataByteOffset;
    uint64_t totalLen = (uint64_t)unitCount * (uint64_t)unitSize;
    if (unitSize == 0 || unitSize > 512U || startAbs + totalLen > (uint64_t)fileSize) {
#ifdef MENU_MAILBOX_HOST_TEST
        fclose(fp);
#else
        f.close();
#endif
        return false;
    }

    uint16_t crc = 0xFFFFU;
    uint16_t badIdx = 0xFFFFU;
    uint8_t secBuf[512];
#ifdef MENU_MAILBOX_HOST_TEST
    fseek(fp, (long)startAbs, SEEK_SET);
#else
    if (!f.seekSet((uint64_t)startAbs)) {
        f.close();
        return false;
    }
#endif

    for (uint16_t u = 0; u < unitCount; u++) {
#ifdef MENU_MAILBOX_HOST_TEST
        if (fread(secBuf, 1, unitSize, fp) != unitSize) {
            fclose(fp);
            return false;
        }
#else
        if (f.read(secBuf, unitSize) != (int)unitSize) {
            f.close();
            return false;
        }
#endif
        crc = menuCrc16Ccitt(secBuf, unitSize, crc);
        if (verifyPattern && badIdx == 0xFFFFU) {
            for (uint16_t b = 0; b < (uint16_t)unitSize; b++) {
                if (secBuf[b] != expectedTestByte(seed, u, b)) {
                    badIdx = u;
                    break;
                }
            }
        }
    }

#ifdef MENU_MAILBOX_HOST_TEST
    fclose(fp);
#else
    f.close();
#endif
    if (outCrc) *outCrc = crc;
    if (outBadIdx) *outBadIdx = badIdx;
    return true;
}

static uint16_t buildStatusFlags() {
    uint16_t f = 0;
    if (mbIsSdPresent()) f |= MENU_FLAG_SD_PRESENT;
    char ip[16];
    if (mbIsWifiConnected(ip, sizeof(ip))) f |= MENU_FLAG_WIFI_UP;
#if !ENABLE_MAC_LISA
    f |= MENU_FLAG_SP_ACTIVE;
#else
    if (s_menuActive) f |= MENU_FLAG_SP_ACTIVE;
#endif
    if (s_testAgentArmed) f |= MENU_FLAG_TEST_AGENT;
#if defined(BOARD_S3CAM)
    if (diskAssignments.menuUpper) f |= MENU_FLAG_UPPER;
#endif
    return f;
}

static uint8_t computeWpMask() {
    uint8_t mask = 0;
    int limit = activeSlotCount();
    for (int s = 0; s < limit; s++) {
        if (s_pendingPaths[s][0] && s_pendingWp[s]) mask |= (uint8_t)(1U << s);
    }
    return mask;
}

static void finalizeReply(uint8_t* reply, uint8_t seq, uint8_t status, uint8_t sectorCount, uint16_t pageItems) {
    if (sectorCount < 1) sectorCount = 1;
    if (sectorCount > 16) sectorCount = 16;
    reply[0] = 'E';
    reply[1] = 'S';
    reply[2] = 'F';
    reply[3] = 'R';
    reply[4] = MENU_PROTO_VERSION;
    reply[5] = seq;
    reply[6] = status;
    reply[7] = sectorCount;
    reply[8] = (uint8_t)(s_dirCount & 0xFF);
    reply[9] = (uint8_t)((s_dirCount >> 8) & 0xFF);
    reply[10] = (uint8_t)(pageItems & 0xFF);
    reply[11] = (uint8_t)((pageItems >> 8) & 0xFF);
    uint16_t flags = buildStatusFlags();
    reply[12] = (uint8_t)(flags & 0xFF);
    reply[13] = (uint8_t)((flags >> 8) & 0xFF);
    reply[14] = 0;
    reply[15] = calcXor(reply, 15);
    size_t totalBytes = (size_t)sectorCount * 256U;
    reply[totalBytes - 1] = calcXor(reply + 16, totalBytes - 17U);
}

static void menuProcessCommandPacketInner(const uint8_t* cmd256, uint8_t* reply4096) {
    memset(reply4096, 0, 4096);
    if (!cmd256) {
        finalizeReply(reply4096, 0, MENU_ERR_BAD_PACKET, 1, 0);
        return;
    }

    uint8_t seq = cmd256[5];
    if (cmd256[0] != 'E' || cmd256[1] != 'S' || cmd256[2] != 'F' || cmd256[3] != 'M' ||
        cmd256[4] != MENU_PROTO_VERSION || seq == 0 ||
        calcXor(cmd256, 255) != cmd256[255]) {
        finalizeReply(reply4096, seq, MENU_ERR_BAD_PACKET, 1, 0);
        return;
    }

    uint8_t opcode = cmd256[6];
    uint8_t arg0 = cmd256[7];
    uint16_t arg1 = (uint16_t)cmd256[8] | ((uint16_t)cmd256[9] << 8);
    uint16_t payloadLen = (uint16_t)cmd256[10] | ((uint16_t)cmd256[11] << 8);
    if (payloadLen > 243U) {
        finalizeReply(reply4096, seq, MENU_ERR_BAD_PACKET, 1, 0);
        return;
    }

    char payloadStr[244];
    memcpy(payloadStr, cmd256 + 12, payloadLen);
    payloadStr[payloadLen] = '\0';

    int slotCount = activeSlotCount();

    // Any other command after CMD_BOOT means the menu is still
    // running (it missed the reply), so the boot did not happen.
    if (s_bootCommitPending && opcode != MENU_CMD_BOOT) {
        s_bootCommitPending = false;
        s_bootReplyRead = false;
    }

    switch (opcode) {
        case MENU_CMD_STATUS: {
            menuEnsureDirScanned();
            snprintf((char*)(reply4096 + 16), 8, "%s", FIRMWARE_VERSION);
            reply4096[24] = s_pendingAutoBootSec;
            reply4096[25] = s_holdButton ? 1 : 0;
            uint8_t bootMask = 0;
            if (s_pendingPaths[0][0]) bootMask |= 0x01;
            if (s_pendingPaths[SP_SLOT_BASE][0]) bootMask |= 0x04;
            if (slotCount > SONY_SLOT_BASE && s_pendingPaths[SONY_SLOT_BASE][0]) bootMask |= 0x08;
            reply4096[26] = bootMask;
            reply4096[27] = computeActiveSlotMask();
            reply4096[28] = computeWpMask();
            reply4096[29] = (uint8_t)slotCount;
            // REM marker, one bit per slot index: a SmartPort slot holding a floppy-size
            // image (removable unit). Empty units are removable too, but show no marker.
            uint8_t remMask = 0;
            for (int i = 0; i < SP_MAX_UNITS && SP_SLOT_BASE + i < 8 && SP_SLOT_BASE + i < slotCount; i++) {
                if (pendingSpImageIsFloppy(SP_SLOT_BASE + i)) remMask |= (uint8_t)(1U << (SP_SLOT_BASE + i));
            }
            reply4096[MENU_STATUS_REM_MASK] = remMask;
            char ip[16];
            mbIsWifiConnected(ip, sizeof(ip));
            copyBounded((char*)(reply4096 + 30), 16, ip);
            formatDisplay(s_currentDir, (char*)(reply4096 + 46), 63, nullptr);
            for (int s = 0; s < slotCount && s < 8; s++) {
                basenameFromPath(s_pendingPaths[s], (char*)(reply4096 + 128 + s * 40), 39);
            }
            finalizeReply(reply4096, seq, MENU_OK, 2, 0);
            break;
        }
        case MENU_CMD_CHDIR: {
            if (payloadLen > 0 && strcmp(payloadStr, "/") == 0) {
                copyBounded(s_currentDir, sizeof(s_currentDir), "/");
            } else if (payloadLen > 0 && strcmp(payloadStr, "..") == 0) {
                char* slash = strrchr(s_currentDir, '/');
                if (!slash || slash == s_currentDir) {
                    copyBounded(s_currentDir, sizeof(s_currentDir), "/");
                } else {
                    *slash = '\0';
                }
            } else if (payloadLen == 0) {
                menuEnsureDirScanned();
                if (arg1 >= s_dirCount) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_INDEX, 1, 0);
                    return;
                }
                if ((s_dirEntries[arg1].flags & MENU_ITEM_DIR) == 0) {
                    finalizeReply(reply4096, seq, MENU_ERR_NOT_DIR, 1, 0);
                    return;
                }
                char nextDir[sizeof(s_currentDir)];
                if (!buildFullChildPath(s_dirEntries[arg1].rawName, nextDir, sizeof(nextDir))) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                    return;
                }
                copyBounded(s_currentDir, sizeof(s_currentDir), nextDir);
            } else {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                return;
            }
            scanCurrentDirectory();
            // Printable bytes only (case kept).
            formatDisplay(s_currentDir, (char*)(reply4096 + 16), 63, nullptr);
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_LIST_PAGE: {
            menuEnsureDirScanned();
            uint16_t pageSize = (uint16_t)(18 - slotCount);
            if (pageSize > MENU_PAGE_SIZE) pageSize = MENU_PAGE_SIZE;
            uint16_t startIdx = arg1;
            uint16_t count = 0;
            if (startIdx < s_dirCount) {
                uint16_t avail = (uint16_t)(s_dirCount - startIdx);
                count = (avail > pageSize) ? pageSize : avail;
            }
            for (uint16_t i = 0; i < count; i++) {
                const MenuDirEntry& ent = s_dirEntries[startIdx + i];
                uint8_t* rec = reply4096 + 16 + i * MENU_ENTRY_REC_SIZE;
                rec[0] = ent.flags;
                rec[1] = ent.nameLen;
                memcpy(rec + 2, ent.dispName, ent.nameLen);
            }
            size_t endOff = 16U + (size_t)count * MENU_ENTRY_REC_SIZE;
            uint8_t sectors = (endOff + 1U > 256U) ? 2 : 1;
            finalizeReply(reply4096, seq, MENU_OK, sectors, count);
            break;
        }
        case MENU_CMD_MOUNT: {
            if (arg0 >= (uint8_t)slotCount) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_SLOT, 1, 0);
                return;
            }
            char targetPath[1024];
            if (payloadLen > 0) {
                // A path from the host has no "." or ".." parts and no
                // empty parts, so the same image can not hide behind a second spelling
                if (!isPlainAbsPath(payloadStr)) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                    return;
                }
                snprintf(targetPath, sizeof(targetPath), "%s", payloadStr);
            } else {
                menuEnsureDirScanned();
                if (arg1 >= s_dirCount) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_INDEX, 1, 0);
                    return;
                }
                if (s_dirEntries[arg1].flags & MENU_ITEM_DIR) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_FORMAT, 1, 0);
                    return;
                }
                if (!buildFullChildPath(s_dirEntries[arg1].rawName, targetPath, sizeof(targetPath))) {
                    finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                    return;
                }
            }
            // One image in one slot only, as the Web UI enforces
            // (isPathMounted). Two slots on one file are two writers with their own caches
            // (a Disk II or 3.5" track buffer, the host's own volume cache per unit).
            if (pathPendingInOtherSlot(arg0, targetPath, slotCount)) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                return;
            }
            bool openFailed = false;
            if (!validateTargetFileForSlot(arg0, targetPath, nullptr, &openFailed)) {
                finalizeReply(reply4096, seq, openFailed ? MENU_ERR_OPEN_FAILED : MENU_ERR_BAD_FORMAT, 1, 0);
                return;
            }
            // 2.1.13: the boot commit could mount it writable while a web download reads it,
            // as the Web UI's own mount refuses
            if (mbIsBeingDownloaded(targetPath)) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                return;
            }
            snprintf(s_pendingPaths[arg0], sizeof(s_pendingPaths[arg0]), "%s", targetPath);
            syncConfigFromPending();
            reply4096[16] = arg0;
            reply4096[17] = computeActiveSlotMask();
            reply4096[18] = computeWpMask();
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_EJECT: {
            if (arg0 >= (uint8_t)slotCount) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_SLOT, 1, 0);
                return;
            }
            s_pendingPaths[arg0][0] = '\0';
            s_pendingWp[arg0] = false;
            syncConfigFromPending();
            reply4096[16] = arg0;
            reply4096[17] = computeActiveSlotMask();
            reply4096[18] = computeWpMask();
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_TOGGLE_WP: {
            if (arg0 >= (uint8_t)slotCount) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_SLOT, 1, 0);
                return;
            }
            // 2.1.13: write protect stays on while a web download reads the slot's image
            if (s_pendingWp[arg0] && s_pendingPaths[arg0][0] && mbIsBeingDownloaded(s_pendingPaths[arg0])) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                return;
            }
            s_pendingWp[arg0] = !s_pendingWp[arg0];
            syncConfigFromPending();
            reply4096[16] = s_pendingWp[arg0] ? 1 : 0;
            reply4096[17] = computeActiveSlotMask();
            reply4096[18] = computeWpMask();
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_BOOT: {
            s_bootCommitPending = true;
            s_bootCommitMs = mbMillis();
            s_bootReplyRead = false;
            s_d1MotorWasOn = false;
            s_d1MotorOffMs = s_bootCommitMs;
            reply4096[16] = arg0;
            reply4096[17] = computeActiveSlotMask();
            reply4096[18] = computeWpMask();
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_SAVE_PREFS: {
            if (arg0 != 0 && arg0 != 3 && arg0 != 5 && arg0 != 10) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_ARG, 1, 0);
                return;
            }
            s_pendingAutoBootSec = arg0;
            syncConfigFromPending();
            reply4096[16] = s_pendingAutoBootSec;
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_TEST_NEXT: {
            if (!s_testAgentArmed) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_OPCODE, 1, 0);
                return;
            }
            s_testViaSmartPort = s_lastMailboxViaSp;
            if (!s_testSlotsMounted) {
                mountTestNonMailboxSlots();
            }
            if (s_testHasPendingJob && s_testState.busy) {
                s_testHasPendingJob = false;
                uint16_t jid = s_testState.jobId;
                reply4096[16] = (uint8_t)(jid & 0xFF);
                reply4096[17] = (uint8_t)((jid >> 8) & 0xFF);
                reply4096[18] = s_testActiveJob.op;
                reply4096[19] = s_testActiveJob.unit;
                reply4096[20] = (uint8_t)(s_testActiveJob.startLba & 0xFF);
                reply4096[21] = (uint8_t)((s_testActiveJob.startLba >> 8) & 0xFF);
                reply4096[22] = (uint8_t)((s_testActiveJob.startLba >> 16) & 0xFF);
                reply4096[23] = (uint8_t)((s_testActiveJob.startLba >> 24) & 0xFF);
                reply4096[24] = (uint8_t)(s_testActiveJob.count & 0xFF);
                reply4096[25] = (uint8_t)((s_testActiveJob.count >> 8) & 0xFF);
                reply4096[26] = (uint8_t)(s_testActiveJob.seed & 0xFF);
                reply4096[27] = (uint8_t)((s_testActiveJob.seed >> 8) & 0xFF);
                reply4096[28] = (uint8_t)((s_testActiveJob.seed >> 16) & 0xFF);
                reply4096[29] = (uint8_t)((s_testActiveJob.seed >> 24) & 0xFF);
                reply4096[30] = s_testActiveJob.slot;
                reply4096[31] = s_testActiveJob.flags;
            } else {
                reply4096[16] = 0;
                reply4096[17] = 0;
                reply4096[18] = TEST_OP_IDLE;
            }
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        case MENU_CMD_TEST_RESULT: {
            if (!s_testAgentArmed) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_OPCODE, 1, 0);
                return;
            }
            if (payloadLen < 20) {
                finalizeReply(reply4096, seq, MENU_ERR_BAD_PACKET, 1, 0);
                return;
            }
            const uint8_t* p = (const uint8_t*)payloadStr;
            s_testState.busy = false;
            s_testState.done = true;
            s_testState.jobId = arg1;
            s_testState.agentStatus = arg0;
            s_testState.op = p[0];
            s_testState.unit = p[1];
            s_testState.slot = s_testActiveJob.slot;
            s_testState.errorCount = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
            s_testState.blocksDone = (uint32_t)p[4] | ((uint32_t)p[5] << 8) |
                                     ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
            s_testState.vblTicks = (uint32_t)p[8] | ((uint32_t)p[9] << 8) |
                                   ((uint32_t)p[10] << 16) | ((uint32_t)p[11] << 24);
            s_testState.agentCrc16 = (uint16_t)p[12] | ((uint16_t)p[13] << 8);
            s_testState.firstBadIdx = (uint16_t)p[14] | ((uint16_t)p[15] << 8);
            s_testState.detail = (uint32_t)p[16] | ((uint32_t)p[17] << 8) |
                                 ((uint32_t)p[18] << 16) | ((uint32_t)p[19] << 24);
            uint16_t extraBytes = (uint16_t)(payloadLen - 20U);
            if (extraBytes > sizeof(s_testState.extra)) extraBytes = sizeof(s_testState.extra);
            s_testState.extraLen = extraBytes;
            if (extraBytes > 0) {
                memcpy(s_testState.extra, cmd256 + 12 + 20, extraBytes);
            }

            s_testState.sdCrc16 = 0;
            s_testState.sdVerified = false;
            s_testState.crcMatch = false;
            if (s_testState.op == TEST_OP_SP_READ || s_testState.op == TEST_OP_SP_WRITE) {
                uint16_t sdCrc = 0;
                uint16_t badIdx = 0xFFFFU;
                bool isWr = (s_testState.op == TEST_OP_SP_WRITE);
                if (verifyTestImageRangeOnSd(s_testActiveJob.slot, s_testActiveJob.path,
                                             s_testActiveJob.startLba * 512U, 512U,
                                             s_testActiveJob.count, isWr, s_testActiveJob.seed,
                                             &sdCrc, &badIdx)) {
                    s_testState.sdVerified = true;
                    s_testState.sdCrc16 = sdCrc;
                    if (s_testState.agentStatus == 0 && s_testState.errorCount == 0 &&
                        (!isWr || badIdx == 0xFFFFU)) {
                        s_testState.crcMatch = (sdCrc == s_testState.agentCrc16);
                    }
                    if (isWr && badIdx != 0xFFFFU && s_testState.firstBadIdx == 0xFFFFU) {
                        s_testState.firstBadIdx = badIdx;
                    }
                }
            } else if (s_testState.op == TEST_OP_D525_READ || s_testState.op == TEST_OP_D525_WRITE) {
                uint16_t sdCrc = 0;
                uint16_t badIdx = 0xFFFFU;
                bool isWr = (s_testState.op == TEST_OP_D525_WRITE);
                if (verifyTestImageRangeOnSd(s_testActiveJob.slot, s_testActiveJob.path,
                                             s_testActiveJob.startLba * 4096U, 256U,
                                             s_testActiveJob.count, isWr, s_testActiveJob.seed,
                                             &sdCrc, &badIdx)) {
                    s_testState.sdVerified = true;
                    s_testState.sdCrc16 = sdCrc;
                    if (s_testState.agentStatus == 0 && s_testState.errorCount == 0 &&
                        (!isWr || badIdx == 0xFFFFU)) {
                        s_testState.crcMatch = (sdCrc == s_testState.agentCrc16);
                    }
                    if (isWr && badIdx != 0xFFFFU && s_testState.firstBadIdx == 0xFFFFU) {
                        s_testState.firstBadIdx = badIdx;
                    }
                }
            }
            reply4096[16] = s_testState.crcMatch ? 1 : 0;
            finalizeReply(reply4096, seq, MENU_OK, 1, 0);
            break;
        }
        default:
            finalizeReply(reply4096, seq, MENU_ERR_BAD_OPCODE, 1, 0);
            break;
    }
}

void menuProcessCommandPacket(const uint8_t* cmd256, uint8_t* reply4096) {
    menuProcessCommandPacketInner(cmd256, reply4096);
    if (cmd256) {
        uint16_t a1 = (uint16_t)cmd256[8] | ((uint16_t)cmd256[9] << 8);
        uint32_t packed = ((uint32_t)cmd256[5] << 16) | ((uint32_t)cmd256[7] << 8) | (uint32_t)reply4096[6];
        busLogPushC0(BUS_EVT_MENU_CMD, cmd256[6], 0, packed, a1);
    }
}

const uint8_t* menuGetReplyBuffer() {
    return s_replyBuf;
}

// Bus mailbox entry (Disk II track 34, SmartPort block 272). The stored reply
// in s_replyBuf is what the host reads next, so a dropped retry gets it again.
static void menuProcessMailboxWrite(const uint8_t* cmd256) {
    uint32_t now = mbMillis();
    if (s_lastCmdValid && (now - s_lastCmdMs) < 5000U && memcmp(cmd256, s_lastCmd, sizeof(s_lastCmd)) == 0) {
        return;
    }
    menuProcessCommandPacket(cmd256, s_replyBuf);
    memcpy(s_lastCmd, cmd256, sizeof(s_lastCmd));
    s_lastCmdValid = true;
    s_lastCmdMs = now;
}

void menuHandleDiskIIWriteTrack(const uint8_t* decoded4K) {
    if (!decoded4K) return;
    s_lastMailboxViaSp = false;
    menuProcessMailboxWrite(decoded4K);
}

bool menuServeDiskIITrack(uint8_t track, uint8_t* decoded4K) {
    if (!decoded4K) return false;
    uint32_t bootTracks = s_testAgentArmed ? TEST_AGENT_DISK2_TRACKS : MENU_DISK2_TRACKS;
    if (track < bootTracks) {
        const uint8_t* boot = s_testAgentArmed ? TEST_AGENT_DISK2_BOOT_SECTOR : MENU_DISK2_BOOT_SECTOR;
        const uint8_t* payload = s_testAgentArmed ? TEST_AGENT_SP_PAYLOAD : MENU_SP_PAYLOAD;
        const uint32_t payloadSectors = (s_testAgentArmed ? sizeof(TEST_AGENT_SP_PAYLOAD) : sizeof(MENU_SP_PAYLOAD)) / 256U;
        for (uint32_t phys = 0; phys < 16; phys++) {
            uint32_t sector = track * 16U + kDosPhysToLog[phys];
            uint8_t* out = decoded4K + phys * 256U;
            if (!s_testAgentArmed && s_hasOverride) {
                memcpy(out, s_overrideTracks + sector * 256U, 256);
            } else if (sector == 0) {
                memcpy(out, boot, 256);
            } else if (sector <= payloadSectors) {
                memcpy(out, payload + (sector - 1U) * 256U, 256);
            } else {
                memset(out, 0, 256);
            }
        }
        return true;
    }
    if (track == MENU_CMD_TRACK) {
        memset(decoded4K, 0, 4096);
        return true;
    }
    if (track == MENU_RSP_TRACK) {
        memcpy(decoded4K, s_replyBuf, 4096);
        if (s_bootCommitPending && !s_bootReplyRead) {
            s_bootReplyRead = true;     // served, the host reads it next
            s_bootReplyReadMs = mbMillis();
        }
        return true;
    }
    return false;
}

bool menuServeSmartPortBlock(uint32_t lba, uint8_t* block512) {
    if (!block512 || lba >= MENU_SP_TOTAL_BLOCKS) return false;
    if (lba == 0) {
        memcpy(block512, s_testAgentArmed ? TEST_AGENT_SP_BOOT_BLOCK : MENU_SP_BOOT_BLOCK, 512);
        return true;
    }
    if (lba >= 1 && lba <= 15) {
        uint32_t idx = lba - 1;
        uint32_t pBlocks = s_testAgentArmed ? TEST_AGENT_SP_PAYLOAD_BLOCKS : MENU_SP_PAYLOAD_BLOCKS;
        const uint8_t* pData = s_testAgentArmed ? TEST_AGENT_SP_PAYLOAD : MENU_SP_PAYLOAD;
        if (idx < pBlocks) {
            memcpy(block512, pData + idx * 512U, 512);
        } else {
            memset(block512, 0, 512);
        }
        return true;
    }
    if (lba >= MENU_SP_RSP_BLOCK_BASE && lba < MENU_SP_RSP_BLOCK_BASE + MENU_SP_RSP_BLOCKS) {
        uint32_t off = (lba - MENU_SP_RSP_BLOCK_BASE) * 512U;
        memcpy(block512, s_replyBuf + off, 512);
        if (s_bootCommitPending && lba == MENU_SP_RSP_BLOCK_BASE) {
            s_bootReplyRead = true;
            s_bootReplyReadMs = mbMillis();
        }
        return true;
    }
    memset(block512, 0, 512);
    return true;
}

bool menuHandleSmartPortWriteBlock(uint32_t lba, const uint8_t* block512) {
    if (!block512 || lba >= MENU_SP_TOTAL_BLOCKS) return false;
    if (lba == MENU_SP_CMD_BLOCK) {
        s_lastMailboxViaSp = true;
        menuProcessMailboxWrite(block512);
    }
    return true;
}

bool menuArmTestAgent(bool armed) {
    if (armed) {
        if (!menuHoldBegin(true)) {
            return false;
        }
        s_testAgentArmed = true;
        s_testSlotsMounted = false;
        s_testHasPendingJob = false;
        memset(&s_testActiveJob, 0, sizeof(s_testActiveJob));
        memset(&s_testState, 0, sizeof(s_testState));
        s_testState.armed = true;
        s_testState.firstBadIdx = 0xFFFFU;
        s_bootCommitPending = false;
        s_bootReplyRead = false;
        s_lastCmdValid = false;
        s_menuActive = true;
        installVirtualDrives();
        menuHoldEnd();
        return true;
    }
    // A refused swap leaves the agent armed, so a second disarm can work
    if (!menuReArmVirtualDisks()) return false;
    menuTestReset();
    return true;
}

bool menuIsTestAgentArmed() {
    return s_testAgentArmed;
}

void menuTestReset() {
    s_testAgentArmed = false;
    s_testSlotsMounted = false;
    s_testHasPendingJob = false;
    memset(&s_testPendingJob, 0, sizeof(s_testPendingJob));
    memset(&s_testActiveJob, 0, sizeof(s_testActiveJob));
    memset(&s_testState, 0, sizeof(s_testState));
    s_testState.firstBadIdx = 0xFFFFU;
}

// The image that is open in a slot now can differ from the one the slot is meant to hold
static bool openImageIsSafe(int slot, int mbSlot) {
    if (!s_testSlotsMounted || slot == mbSlot) return true;
    const DiskImageMetadata* m = diskMetadataPointers[slot];
    return !m->diskInserted || m->virtualMenu || isSafeTestPath(driveFilenames[slot]);
}

bool menuTestSubmitJob(const MenuTestJobRequest& req, uint16_t* outJobId, char* outErr, size_t outErrCap) {
    if (!s_testAgentArmed) {
        copyBounded(outErr, outErrCap, "Test agent not armed");
        return false;
    }
    if (s_testState.busy || s_testHasPendingJob) {
        copyBounded(outErr, outErrCap, "A test job is already running or pending");
        return false;
    }
    if (req.op < TEST_OP_PING || req.op > TEST_OP_BOOT) {
        copyBounded(outErr, outErrCap, "Invalid test opcode");
        return false;
    }

    int limit = activeSlotCount();
    bool hasPath = (req.path[0] != '\0');
    bool isWriteOp = (req.op == TEST_OP_SP_WRITE || req.op == TEST_OP_D525_WRITE ||
                      (req.op == TEST_OP_MIX && (req.flags & 0x01U) != 0U));
    if (isWriteOp) {
        if (hasPath) {
            if (!isSafeTestPath(req.path)) {
                copyBounded(outErr, outErrCap, "Write tests must target /test/");
                return false;
            }
        } else if (req.op == TEST_OP_MIX) {
            bool anySlotSafe = false;
            for (int s = 0; s < limit; s++) {
                if (s_pendingPaths[s][0]) {
                    if (!isSafeTestPath(s_pendingPaths[s])) {
                        copyBounded(outErr, outErrCap, "Write MIX requires all mounted slots under /test/");
                        return false;
                    }
                    anySlotSafe = true;
                }
            }
            if (!anySlotSafe) {
                copyBounded(outErr, outErrCap, "No /test/ images mounted for write MIX");
                return false;
            }
        } else {
            if (req.slot >= (uint8_t)limit || !isSafeTestPath(s_pendingPaths[req.slot])) {
                copyBounded(outErr, outErrCap, "Write tests must target /test/");
                return false;
            }
        }
        // The agent writes by host unit, and the host decides how units
        // map to slots (a IIgs ROM may number the 3.5" drives first). So every
        // mounted slot the write could reach must hold a /test/ image: D1 and D2
        // for a 5.25" write, SmartPort and 3.5" slots for a SmartPort write.
        // A MIX can reach all of them, with a path too.
        int mbSlot = s_testViaSmartPort ? SP_SLOT_BASE : 0;
        int first = (req.op == TEST_OP_SP_WRITE) ? SP_SLOT_BASE : 0;
        int last = (req.op == TEST_OP_D525_WRITE) ? SP_SLOT_BASE : limit;
        for (int s = first; s < last && s < limit; s++) {
            if (s == mbSlot) continue;
            bool isReopened = hasPath && s == (int)req.slot;
            const char* p = isReopened ? req.path : s_pendingPaths[s];
            if ((p[0] && !isSafeTestPath(p)) || (!isReopened && !openImageIsSafe(s, mbSlot))) {
                copyBounded(outErr, outErrCap, "Write tests need every slot the unit can reach under /test/");
                return false;
            }
        }
    }

    if (hasPath) {
        if (req.slot >= (uint8_t)limit) {
            copyBounded(outErr, outErrCap, "Invalid target slot");
            return false;
        }
        if (!validateTargetFileForSlot(req.slot, req.path, nullptr)) {
            copyBounded(outErr, outErrCap, "Target test image missing or incompatible");
            return false;
        }
        int mbSlot = s_testViaSmartPort ? SP_SLOT_BASE : 0;
        if (s_testSlotsMounted && (int)req.slot != mbSlot) {
            if (!menuHoldBegin(true)) {
                copyBounded(outErr, outErrCap, "Drive busy, try again");
                return false;
            }
            // Only now: after a refusal the old image is still open
            snprintf(s_pendingPaths[req.slot], sizeof(s_pendingPaths[req.slot]), "%s", req.path);
            s_pendingWp[req.slot] = false;
            mbCloseSlot(req.slot);
            bool opened = mbOpenSlot(req.slot, req.path, false);
            if (req.slot < SP_SLOT_BASE || req.slot >= SONY_SLOT_BASE) {
                getTrackParams(req.slot)->ejectRequested = EjectInvalidate;
            }
            menuHoldEnd();
            if (!opened) {
                copyBounded(outErr, outErrCap, "Failed to open target test image");
                return false;
            }
        } else {
            snprintf(s_pendingPaths[req.slot], sizeof(s_pendingPaths[req.slot]), "%s", req.path);
            s_pendingWp[req.slot] = false;
        }
    }

    uint16_t jid = s_testNextJobId++;
    if (s_testNextJobId == 0) s_testNextJobId = 1;
    s_testPendingJob = req;
    s_testActiveJob = req;
    s_testHasPendingJob = true;
    memset(&s_testState, 0, sizeof(s_testState));
    s_testState.armed = true;
    s_testState.busy = true;
    s_testState.done = false;
    s_testState.jobId = jid;
    s_testState.op = req.op;
    s_testState.unit = req.unit;
    s_testState.slot = req.slot;
    s_testState.firstBadIdx = 0xFFFFU;
    if (outJobId) *outJobId = jid;
    return true;
}

void menuTestGetState(MenuTestResultState* out) {
    if (!out) return;
    *out = s_testState;
    out->armed = s_testAgentArmed;
}

const char* menuGetCurrentDir() {
    return s_currentDir;
}

const char* menuGetPendingSlotPath(int slot) {
    if (slot < 0 || slot >= MAX_DRIVE_SLOTS) return "";
    return s_pendingPaths[slot];
}

bool menuGetPendingSlotWp(int slot) {
    if (slot < 0 || slot >= MAX_DRIVE_SLOTS) return false;
    return s_pendingWp[slot];
}

uint8_t menuGetAutoBootTimeoutSec() {
    return s_pendingAutoBootSec;
}

bool menuIsHoldButtonActive() {
    return s_holdButton;
}

void menuSyncSlotFromWeb(int slot, const char* path, bool wp) {
    if (slot < 0 || slot >= MAX_DRIVE_SLOTS) return;
    if (path) {
        snprintf(s_pendingPaths[slot], sizeof(s_pendingPaths[slot]), "%s", path);
    } else {
        s_pendingPaths[slot][0] = '\0';
    }
    s_pendingWp[slot] = wp;
}

void menuSetAutoBootTimeoutSec(uint8_t sec) {
    s_pendingAutoBootSec = sec;
}

// GPIO 21 / GPIO 0 short press. The caller flushes D1 and D2 first (EjectFlush). The swap runs
// with Core 1 parked, and is skipped (returns false, nothing changed) when Core 1 did not park in
// time or a drive buffer got new unwritten data after the flush. Parked Core 1 posts no SD op, an
// op it posted before parking runs on the old image, and the EjectInvalidate below drops any
// pending dispatch for the old image before Core 1 dispatches again.
bool menuCycleOrSwapDisks() {
    if (s_menuActive) return false;
    if (diskMetadataPointers[0]->virtualMenu || diskMetadataPointers[1]->virtualMenu) return false;

    if (diskMetadataPointers[1]->diskInserted && s_pendingPaths[1][0]) {
        if (!menuHoldBegin(true)) return false;
        char tmpPath[1024];
        snprintf(tmpPath, sizeof(tmpPath), "%s", s_pendingPaths[0]);
        snprintf(s_pendingPaths[0], sizeof(s_pendingPaths[0]), "%s", s_pendingPaths[1]);
        snprintf(s_pendingPaths[1], sizeof(s_pendingPaths[1]), "%s", tmpPath);
        bool tmpWp = s_pendingWp[0];
        s_pendingWp[0] = s_pendingWp[1];
        s_pendingWp[1] = tmpWp;
        for (int s = 0; s < 2; s++) {
            mbCloseSlot(s);
            if (s_pendingPaths[s][0]) {
                mbOpenSlot(s, s_pendingPaths[s], s_pendingWp[s]);
            }
            getTrackParams(s)->ejectRequested = EjectInvalidate;
        }
        menuHoldEnd();
        syncConfigFromPending();
        return true;
    }

    if (!s_pendingPaths[0][0]) return false;
    const char* curPath = s_pendingPaths[0];
    const char* lastSlash = strrchr(curPath, '/');
    char folder[256];
    char curName[192];
    if (!lastSlash || lastSlash == curPath) {
        snprintf(folder, sizeof(folder), "/");
        copyBounded(curName, sizeof(curName), curPath[0] == '/' ? (curPath + 1) : curPath);
    } else {
        size_t flen = (size_t)(lastSlash - curPath);
        if (flen >= sizeof(folder) || flen >= sizeof(s_currentDir)) return false;
        memcpy(folder, curPath, flen);
        folder[flen] = '\0';
        snprintf(curName, sizeof(curName), "%s", lastSlash + 1);
    }
    snprintf(s_currentDir, sizeof(s_currentDir), "%s", folder);
    scanCurrentDirectory();
    if (s_dirCount == 0) return false;

    int curIdx = -1;
    int firstDisk2 = -1;
    int nextDisk2 = -1;
    for (uint16_t i = 0; i < s_dirCount; i++) {
        if ((s_dirEntries[i].flags & MENU_ITEM_DISK2) == 0) continue;
        if (firstDisk2 < 0) firstDisk2 = (int)i;
        if (curIdx >= 0 && nextDisk2 < 0) nextDisk2 = (int)i;
        if (strCaseCmp(s_dirEntries[i].rawName, curName) == 0) curIdx = (int)i;
    }
    int pick = (nextDisk2 >= 0) ? nextDisk2 : firstDisk2;
    if (pick < 0 || pick == curIdx) return false;

    char nextPath[1024];
    if (!buildFullChildPath(s_dirEntries[pick].rawName, nextPath, sizeof(nextPath))) return false;
    if (!menuHoldBegin(true)) return false;
    snprintf(s_pendingPaths[0], sizeof(s_pendingPaths[0]), "%s", nextPath);
    s_pendingWp[0] = false;
    mbCloseSlot(0);
    mbOpenSlot(0, s_pendingPaths[0], s_pendingWp[0]);
    getTrackParams(0)->ejectRequested = EjectInvalidate;
    menuHoldEnd();
    syncConfigFromPending();
    return true;
}

#endif
