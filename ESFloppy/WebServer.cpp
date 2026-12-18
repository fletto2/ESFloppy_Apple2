#include "WebServer.h"

#if HAS_WIFI

#include <Arduino.h>
#include <stdarg.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <SdFat.h>
#if ENABLE_OLED_UI
#include <U8g2lib.h>
#endif
#include <unistd.h>
#include "esp_http_server.h"
#include "esp_rom_crc.h"
#include "configFileSD.h"
#include "diskLib.h"
#include "fwVersion.h"
#include "fwBoardMarker.h"
#include "SDTask.h"
#if ENABLE_OLED_UI
#include "ui.h"
#endif
#if !ENABLE_MAC_LISA
#include "BusDiag.h"
#include "MenuMailbox.h"
#endif
#include "WebUI.h"
#include "WebFonts.h"

extern SdFat32 SDCard;
#if USE_SDMMC
extern SdCardInterface* card;
#else
extern SdCard* card;
#endif
extern File32 disk[MAX_DRIVE_SLOTS];
extern DiskConfig diskAssignments;
extern ConfigSettings configSettings;
#if ENABLE_SONY
extern BufferStatus* sonyDualUiBufferStatus;
#endif
extern RTCStaging rtcStaging;
#if ENABLE_OLED_UI
extern U8G2_SH1106_128X64_NONAME_F_HW_I2C OLED;
#endif
extern DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS];
extern char driveFilenames[MAX_DRIVE_SLOTS][1024];

static SdTaskParams* s_params = nullptr;
static httpd_handle_t s_httpd = nullptr;
static QueueHandle_t s_jobQueue = nullptr;
static SemaphoreHandle_t s_statusMutex = nullptr;
#if ENABLE_OLED_UI
static portMUX_TYPE s_wsMux = portMUX_INITIALIZER_UNLOCKED;
#endif
static portMUX_TYPE s_jobMux = portMUX_INITIALIZER_UNLOCKED;

static bool s_wifiConnecting = false;
static bool s_wifiEnabled = false;
static bool s_mdnsStarted = false;
static uint32_t s_wifiDeadlineMs = 0;
static char s_bootBoardName[25] = "esfloppy";
static char s_wifiSsid[65] = {0};
static char s_wifiPass[65] = {0};
static volatile uint8_t s_lastDiscReason = 0;
static volatile bool s_discEventPending = false;
static volatile uint32_t s_lastDiscMs = 0;
static uint32_t s_lastWifiRetryMs = 0;
static bool s_pendingWifiLog = false;
static char s_pendingWifiReason[96] = {0};
static uint32_t s_lastWifiLogMs = 0;
static bool s_hasLoggedWifi = false;

static File32 s_uploadFile;
static bool s_uploadOpen = false;
static bool s_uploadInProgress = false;
static char s_uploadPath[512] = {0};
static char s_uploadDest[512] = {0};
static bool s_uploadOverwrite = false;

#if USE_SDMMC
bool sdCardPresent();
bool sdCardRemount();
#endif
static volatile bool s_sdLost = false;
static uint32_t s_sdCheckMs = 0;

struct UploadGuard {
    bool locked;
    UploadGuard() : locked(false) {
        taskENTER_CRITICAL(&s_jobMux);
        if (!s_uploadInProgress) {
            s_uploadInProgress = true;
            locked = true;
        }
        taskEXIT_CRITICAL(&s_jobMux);
    }
    ~UploadGuard() {
        if (locked) {
            taskENTER_CRITICAL(&s_jobMux);
            s_uploadInProgress = false;
            taskEXIT_CRITICAL(&s_jobMux);
        }
    }
};
static File32 s_dlFile;
static bool s_dlOpen = false;
static bool s_dlInProgress = false;

struct DownloadGuard {
    bool locked;
    DownloadGuard() : locked(false) {
        taskENTER_CRITICAL(&s_jobMux);
        if (!s_dlInProgress) {
            s_dlInProgress = true;
            locked = true;
        }
        taskEXIT_CRITICAL(&s_jobMux);
    }
    ~DownloadGuard() {
        if (locked) {
            taskENTER_CRITICAL(&s_jobMux);
            s_dlInProgress = false;
            taskEXIT_CRITICAL(&s_jobMux);
        }
    }
};
#if ENABLE_OLED_UI
static uint32_t s_lastWsPushMs = 0;
#endif

static SemaphoreHandle_t s_logMutex = nullptr;
static char* s_logBuf = nullptr;
static size_t s_logCap = 0;
static size_t s_logHead = 0;
static size_t s_logLen = 0;

static void initLogBuffer() {
    if (!s_logMutex) {
        s_logMutex = xSemaphoreCreateMutex();
    }
    if (s_logBuf) return;
    size_t cap = 16384;
    char* b = (char*)ps_malloc(cap);
    if (!b) {
        cap = 4096;
        b = (char*)malloc(cap);
    }
    if (b) {
        s_logBuf = b;
        s_logCap = cap;
        s_logHead = 0;
        s_logLen = 0;
    }
}

void webLogRaw(const char* msg) {
    if (!msg || !msg[0]) return;
    if (!s_logBuf) initLogBuffer();
    if (!s_logBuf || s_logCap == 0) return;
    size_t n = strlen(msg);
    if (!s_logMutex || xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
    for (size_t i = 0; i < n; i++) {
        s_logBuf[s_logHead] = msg[i];
        s_logHead = (s_logHead + 1) % s_logCap;
        if (s_logLen < s_logCap) {
            s_logLen++;
        }
    }
    xSemaphoreGive(s_logMutex);
}

void webLog(const char* fmt, ...) {
    char msg[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    char line[300];
    snprintf(line, sizeof(line), "[%lus] %s\n", (unsigned long)(millis() / 1000), msg);
    Serial.print(line);
    webLogRaw(line);
}

struct StatusSnapshot {
    uint32_t mode;
    bool drivesIdle;
    bool menuActive;
    uint8_t autoBootTimeoutSec;
    bool pin9IsD2;
    bool bootMenu;
    bool menuUpper;
    char boardName[25];
    bool inserted[MAX_DRIVE_SLOTS];
    bool writeProtect[MAX_DRIVE_SLOTS];
    bool imageReadOnly[MAX_DRIVE_SLOTS];
    char filename[MAX_DRIVE_SLOTS][512];
};
static StatusSnapshot s_statusSnap = {};

// Last host access per drive slot, stamped on Core 0 by the SD
// task (each track or block command) and by webServerPoll (Disk II motor).
// 0 means never. The Web UI polls every 3 s, so a drive shows as active for
// DRIVE_ACTIVE_HOLD_MS after its last access, long enough for one poll.
#define DRIVE_ACTIVE_HOLD_MS 3500U
#define DRIVE_ACTIVE_LOG_HOLD_MS 1000U
#define DRIVE_ACTIVE_LOG_GAP_MS 1000U
static volatile uint32_t s_driveAccessMs[MAX_DRIVE_SLOTS] = {0};
static volatile int s_lastAccessDrive = -1;
static int s_loggedActiveDrive = -1;
static uint32_t s_lastActiveLogMs = 0;

void webNoteDriveAccess(uint32_t drive) {
    if (drive >= MAX_DRIVE_SLOTS) return;
    s_driveAccessMs[drive] = millis() | 1U;
    s_lastAccessDrive = (int)drive;
}

static bool driveRecentlyActive(int drive, uint32_t holdMs, uint32_t nowMs) {
    if (drive < 0 || drive >= MAX_DRIVE_SLOTS) return false;
    uint32_t t = s_driveAccessMs[drive];
    return t != 0 && (nowMs - t) < holdMs;
}
#if ENABLE_OLED_UI
static uint8_t s_oledSnapshot[1024] = {0};
static uint8_t s_lastPushedFb[1024] = {0};
static volatile bool s_wsWorkPending = false;

#define MAX_WS_CLIENTS 4
static int s_wsFds[MAX_WS_CLIENTS] = {-1, -1, -1, -1};
#endif

enum WebJobType {
    JOB_LIST_DIR,
    JOB_MOUNT,
    JOB_EJECT,
    JOB_SET_WP,
    JOB_DELETE,
    JOB_RENAME,
    JOB_MKDIR,
    JOB_UPLOAD_BEGIN,
    JOB_UPLOAD_CHUNK,
    JOB_UPLOAD_END,
    JOB_DOWNLOAD_BEGIN,
    JOB_DOWNLOAD_CHUNK,
    JOB_DOWNLOAD_END,
    JOB_SAVE_WIFI,
    JOB_READ_WIFI,
    JOB_SAVE_SETTINGS,
    JOB_ARM_MENU,
    JOB_BUSLOG_LIST,
    JOB_TEST_ARM,
    JOB_TEST_JOB,
    JOB_TEST_RESULT
};

struct WebJob {
    WebJobType type;
    SemaphoreHandle_t doneSem;
    bool ok;
    bool abandoned;
    bool completed;
    bool removePartial;
    bool overwrite;
    bool flag;
    uint8_t pin9Set; // JOB_SAVE_SETTINGS: 0 no change, 1 set pin9d2=0, 2 set pin9d2=1
    uint8_t menuSet; // JOB_SAVE_SETTINGS: 0 no change, 1 set menu=0, 2 set menu=1
    uint8_t upperSet; // JOB_SAVE_SETTINGS: 0 no change, 1 set menuupper=0, 2 set menuupper=1
    char err[96];
    int drive;
    uint32_t totalSize;
    uint8_t* ownedData;
    size_t len;
    char path1[512];
    char path2[512];
#if !ENABLE_MAC_LISA
    MenuTestJobRequest testReq;
#endif
    String outJson;
    char* outBuf;
    size_t outLen;
};

static bool canonicalizePath(const char* in, char* out, size_t outSize) {
    if (!in || !in[0] || !out || outSize < 2) return false;
    size_t pos = 0;
    const char* p = in;
    while (*p) {
        while (*p == '/') p++;
        if (!*p) break;
        const char* segStart = p;
        while (*p && *p != '/') {
            unsigned char ch = (unsigned char)*p;
            if (ch < 0x20 || ch == '\\') return false;
            p++;
        }
        size_t segLen = (size_t)(p - segStart);
        if ((segLen == 1 && segStart[0] == '.') ||
            (segLen == 2 && segStart[0] == '.' && segStart[1] == '.')) {
            return false;
        }
        // SdFat drops leading spaces and trailing dots and spaces from a name, so "/a.dsk.",
        // "/a.dsk " and "/ a.dsk" all open "/a.dsk". A FAT name cannot hold them, so refuse them
        if (segStart[0] == ' ' || segStart[segLen - 1] == ' ' || segStart[segLen - 1] == '.') {
            return false;
        }
        if (pos + 1 + segLen >= outSize) return false;
        out[pos++] = '/';
        memcpy(out + pos, segStart, segLen);
        pos += segLen;
    }
    if (pos == 0) {
        out[pos++] = '/';
    }
    out[pos] = '\0';
    return true;
}

static inline bool isUnifiedApple2Mode(uint32_t mode) {
#if ENABLE_SONY
    return mode == ModeApple2Unified || mode == ModeApple2gsUnified;
#else
    return mode == ModeApple2Unified;
#endif
}

// The names the Drives tab shows (see the status JSON).
static void driveLabelFor(uint32_t mode, int d, char* buf, size_t cap) {
    if (isUnifiedApple2Mode(mode)) {
        if (d < SP_SLOT_BASE) snprintf(buf, cap, "S6D%d", d + 1);
        else if (d < SONY_SLOT_BASE) snprintf(buf, cap, "SP%d", (d - SP_SLOT_BASE) + 1);
        else snprintf(buf, cap, "S5D%d", (d - SONY_SLOT_BASE) + 1);
        return;
    }
    if (mode == ModeSonyLisa || mode == ModeSonyMac) {
        snprintf(buf, cap, "Drive 1");
        return;
    }
    snprintf(buf, cap, "Drive %d", d + 1);
}

static bool isValidDriveForMode(int drive, uint32_t mode) {
    if (mode == ModeSonyLisa || mode == ModeSonyMac) return drive == 1;
    if (mode == ModeSingleDiskII || mode == ModeIntDisk3) return drive == 0;
    if (mode == ModeTwiggy || mode == ModeDualDiskII) return drive >= 0 && drive < 2;
    if (mode == ModeExtDisk3) return drive >= 0 && drive < 3;
    if (mode == ModeDCD || mode == ModeSmartPortHD || mode == ModeSmartPortFD) return drive >= 0 && drive < 4;
#if !ENABLE_MAC_LISA
    if (mode == ModeApple2Unified) return drive >= 0 && drive < ((MAX_DRIVE_SLOTS >= 6) ? 6 : MAX_DRIVE_SLOTS);
#if ENABLE_SONY
    if (mode == ModeApple2gsUnified) return drive >= 0 && drive < MAX_DRIVE_SLOTS;
#endif
#endif
    return false;
}

static bool isMenuUp() {
#if !ENABLE_MAC_LISA
    return isUnifiedApple2Mode(configSettings.emulMode) && menuIsMenuActive();
#else
    return false;
#endif
}

// True when slot i holds an image on the card. An eject clears diskInserted at once, but the
// image stays open (and may still be written) until the close, so it counts until then. The
// boot menu's virtual disks are in RAM and hold no file.
static bool driveHoldsImage(int i) {
    return disk[i].isOpen() || (diskMetadataPointers[i]->diskInserted && !diskMetadataPointers[i]->virtualMenu);
}

// Every image a drive holds or will hold: the images open in a drive, and while the boot menu
// is up, the images waiting for the boot commit (a pending image is not open yet, but the
// commit opens it writable). Returns the count; a slot can give two entries.
#define MAX_MOUNTED_NAMES (2 * MAX_DRIVE_SLOTS)
static int collectMountedPaths(const char* out[MAX_MOUNTED_NAMES]) {
    int n = 0;
    bool menuUp = isMenuUp();
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
#if !ENABLE_MAC_LISA
        if (menuUp) {
            const char* pending = menuGetPendingSlotPath(i);
            if (pending[0]) out[n++] = pending;
        }
#else
        (void)menuUp;
#endif
        if (driveHoldsImage(i) && driveFilenames[i][0]) out[n++] = driveFilenames[i];
    }
    return n;
}

// The first sector of every image in collectMountedPaths(). Each file and folder on a FAT card
// has its own cluster chain, so two handles with the same first sector are the same entry.
// Names alone miss aliases, such as the 8.3 short name "/DISK~1.DSK" of "/Disk image.dsk".
// Runs on the SD task only (it opens the pending images).
static int collectMountedSectors(uint32_t out[MAX_MOUNTED_NAMES]) {
    int n = 0;
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
        if (disk[i].isOpen()) {
            uint32_t s = disk[i].firstSector();
            if (s != 0) out[n++] = s;
        }
    }
#if !ENABLE_MAC_LISA
    if (isMenuUp()) {
        for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
            const char* pending = menuGetPendingSlotPath(i);
            if (!pending[0]) continue;
            FatFile f;
            if (f.open(pending, O_RDONLY)) {
                uint32_t s = f.firstSector();
                if (s != 0) out[n++] = s;
            }
            f.close();
        }
    }
#endif
    return n;
}

static bool sameFatEntry(const FatFile& a, const FatFile& b) {
    if (!a.isOpen() || !b.isOpen()) return false;
    uint32_t sector = a.firstSector();
    return sector != 0 && sector == b.firstSector();
}

// True when the open file f is one of the images in sectors[]
static bool isOpenFileMounted(const FatFile& f, const uint32_t* sectors, int count) {
    if (!f.isOpen()) return false;
    uint32_t s = f.firstSector();
    if (s == 0) return false;
    for (int i = 0; i < count; i++) {
        if (sectors[i] == s) return true;
    }
    return false;
}

// True when the path, or a folder on the way to it, opens the same entry as f.
// Runs on the SD task only, so the buffer can be static
static bool pathPassesThrough(const char* path, const FatFile& f) {
    static char buf[1030];
    if (!path || !path[0] || !f.isOpen() || f.firstSector() == 0) return false;
    int n = snprintf(buf, sizeof(buf), "%s%s", (path[0] == '/') ? "" : "/", path);
    if (n < 0 || (size_t)n >= sizeof(buf)) return false;
    for (size_t i = 1; ; i++) {
        char c = buf[i];
        if (c != '/' && c != '\0') continue;
        buf[i] = '\0';
        FatFile part;
        bool hit = part.open(buf, O_RDONLY) && sameFatEntry(part, f);
        part.close();
        if (hit) return true;
        if (c == '\0') return false;
        buf[i] = c;
    }
}

// True when a drive holds (or the boot menu will mount) a file of this name. Use isPathMounted,
// which also catches other names for the same file
static bool isNameMounted(const char* canonTarget) {
    const char* names[MAX_MOUNTED_NAMES];
    int n = collectMountedPaths(names);
    char canonMounted[512];
    for (int i = 0; i < n; i++) {
        if (canonicalizePath(names[i], canonMounted, sizeof(canonMounted)) &&
            strcasecmp(canonMounted, canonTarget) == 0) {
            return true;
        }
    }
    return false;
}

static bool isPathMounted(const char* path) {
    char canonTarget[512];
    if (!canonicalizePath(path, canonTarget, sizeof(canonTarget)) || strcmp(canonTarget, "/") == 0) {
        return false;
    }
    if (isNameMounted(canonTarget)) return true;
    // Another name for a mounted file opens the same entry
    FatFile target;
    if (!target.open(canonTarget, O_RDONLY)) return false;
    uint32_t sectors[MAX_MOUNTED_NAMES];
    int count = collectMountedSectors(sectors);
    bool mounted = isOpenFileMounted(target, sectors, count);
    target.close();
    return mounted;
}

static bool isPathOrDescendantMounted(const char* path) {
    char canonTarget[512];
    if (!canonicalizePath(path, canonTarget, sizeof(canonTarget))) {
        return false;
    }
    bool isRoot = (strcmp(canonTarget, "/") == 0);
    size_t targetLen = strlen(canonTarget);
    const char* names[MAX_MOUNTED_NAMES];
    int n = collectMountedPaths(names);
    if (isRoot) {
        if (n > 0) return true;
        for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
            if (driveHoldsImage(i)) return true;
        }
        return false;
    }
    char canonMounted[512];
    for (int i = 0; i < n; i++) {
        if (canonicalizePath(names[i], canonMounted, sizeof(canonMounted)) &&
            strncasecmp(canonMounted, canonTarget, targetLen) == 0 &&
            (canonMounted[targetLen] == '\0' || canonMounted[targetLen] == '/')) {
            return true;
        }
    }
    // Another name for a mounted file, or for a folder above one, opens the same entry
    FatFile target;
    if (!target.open(canonTarget, O_RDONLY)) return false;
    uint32_t sectors[MAX_MOUNTED_NAMES];
    int count = collectMountedSectors(sectors);
    bool mounted = isOpenFileMounted(target, sectors, count);
    if (!mounted && target.isDir()) {
        for (int i = 0; i < n && !mounted; i++) {
            mounted = pathPassesThrough(names[i], target);
        }
    }
    target.close();
    return mounted;
}

// The WiFi file holds the network password. The web page changes it only through the WiFi
// settings: it is not listed, and cannot be downloaded, mounted, renamed, deleted or uploaded over
static const char kWifiFilePath[] = "/esfloppy_wifi.txt";

// Regular uploads are written to this file, then put in place of the target when complete,
// so a failed or cut off upload never leaves a truncated file in place of the old one.
// The work files have 8.3 names: a long name takes more directory entries, and SdFat can no longer
// find a name whose entries were only partly removed when the power went
static const char kUploadTempPath[] = "/esf_up.tmp";
// Web firmware updates are staged here, then put in place as kFwUploadPath
static const char kFwTempPath[] = "/esf_fw.tmp";
// Says which staged file goes where while it is put in place, so the step can be finished at the
// next start if the power or the card goes in the middle of it
static const char kUploadJournalPath[] = "/esf_up.jnl";
// The contents of a new folder are written here first, then put in place under its name
static const char kDirTempPath[] = "/esf_dir.tmp";
// All files of the upload code in the root folder: hidden, and closed to every other job.
// The last four are from firmware 2.1.13 to 2.1.16 (the .tmp of the firmware upload from any
// version before 2.1.17). A card may still hold them. Nothing uses or removes them any more: the
// .old file can be the only copy of a file, and the .tmp may share its data with the target
static const char* const kUploadWorkFiles[] = {
    kUploadTempPath, kFwTempPath, kUploadJournalPath, kDirTempPath,
    "/.esfloppy_upload.tmp", "/.esfloppy_upload.old", "/.esfloppy_upload.dst", "/esfloppy_fw.tmp",
};
static const char kFwUploadPath[] = "/esfloppy_s3cam_fw.bin";

// True when two canonical paths name the same entry, by name or on the card
static bool isSameEntry(const char* canonA, const char* canonB) {
    if (strcasecmp(canonA, canonB) == 0) return true;
    FatFile a;
    FatFile b;
    bool same = a.open(canonA, O_RDONLY) && b.open(canonB, O_RDONLY) && sameFatEntry(a, b);
    a.close();
    b.close();
    return same;
}

static bool isWifiFile(const char* canon) {
    return isSameEntry(canon, kWifiFilePath);
}

// The upload or firmware staging files, which only the upload code may touch
static bool isUploadWorkFile(const char* canon) {
    for (const char* path : kUploadWorkFiles) {
        if (strcasecmp(canon, path) == 0) return true;
    }
    // Another name for one of them, such as an 8.3 short name, opens the same entry
    FatFile f;
    bool same = false;
    if (f.open(canon, O_RDONLY)) {
        for (const char* path : kUploadWorkFiles) {
            FatFile work;
            same = same || (work.open(path, O_RDONLY) && sameFatEntry(f, work));
            work.close();
        }
        f.close();
    }
    return same;
}

// True when a download is reading this file. Deleting, replacing or writing it would change
// the clusters the download still reads
static bool isBeingDownloaded(const char* canon) {
    if (!s_dlOpen) return false;
    FatFile target;
    bool same = target.open(canon, O_RDONLY) && sameFatEntry(target, s_dlFile);
    target.close();
    return same;
}

// DCD and SmartPort HD modes: the chain is the units from 1 up to the first empty one, so
// disks are mounted in order and only the last one can be ejected. Modes 10 and 11 keep all
// 4 SmartPort units on the chain and have no order rule.
static int getLastFilledChainUnit(int startDrive) {
    int last = -1;
    for (int i = startDrive; i < startDrive + 4 && i < MAX_DRIVE_SLOTS; i++) {
        if (!diskMetadataPointers[i]->diskInserted) break;
        last = i;
    }
    return last;
}

static int getActiveChainLength(int startDrive = 0) {
    int len = 0;
    for (int i = startDrive; i < startDrive + 4 && i < MAX_DRIVE_SLOTS; i++) {
        if (!diskMetadataPointers[i]->diskInserted) break;
        len++;
    }
    return len;
}

static void destroyJob(WebJob* job) {
    if (!job) return;
    if (job->doneSem) {
        vSemaphoreDelete(job->doneSem);
        job->doneSem = nullptr;
    }
    if (job->ownedData) {
        free(job->ownedData);
        job->ownedData = nullptr;
    }
    if (job->outBuf) {
        free(job->outBuf);
        job->outBuf = nullptr;
    }
    delete job;
}

static bool runJob(WebJob* job, char* outErr, size_t outErrSize, String* outJson, uint32_t timeoutMs = 15000, char** outBufPtr = nullptr, size_t* outLenPtr = nullptr, bool* outTimedOut = nullptr) {
    if (outTimedOut) *outTimedOut = false;
    if (!s_jobQueue) {
        if (outErr && outErrSize) snprintf(outErr, outErrSize, "Queue not ready");
        destroyJob(job);
        return false;
    }
    job->doneSem = xSemaphoreCreateBinary();
    if (!job->doneSem) {
        if (outErr && outErrSize) snprintf(outErr, outErrSize, "Out of memory");
        destroyJob(job);
        return false;
    }
    job->ok = false;
    job->abandoned = false;
    job->completed = false;
    job->err[0] = '\0';
    if (xQueueSend(s_jobQueue, &job, pdMS_TO_TICKS(1000)) != pdTRUE) {
        if (outErr && outErrSize) snprintf(outErr, outErrSize, "Server busy");
        destroyJob(job);
        return false;
    }
    bool got = (xSemaphoreTake(job->doneSem, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
    taskENTER_CRITICAL(&s_jobMux);
    if (got || job->completed) {
        bool needWait = (!got && job->completed);
        taskEXIT_CRITICAL(&s_jobMux);
        if (needWait) {
            xSemaphoreTake(job->doneSem, portMAX_DELAY);
        }
        bool ok = job->ok;
        if (!ok && outErr && outErrSize) {
            strlcpy(outErr, job->err, outErrSize);
        }
        if (ok && outJson) {
            *outJson = job->outJson;
        }
        if (ok && outBufPtr) {
            *outBufPtr = job->outBuf;
            if (outLenPtr) *outLenPtr = job->outLen;
            job->outBuf = nullptr;
            job->outLen = 0;
        }
        destroyJob(job);
        return ok;
    }
    job->abandoned = true;
    taskEXIT_CRITICAL(&s_jobMux);
    if (outTimedOut) *outTimedOut = true;
    if (outErr && outErrSize) snprintf(outErr, outErrSize, "Drive busy (timeout)");
    return false;
}

enum QueryParamResult {
    QPARAM_OK,
    QPARAM_MISSING,
    QPARAM_TOO_LONG
};

static bool urlDecodeStrict(const char* src, char* dst, size_t dstSize) {
    if (!dst || dstSize == 0) return false;
    size_t di = 0;
    for (size_t si = 0; src[si]; si++) {
        if (di + 1 >= dstSize) {
            dst[0] = '\0';
            return false;
        }
        if (src[si] == '%' && isxdigit((unsigned char)src[si + 1]) && isxdigit((unsigned char)src[si + 2])) {
            char hex[3] = {src[si + 1], src[si + 2], 0};
            dst[di++] = (char)strtol(hex, nullptr, 16);
            si += 2;
        } else if (src[si] == '+') {
            dst[di++] = ' ';
        } else {
            dst[di++] = src[si];
        }
    }
    dst[di] = '\0';
    return true;
}

static QueryParamResult getQueryParam(httpd_req_t* req, const char* key, char* out, size_t outSize) {
    if (out && outSize) out[0] = '\0';
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0) return QPARAM_MISSING;
    if (qlen >= 4096) return QPARAM_TOO_LONG;
    char* qbuf = (char*)ps_malloc(qlen + 1);
    if (!qbuf) qbuf = (char*)malloc(qlen + 1);
    if (!qbuf) return QPARAM_MISSING;
    QueryParamResult res = QPARAM_MISSING;
    if (httpd_req_get_url_query_str(req, qbuf, qlen + 1) == ESP_OK) {
        size_t rawCap = qlen + 1;
        char* raw = (char*)ps_malloc(rawCap);
        if (!raw) raw = (char*)malloc(rawCap);
        if (raw) {
            esp_err_t qerr = httpd_query_key_value(qbuf, key, raw, rawCap);
            if (qerr == ESP_OK) {
                res = urlDecodeStrict(raw, out, outSize) ? QPARAM_OK : QPARAM_TOO_LONG;
            } else if (qerr == ESP_ERR_HTTPD_RESULT_TRUNC) {
                res = QPARAM_TOO_LONG;
            }
            free(raw);
        }
    }
    free(qbuf);
    return res;
}

static String jsonEscape(const char* s) {
    String out;
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { out += '\\'; out += (char)c; }
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c < 0x20) {
            // Any other control character must be \u escaped or
            // the JSON is invalid.
            char esc[8];
            snprintf(esc, sizeof(esc), "\\u%04x", (unsigned)c);
            out += esc;
        }
        else out += (char)c;
    }
    return out;
}

static void stripLineEnding(char* line) {
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        line[--len] = '\0';
    }
}

static bool readWifiLine(File32& f, char* out, size_t outSize) {
    char buf[128];
    int n = f.fgets(buf, sizeof(buf));
    if (n <= 0) {
        out[0] = '\0';
        return false;
    }
    bool sawNewline = (n > 0 && buf[n - 1] == '\n');
    while (!sawNewline) {
        int c = f.read();
        if (c < 0 || c == '\n') {
            break;
        }
    }
    stripLineEnding(buf);
    strlcpy(out, buf, outSize);
    return true;
}

static void readWifiFileFromSd() {
    s_wifiSsid[0] = '\0';
    s_wifiPass[0] = '\0';
    File32 f;
    if (!f.open(kWifiFilePath, O_RDONLY)) {
        return;
    }
    readWifiLine(f, s_wifiSsid, sizeof(s_wifiSsid));
    readWifiLine(f, s_wifiPass, sizeof(s_wifiPass));
    f.close();
}

static const char* wifiDisconnectReasonStr(uint8_t reason) {
    switch (reason) {
        case 2: return "AUTH_EXPIRE";
        case 15: return "4WAY_HANDSHAKE_TIMEOUT";
        case 200: return "BEACON_TIMEOUT";
        case 201: return "NO_AP_FOUND";
        case 202: return "AUTH_FAIL";
        case 203: return "ASSOC_FAIL";
        case 204: return "HANDSHAKE_TIMEOUT";
        case 205: return "CONNECTION_FAIL";
        default: return "REASON";
    }
}

static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
        s_lastDiscReason = info.wifi_sta_disconnected.reason;
        s_lastDiscMs = millis();
        s_discEventPending = true;
    } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
        s_discEventPending = false;
    }
}

static void appendWifiLogOnSd(const char* ssid, const char* reason) {
    bool trunc = false;
    File32 check;
    if (check.open("/esfloppy_wifi_log.txt", O_RDONLY)) {
        if (check.fileSize() >= 16384) {
            trunc = true;
        }
        check.close();
    }
    if (trunc && !webServerRemoveFile("/esfloppy_wifi_log.txt")) return;
    File32 f;
    oflag_t flags = O_WRONLY | O_CREAT | O_APPEND;
    if (!f.open("/esfloppy_wifi_log.txt", flags)) {
        return;
    }
    char line[192];
    snprintf(line, sizeof(line), "[%lus] ssid=\"%s\" %s\n", (unsigned long)(millis() / 1000), ssid ? ssid : "", reason ? reason : "");
    f.write((const uint8_t*)line, strlen(line));
    f.sync();
    f.close();
}

// --- HTTP Handlers ---

static esp_err_t handleRoot(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
    // Stored gzipped (webui/build_webui.py). Every browser in use accepts gzip.
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    return httpd_resp_send(req, (const char*)WEB_UI_HTML_GZ, sizeof(WEB_UI_HTML_GZ));
}

#if ENABLE_OLED_UI
static esp_err_t handleCat(httpd_req_t* req) {
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=86400");
    return httpd_resp_send(req, (const char*)getCatBitmap(), 1024);
}
#endif

static esp_err_t sendFontWoff2(httpd_req_t* req, const uint8_t* data, size_t len) {
    httpd_resp_set_type(req, "font/woff2");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=86400");
    return httpd_resp_send(req, (const char*)data, len);
}

static esp_err_t handleFontChicago(httpd_req_t* req) {
    return sendFontWoff2(req, FONT_CHIKAREGO2_WOFF2, sizeof(FONT_CHIKAREGO2_WOFF2));
}

static esp_err_t handleFontGeneva(httpd_req_t* req) {
    return sendFontWoff2(req, FONT_FINDERSKEEPERS_WOFF2, sizeof(FONT_FINDERSKEEPERS_WOFF2));
}

static esp_err_t handleFontMonaco(httpd_req_t* req) {
    return sendFontWoff2(req, FONT_MONACO_WOFF2, sizeof(FONT_MONACO_WOFF2));
}

static esp_err_t sendJsonErr(httpd_req_t* req, const char* msg, int code = 400) {
    const char* st = (code == 503) ? "503 Service Unavailable" :
                     (code == 403) ? "403 Forbidden" :
                     (code == 414) ? "414 URI Too Long" :
                     (code == 409) ? "409 Conflict" : "400 Bad Request";
    httpd_resp_set_status(req, st);
    httpd_resp_set_type(req, "application/json");
    String body = "{\"error\":\"" + jsonEscape(msg) + "\"}";
    return httpd_resp_send(req, body.c_str(), body.length());
}

// CSRF guard. A page from another site can make the browser send a POST here (form posts and
// "simple" fetches need no CORS preflight), so every state-changing POST must carry the
// custom header X-ESFloppy: 1, which a cross-site page can't add without a preflight that
// this server never grants (no CORS headers). Also, when the browser sends an Origin
// header, its host[:port] must equal the Host header. Non-browser clients (curl, scripts)
// send no Origin and only need the header.

// Origin "http://host[:port]" (or https) against Host "host[:port]", case-insensitive.
// "null" or anything else that does not parse is a mismatch.
static bool originMatchesHost(const char* origin, const char* host) {
    const char* p = strstr(origin, "://");
    if (!p || !host[0]) return false;
    p += 3;
    size_t olen = strlen(p);
    while (olen > 0 && p[olen - 1] == '/') olen--;
    return olen == strlen(host) && strncasecmp(p, host, olen) == 0;
}

// True when a request's Origin header is absent, or present and naming this host
static bool requestOriginOk(httpd_req_t* req) {
    size_t olen = httpd_req_get_hdr_value_len(req, "Origin");
    if (olen == 0) return true;
    char origin[128];
    char host[96];
    if (olen >= sizeof(origin) ||
        httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK) {
        return false;
    }
    size_t hlen = httpd_req_get_hdr_value_len(req, "Host");
    if (hlen == 0 || hlen >= sizeof(host) ||
        httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
        return false;
    }
    return originMatchesHost(origin, host);
}

// Length of the request path without its query string. The WiFi settings send the
// password in the query string, and the log can be read from the web page
static int uriPathLen(const char* uri) {
    return (int)strcspn(uri, "?");
}

static esp_err_t sendCsrfForbidden(httpd_req_t* req, const char* why) {
    webLog("HTTP 403 %.*s: %s", uriPathLen(req->uri), req->uri, why);
    // The body is not read; let the client open a new connection
    httpd_resp_set_hdr(req, "Connection", "close");
    return sendJsonErr(req, why, 403);
}

// DNS rebinding guard. A hostile site can point a name it controls at this board's
// address. The browser then treats the board as part of that site, so Origin and
// Host both name the attacker's domain and the checks above pass. So only answer
// when Host names the board itself: an IP address, the board name, or the board
// name under a suffix nobody can register publicly.
static bool isIpv4Literal(const char* s) {
    int parts = 0;
    while (true) {
        int digits = 0;
        int value = 0;
        while (*s >= '0' && *s <= '9') {
            value = value * 10 + (*s - '0');
            if (++digits > 3 || value > 255) return false;
            s++;
        }
        if (digits == 0) return false;
        parts++;
        if (*s == '\0') return parts == 4;
        if (*s != '.' || parts == 4) return false;
        s++;
    }
}

static bool hostIsTrusted(httpd_req_t* req, const char* boardName) {
    size_t hlen = httpd_req_get_hdr_value_len(req, "Host");
    if (hlen == 0) return true; // Browsers always send Host, so this is not a web page
    char host[96];
    if (hlen >= sizeof(host) ||
        httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
        return false;
    }
    if (host[0] == '[') return true; // IPv6 address
    char* colon = strchr(host, ':');
    if (colon) *colon = '\0';
    size_t len = strlen(host);
    if (len > 0 && host[len - 1] == '.') host[--len] = '\0'; // "esfloppy.local."
    if (isIpv4Literal(host)) return true;
    size_t nameLen = strlen(boardName);
    if (nameLen == 0 || strncasecmp(host, boardName, nameLen) != 0) return false;
    static const char* const localSuffixes[] = {"", ".local", ".lan", ".home.arpa", ".localdomain", ".internal"};
    for (size_t i = 0; i < sizeof(localSuffixes) / sizeof(localSuffixes[0]); i++) {
        if (strcasecmp(host + nameLen, localSuffixes[i]) == 0) return true;
    }
    return false;
}

static esp_err_t refuseUnknownHost(httpd_req_t* req) {
    webLog("HTTP 403 %.*s: unknown Host name", uriPathLen(req->uri), req->uri);
    httpd_resp_set_hdr(req, "Connection", "close");
    return sendJsonErr(req, "Unknown host name, use the board's IP address or its .local name", 403);
}

// Registered for every GET route except the WebSocket; user_ctx holds the real handler.
// Reads are guarded too, or a rebinding page could read the WiFi settings and images
static esp_err_t hostGetGuard(httpd_req_t* req) {
    if (!hostIsTrusted(req, s_bootBoardName)) return refuseUnknownHost(req);
    esp_err_t (*handler)(httpd_req_t*) = (esp_err_t (*)(httpd_req_t*))req->user_ctx;
    return handler(req);
}

// Registered for every POST route; user_ctx holds the route's real handler
static esp_err_t csrfPostGuard(httpd_req_t* req) {
    if (!hostIsTrusted(req, s_bootBoardName)) return refuseUnknownHost(req);
    char hdr[8];
    if (httpd_req_get_hdr_value_len(req, "X-ESFloppy") != 1 ||
        httpd_req_get_hdr_value_str(req, "X-ESFloppy", hdr, sizeof(hdr)) != ESP_OK ||
        strcmp(hdr, "1") != 0) {
        return sendCsrfForbidden(req, "Missing X-ESFloppy: 1 request header");
    }
    if (!requestOriginOk(req)) {
        return sendCsrfForbidden(req, "Cross-origin request refused");
    }
    esp_err_t (*handler)(httpd_req_t*) = (esp_err_t (*)(httpd_req_t*))req->user_ctx;
    return handler(req);
}

static esp_err_t handleStatus(httpd_req_t* req) {
    StatusSnapshot* snap = (StatusSnapshot*)ps_malloc(sizeof(StatusSnapshot));
    if (!snap) snap = (StatusSnapshot*)malloc(sizeof(StatusSnapshot));
    if (!snap) {
        return sendJsonErr(req, "Out of memory", 503);
    }
    if (!s_statusMutex || xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        free(snap);
        return sendJsonErr(req, "Busy", 503);
    }
    *snap = s_statusSnap;
    xSemaphoreGive(s_statusMutex);
    String j = "{";
    j += "\"fw\":\"" + String(FIRMWARE_VERSION) + "\",";
    j += "\"boardName\":\"" + jsonEscape(snap->boardName) + "\",";
    j += "\"otaSlot\":\"" + jsonEscape(getOtaRunningLabel()) + "\",";
    j += "\"otaNextSize\":" + String((unsigned long)getOtaNextSlotSize()) + ",";
    j += "\"otaStatus\":\"" + jsonEscape(getOtaLastStatus()) + "\",";
    j += "\"uptime\":" + String((uint32_t)millis()) + ",";
    j += "\"mode\":" + String(snap->mode) + ",";
    j += "\"apple2Only\":" + String(ENABLE_MAC_LISA ? "false" : "true") + ",";
    j += "\"hasSony\":" + String(ENABLE_SONY ? "true" : "false") + ",";
    j += "\"oledUi\":" + String(ENABLE_OLED_UI ? "true" : "false") + ",";
    j += "\"menuActive\":" + String(snap->menuActive ? "true" : "false") + ",";
#if !ENABLE_MAC_LISA
    j += "\"testAgentArmed\":" + String(menuIsTestAgentArmed() ? "true" : "false") + ",";
#else
    j += "\"testAgentArmed\":false,";
#endif
    j += "\"autoBootTimeoutSec\":" + String((unsigned)snap->autoBootTimeoutSec) + ",";
    j += "\"pin9d2\":" + String(snap->pin9IsD2 ? "true" : "false") + ",";
    j += "\"bootMenu\":" + String(snap->bootMenu ? "true" : "false") + ",";
    j += "\"menuUpper\":" + String(snap->menuUpper ? "true" : "false") + ",";
    bool staUp = s_wifiEnabled && ((WiFi.status() == WL_CONNECTED) || WiFi.isConnected());
    const char* wm = !s_wifiEnabled ? "OFF" : (staUp ? "STA" : "CONNECTING");
    j += "\"wifiMode\":\"" + String(wm) + "\",";
    String ip = staUp ? WiFi.localIP().toString() : String("0.0.0.0");
    j += "\"ip\":\"" + ip + "\",";
    j += "\"drivesIdle\":" + String(snap->drivesIdle ? "true" : "false") + ",";
    j += "\"sdPresent\":" + String(s_sdLost ? "false" : "true") + ",";
    j += "\"drives\":[";
    uint8_t activeDrives[MAX_DRIVE_SLOTS];
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) activeDrives[i] = (uint8_t)i;
    int driveCount = 4;
    if (snap->mode == ModeSonyLisa || snap->mode == ModeSonyMac) {
        driveCount = 1;
        activeDrives[0] = 1;
    } else if (snap->mode == ModeSingleDiskII || snap->mode == ModeIntDisk3) {
        driveCount = 1;
        activeDrives[0] = 0;
    } else if (snap->mode == ModeTwiggy || snap->mode == ModeDualDiskII) {
        driveCount = 2;
    } else if (snap->mode == ModeExtDisk3) {
        driveCount = 3;
#if !ENABLE_MAC_LISA
    } else if (snap->mode == ModeApple2Unified) {
        driveCount = (MAX_DRIVE_SLOTS >= 6) ? 6 : MAX_DRIVE_SLOTS;
#if ENABLE_SONY
    } else if (snap->mode == ModeApple2gsUnified) {
        // List S6D1, S6D2, then S5D1, S5D2, then SP1 to SP4.
        // Display order only: each entry keeps its slot in "index".
        driveCount = 0;
        for (int i = 0; i < SP_SLOT_BASE; i++) activeDrives[driveCount++] = (uint8_t)i;
        for (int i = SONY_SLOT_BASE; i < MAX_DRIVE_SLOTS; i++) activeDrives[driveCount++] = (uint8_t)i;
        for (int i = SP_SLOT_BASE; i < SONY_SLOT_BASE; i++) activeDrives[driveCount++] = (uint8_t)i;
#endif
#endif
    }
    for (int idx = 0; idx < driveCount; idx++) {
        uint8_t d = activeDrives[idx];
        if (idx) j += ",";
        const char* base = strrchr(snap->filename[d], '/');
        const char* disp = base ? (base + 1) : snap->filename[d];
        char lblBuf[16];
        if (isUnifiedApple2Mode(snap->mode)) {
            if (d < SP_SLOT_BASE) snprintf(lblBuf, sizeof(lblBuf), "S6D%d", d + 1);
            else if (d < SONY_SLOT_BASE) snprintf(lblBuf, sizeof(lblBuf), "SP%d", (d - SP_SLOT_BASE) + 1);
            else snprintf(lblBuf, sizeof(lblBuf), "S5D%d", (d - SONY_SLOT_BASE) + 1);
        } else {
            snprintf(lblBuf, sizeof(lblBuf), "Drive %d", idx + 1);
        }
        j += "{\"index\":" + String(d) + ",";
        j += "\"label\":\"" + String(lblBuf) + "\",";
        j += "\"inserted\":" + String(snap->inserted[d] ? "true" : "false") + ",";
        j += "\"writeProtect\":" + String(snap->writeProtect[d] ? "true" : "false") + ",";
        j += "\"imageReadOnly\":" + String(snap->imageReadOnly[d] ? "true" : "false") + ",";
        j += "\"path\":\"" + jsonEscape(snap->filename[d]) + "\",";
        j += "\"filename\":\"" + jsonEscape(disp) + "\"}";
    }
    j += "]";
    // Slots the host read or wrote in the last 3.5 s. Kept out of
    // "drives" so the Web UI does not rebuild the list on every access.
    j += ",\"activeDrives\":[";
    {
        uint32_t nowMs = millis();
        bool first = true;
        for (int idx = 0; idx < driveCount; idx++) {
            uint8_t d = activeDrives[idx];
            if (!driveRecentlyActive(d, DRIVE_ACTIVE_HOLD_MS, nowMs)) continue;
            if (!first) j += ",";
            j += String(d);
            first = false;
        }
    }
    j += "]";
    free(snap);
#if HAS_BUS_DIAG
    busDiagAppendStatusJson(j);
#endif
    j += "}";
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, j.c_str(), j.length());
}

static esp_err_t handleFiles(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_LIST_DIR;
    QueryParamResult dq = getQueryParam(req, "dir", job->path1, sizeof(job->path1));
    if (dq == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Path too long", 414);
    }
    if (job->path1[0] == '\0') strcpy(job->path1, "/");
    char err[96] = {0};
    char* outBuf = nullptr;
    size_t outLen = 0;
    if (!runJob(job, err, sizeof(err), nullptr, 15000, &outBuf, &outLen)) return sendJsonErr(req, err, 503);
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_send(req, outBuf, outLen);
    free(outBuf);
    return ret;
}

static esp_err_t handleMount(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_MOUNT;
    char dStr[8];
    if (getQueryParam(req, "drive", dStr, sizeof(dStr)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Parameter too long", 414);
    }
    job->drive = atoi(dStr);
    if (getQueryParam(req, "path", job->path1, sizeof(job->path1)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Path too long", 414);
    }
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleEject(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_EJECT;
    char dStr[8];
    if (getQueryParam(req, "drive", dStr, sizeof(dStr)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Parameter too long", 414);
    }
    job->drive = atoi(dStr);
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleWriteProtect(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_SET_WP;
    char dStr[8];
    char onStr[8];
    if (getQueryParam(req, "drive", dStr, sizeof(dStr)) == QPARAM_TOO_LONG ||
        getQueryParam(req, "on", onStr, sizeof(onStr)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Parameter too long", 414);
    }
    job->drive = atoi(dStr);
    job->flag = (atoi(onStr) != 0);
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleDelete(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_DELETE;
    if (getQueryParam(req, "path", job->path1, sizeof(job->path1)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Path too long", 414);
    }
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleRename(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_RENAME;
    if (getQueryParam(req, "from", job->path1, sizeof(job->path1)) == QPARAM_TOO_LONG ||
        getQueryParam(req, "to", job->path2, sizeof(job->path2)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Path too long", 414);
    }
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

// Makes one new folder. The folder above it must exist.
static esp_err_t handleMkdir(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_MKDIR;
    if (getQueryParam(req, "path", job->path1, sizeof(job->path1)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "Path too long", 414);
    }
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static bool drainRequestBody(httpd_req_t* req, size_t remaining, uint8_t* buf, size_t bufCap) {
    if (remaining == 0) return true;
    if (remaining > 2U * 1024U * 1024U) return false;
    int timeouts = 0;
    while (remaining > 0) {
        int toRead = (remaining < bufCap) ? (int)remaining : (int)bufCap;
        int r = httpd_req_recv(req, (char*)buf, toRead);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 6) {
                continue;
            }
            return false;
        }
        timeouts = 0;
        remaining -= (size_t)r;
    }
    return true;
}

static esp_err_t rejectUpload(httpd_req_t* req, const char* errMsg, int code, uint8_t* buf, size_t bufCap, size_t remaining) {
    if (!drainRequestBody(req, remaining, buf, bufCap)) {
        httpd_resp_set_hdr(req, "Connection", "close");
    }
    return sendJsonErr(req, errMsg, code);
}

// The server reads a body only by its Content-Length, in 32 bits. A request without one (chunked)
// looks empty to it, and one of 4 GB or more looks shorter than it is
static bool hasUsableContentLength(httpd_req_t* req) {
    char val[24];
    if (httpd_req_get_hdr_value_len(req, "Content-Length") == 0 ||
        httpd_req_get_hdr_value_str(req, "Content-Length", val, sizeof(val)) != ESP_OK) {
        return false;
    }
    return strtoull(val, nullptr, 10) == (unsigned long long)req->content_len;
}

static esp_err_t handleUploadCommon(httpd_req_t* req, const char* destPath, bool isFwUpdate, bool forceFw, bool overwrite) {
    if (!hasUsableContentLength(req)) {
        // Such an upload would replace the file with an empty or cut off one
        httpd_resp_set_hdr(req, "Connection", "close");
        sendJsonErr(req, "Upload needs a Content-Length below 4 GB");
        return ESP_FAIL; // Closes the connection, the rest of the body cannot be told from a request
    }
    UploadGuard guard;
    if (!guard.locked) {
        httpd_resp_set_hdr(req, "Connection", "close");
        return sendJsonErr(req, "Upload already in progress", 409);
    }

    size_t bufCap = 16384;
    uint8_t* buf = (uint8_t*)ps_malloc(bufCap);
    if (!buf) {
        bufCap = 4096;
        buf = (uint8_t*)malloc(bufCap);
    }
    if (!buf) {
        httpd_resp_set_hdr(req, "Connection", "close");
        return sendJsonErr(req, "Out of memory");
    }

    uint32_t maxSlot = 0;
    if (isFwUpdate) {
        maxSlot = getOtaNextSlotSize();
        if (maxSlot == 0) {
            esp_err_t ret = rejectUpload(req, "No OTA partition available", 400, buf, bufCap, req->content_len);
            free(buf);
            return ret;
        }
        if (req->content_len < sizeof(FirmwareUpdateHeader) + 24) {
            esp_err_t ret = rejectUpload(req, "Firmware file too small", 400, buf, bufCap, req->content_len);
            free(buf);
            return ret;
        }
        if (req->content_len > sizeof(FirmwareUpdateHeader) + maxSlot) {
            esp_err_t ret = rejectUpload(req, "Firmware too large for OTA slot", 400, buf, bufCap, req->content_len);
            free(buf);
            return ret;
        }
    }

    // The data goes to a staging file first. JOB_UPLOAD_END puts it in place of the target
    const char* stagePath = isFwUpdate ? kFwTempPath : kUploadTempPath;
    char errMsg[128] = {0};
    WebJob* beginJob = new WebJob();
    beginJob->type = JOB_UPLOAD_BEGIN;
    strlcpy(beginJob->path1, destPath, sizeof(beginJob->path1));
    strlcpy(beginJob->path2, stagePath, sizeof(beginJob->path2));
    beginJob->totalSize = (uint32_t)req->content_len;
    beginJob->overwrite = isFwUpdate ? true : overwrite;
    bool beginTimedOut = false;
    if (!runJob(beginJob, errMsg, sizeof(errMsg), nullptr, 15000, nullptr, nullptr, &beginTimedOut)) {
        if (beginTimedOut) {
            WebJob* cleanupJob = new WebJob();
            cleanupJob->type = JOB_UPLOAD_END;
            cleanupJob->removePartial = true;
            runJob(cleanupJob, nullptr, 0, nullptr, 15000);
        }
        int code = (strcmp(errMsg, "File exists") == 0) ? 409 : 400;
        esp_err_t ret = rejectUpload(req, errMsg, code, buf, bufCap, req->content_len);
        free(buf);
        return ret;
    }

    size_t remaining = (size_t)req->content_len;
    size_t totalRead = 0;
    size_t bufUsed = 0;
    bool failed = false;
    bool socketBroken = false;
    int timeouts = 0;

    uint8_t fwPrefix[48] = {0};
    size_t fwPrefixLen = 0;
    bool fwHeaderChecked = false;
    FirmwareUpdateHeader fwHdr = {};
    char fwVer[8] = {0};
    uint32_t runningCRC = 0;
    FwMarkerScan markerScan;
    fwMarkerScanInit(&markerScan);

    while (remaining > 0) {
        int space = (int)(bufCap - bufUsed);
        int toRead = (remaining < (size_t)space) ? (int)remaining : space;
        int r = httpd_req_recv(req, (char*)(buf + bufUsed), toRead);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) {
                if (++timeouts >= 6) {
                    snprintf(errMsg, sizeof(errMsg), "Upload timed out");
                    failed = true;
                    socketBroken = true;
                    break;
                }
                continue;
            }
            snprintf(errMsg, sizeof(errMsg), "Receive error");
            failed = true;
            socketBroken = true;
            break;
        }
        timeouts = 0;

        const uint8_t* newly = buf + bufUsed;
        if (isFwUpdate) {
            if (fwPrefixLen < sizeof(fwPrefix)) {
                size_t copyN = sizeof(fwPrefix) - fwPrefixLen;
                if ((size_t)r < copyN) copyN = (size_t)r;
                memcpy(fwPrefix + fwPrefixLen, newly, copyN);
                fwPrefixLen += copyN;
            }
            const size_t hdrSize = sizeof(FirmwareUpdateHeader);
            if (totalRead + (size_t)r > hdrSize) {
                size_t crcOff = (totalRead < hdrSize) ? (hdrSize - totalRead) : 0;
                runningCRC = esp_rom_crc32_le(runningCRC, newly + crcOff, (size_t)r - crcOff);
                fwMarkerScanFeed(&markerScan, newly + crcOff, (size_t)r - crcOff);
            }
            if (fwPrefixLen == sizeof(fwPrefix) && !fwHeaderChecked) {
                fwHeaderChecked = true;
                memcpy(&fwHdr, fwPrefix, sizeof(FirmwareUpdateHeader));
                if (memcmp(fwHdr.magicString, "ESFloppy", 8) != 0) {
                    snprintf(errMsg, sizeof(errMsg), "Not an ESFloppy firmware file");
                    failed = true;
                } else if (fwHdr.versionString[7] != '\0') {
                    snprintf(errMsg, sizeof(errMsg), "Invalid firmware version string");
                    failed = true;
                } else {
                    memcpy(fwVer, fwHdr.versionString, 7);
                    fwVer[7] = '\0';
                    if (fwHdr.firmwareSize == 0 ||
                        fwHdr.firmwareSize != (uint32_t)(req->content_len - sizeof(FirmwareUpdateHeader))) {
                        snprintf(errMsg, sizeof(errMsg), "Firmware size mismatch");
                        failed = true;
                    } else if (fwHdr.firmwareSize > maxSlot) {
                        snprintf(errMsg, sizeof(errMsg), "Firmware too large for OTA slot");
                        failed = true;
                    } else if (!forceFw && !isNewerVersion(fwVer, FIRMWARE_VERSION)) {
                        snprintf(errMsg, sizeof(errMsg), "Version %s is not newer than %s (enable Force update)",
                                 fwVer, FIRMWARE_VERSION);
                        failed = true;
                    } else {
                        const uint8_t* appHdr = fwPrefix + sizeof(FirmwareUpdateHeader);
                        uint16_t chipId = (uint16_t)appHdr[12] | ((uint16_t)appHdr[13] << 8);
                        if (appHdr[0] != 0xE9 || chipId != 9) {
                            snprintf(errMsg, sizeof(errMsg), "Invalid ESP32-S3 app image");
                            failed = true;
                        }
                    }
                }
            }
        }

        bufUsed += (size_t)r;
        totalRead += (size_t)r;
        remaining -= (size_t)r;

        if (failed) {
            if (!drainRequestBody(req, remaining, buf, bufCap)) {
                socketBroken = true;
            }
            break;
        }

        if (bufUsed == bufCap || remaining == 0) {
            WebJob* chunkJob = new WebJob();
            chunkJob->type = JOB_UPLOAD_CHUNK;
            chunkJob->ownedData = (uint8_t*)ps_malloc(bufUsed);
            if (!chunkJob->ownedData) chunkJob->ownedData = (uint8_t*)malloc(bufUsed);
            if (!chunkJob->ownedData) {
                destroyJob(chunkJob);
                snprintf(errMsg, sizeof(errMsg), "Out of memory");
                failed = true;
                if (!drainRequestBody(req, remaining, buf, bufCap)) {
                    socketBroken = true;
                }
                break;
            }
            memcpy(chunkJob->ownedData, buf, bufUsed);
            chunkJob->len = bufUsed;
            if (!runJob(chunkJob, errMsg, sizeof(errMsg), nullptr)) {
                failed = true;
                if (!drainRequestBody(req, remaining, buf, bufCap)) {
                    socketBroken = true;
                }
                break;
            }
            bufUsed = 0;
        }
    }

    if (!failed && isFwUpdate) {
        if (!fwHeaderChecked || runningCRC != fwHdr.firmwareCRC) {
            snprintf(errMsg, sizeof(errMsg), "Firmware CRC mismatch");
            failed = true;
        } else {
            // Wrong board, or a build older than the board marker (2.1.9): refused even with
            // Force update. The staged file is removed below.
            int markerResult = fwMarkerScanResult(&markerScan);
            if (markerResult != 0) {
                snprintf(errMsg, sizeof(errMsg), "%s", markerResult == 2 ?
                         "Firmware is for another board (S3 CAM and stock ESFloppy differ)" :
                         "Firmware has no board marker (needs 2.1.9 or later)");
                failed = true;
            }
        }
    }

    WebJob* endJob = new WebJob();
    endJob->type = JOB_UPLOAD_END;
    endJob->removePartial = failed;
    char endErr[96] = {0};
    if (!runJob(endJob, endErr, sizeof(endErr), nullptr)) {
        if (!failed) {
            strlcpy(errMsg, endErr[0] ? endErr : "Finalize failed", sizeof(errMsg));
            failed = true;
        }
    }
    free(buf);

    if (failed) {
        if (socketBroken) {
            httpd_resp_set_hdr(req, "Connection", "close");
        }
        return sendJsonErr(req, errMsg);
    }
    if (isFwUpdate) {
        rtcStaging.forceFwUpdate = forceFw ? RTC_FORCE_FW_MAGIC : 0;
        webLog("Web OTA staged: v%s (%lu bytes, CRC 0x%08lX, force=%d)",
               fwVer, (unsigned long)fwHdr.firmwareSize,
               (unsigned long)fwHdr.firmwareCRC, forceFw ? 1 : 0);
        String resp = "{\"ok\":true,\"version\":\"" + jsonEscape(fwVer) +
                      "\",\"size\":" + String((unsigned long)fwHdr.firmwareSize) + "}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, resp.c_str(), resp.length());
        requestSafeReboot(300);
        return ESP_OK;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleUpload(httpd_req_t* req) {
    char* path = (char*)ps_malloc(512);
    if (!path) path = (char*)malloc(512);
    if (!path) return sendJsonErr(req, "Out of memory", 503);
    QueryParamResult pq = getQueryParam(req, "path", path, 512);
    if (pq == QPARAM_TOO_LONG) {
        free(path);
        return sendJsonErr(req, "Path too long", 414);
    }
    if (pq != QPARAM_OK || path[0] == '\0') {
        free(path);
        return sendJsonErr(req, "Missing path");
    }
    char ovStr[8];
    if (getQueryParam(req, "overwrite", ovStr, sizeof(ovStr)) == QPARAM_TOO_LONG) {
        free(path);
        return sendJsonErr(req, "Parameter too long", 414);
    }
    bool overwrite = (atoi(ovStr) != 0);
    esp_err_t ret = handleUploadCommon(req, path, false, false, overwrite);
    free(path);
    return ret;
}

static esp_err_t handleFwUpdate(httpd_req_t* req) {
    char fStr[8];
    if (getQueryParam(req, "force", fStr, sizeof(fStr)) == QPARAM_TOO_LONG) {
        return sendJsonErr(req, "Parameter too long", 414);
    }
    bool force = (atoi(fStr) != 0);
    // The S3 CAM's own update file name: the SD updater tries it first
    return handleUploadCommon(req, kFwUploadPath, true, force, true);
}

static esp_err_t streamSdFileDownload(httpd_req_t* req, const char* targetPath, const char* safeName) {
    DownloadGuard guard;
    if (!guard.locked) {
        return sendJsonErr(req, "Download already in progress", 409);
    }

    WebJob* beginJob = new WebJob();
    beginJob->type = JOB_DOWNLOAD_BEGIN;
    strlcpy(beginJob->path1, targetPath, sizeof(beginJob->path1));

    char errMsg[96] = {0};
    String sizeJson;
    bool beginTimedOut = false;
    if (!runJob(beginJob, errMsg, sizeof(errMsg), &sizeJson, 30000, nullptr, nullptr, &beginTimedOut)) {
        if (beginTimedOut) {
            WebJob* endJob = new WebJob();
            endJob->type = JOB_DOWNLOAD_END;
            runJob(endJob, nullptr, 0, nullptr, 15000);
        }
        return sendJsonErr(req, errMsg);
    }

    char dispHdr[192];
    snprintf(dispHdr, sizeof(dispHdr), "attachment; filename=\"%s\"", safeName);
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", dispHdr);
    httpd_resp_set_hdr(req, "X-File-Size", sizeJson.c_str());

    bool ok = true;
    while (true) {
        WebJob* chunkJob = new WebJob();
        chunkJob->type = JOB_DOWNLOAD_CHUNK;
        char* chunkBuf = nullptr;
        size_t chunkLen = 0;
        if (!runJob(chunkJob, errMsg, sizeof(errMsg), nullptr, 30000, &chunkBuf, &chunkLen)) {
            ok = false;
            break;
        }
        if (chunkLen == 0) {
            if (chunkBuf) free(chunkBuf);
            break;
        }
        esp_err_t sret = httpd_resp_send_chunk(req, chunkBuf, chunkLen);
        free(chunkBuf);
        if (sret != ESP_OK) {
            ok = false;
            break;
        }
    }

    WebJob* endJob = new WebJob();
    endJob->type = JOB_DOWNLOAD_END;
    runJob(endJob, nullptr, 0, nullptr, 15000);

    if (!ok) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t handleDownload(httpd_req_t* req) {
    char pathBuf[512] = {0};
    QueryParamResult pq = getQueryParam(req, "path", pathBuf, sizeof(pathBuf));
    if (pq == QPARAM_TOO_LONG) {
        return sendJsonErr(req, "Path too long", 414);
    }
    if (pq != QPARAM_OK || pathBuf[0] == '\0') {
        return sendJsonErr(req, "Missing path");
    }

    const char* base = strrchr(pathBuf, '/');
    const char* rawName = base ? (base + 1) : pathBuf;
    if (!rawName[0]) rawName = "download.bin";
    char safeName[128];
    size_t si = 0;
    for (size_t i = 0; rawName[i] && si + 1 < sizeof(safeName); i++) {
        char c = rawName[i];
        if (c == '"' || c == '\\' || (unsigned char)c < 0x20) c = '_';
        safeName[si++] = c;
    }
    safeName[si] = '\0';

    return streamSdFileDownload(req, pathBuf, safeName);
}

static bool parseStrictUint(const char* s, uint32_t* out) {
    if (!s || !isdigit((unsigned char)s[0])) return false;
    uint32_t val = 0;
    for (size_t i = 0; s[i]; i++) {
        if (!isdigit((unsigned char)s[i]) || i > 6) return false;
        val = val * 10U + (uint32_t)(s[i] - '0');
    }
    if (out) *out = val;
    return true;
}

#if HAS_BUS_DIAG
static esp_err_t handleBusLog(httpd_req_t* req) {
    char bootStr[16] = {0};
    QueryParamResult bq = getQueryParam(req, "boot", bootStr, sizeof(bootStr));
    if (bq == QPARAM_TOO_LONG) {
        return sendJsonErr(req, "Parameter too long", 414);
    }
    if (bq == QPARAM_MISSING || bootStr[0] == '\0') {
        WebJob* job = new WebJob();
        job->type = JOB_BUSLOG_LIST;
        char err[96] = {0};
        String out;
        if (!runJob(job, err, sizeof(err), &out)) {
            return sendJsonErr(req, err, 503);
        }
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, out.c_str(), out.length());
    }

    uint32_t bootNum = 0;
    uint32_t curBoot = busLogGetBootNum();
    bool wantLive = (strcasecmp(bootStr, "live") == 0);
    if (!wantLive) {
        if (!parseStrictUint(bootStr, &bootNum) || bootNum == 0 || bootNum > 99999U) {
            return sendJsonErr(req, "Invalid boot number");
        }
        if (bootNum == curBoot) {
            wantLive = true;
        }
    }

    if (wantLive) {
        const size_t kChunkRecs = 256;
        BusLogRecord* recBuf = (BusLogRecord*)ps_malloc(kChunkRecs * sizeof(BusLogRecord));
        if (!recBuf) recBuf = (BusLogRecord*)malloc(kChunkRecs * sizeof(BusLogRecord));
        if (!recBuf) {
            return sendJsonErr(req, "Out of memory", 503);
        }

        uint32_t totalRec = 0, availRec = 0, flushedRec = 0, dropRec = 0;
        busLogGetStats(&totalRec, &availRec, &flushedRec, &dropRec);

        char bootHdr[16];
        char totalHdr[16];
        char dropHdr[16];
        char dispHdr[64];
        snprintf(bootHdr, sizeof(bootHdr), "%lu", (unsigned long)curBoot);
        snprintf(totalHdr, sizeof(totalHdr), "%lu", (unsigned long)totalRec);
        snprintf(dropHdr, sizeof(dropHdr), "%lu", (unsigned long)dropRec);
        snprintf(dispHdr, sizeof(dispHdr), "attachment; filename=\"bus_%04lu.bin\"", (unsigned long)curBoot);

        httpd_resp_set_type(req, "application/octet-stream");
        httpd_resp_set_hdr(req, "Content-Disposition", dispHdr);
        httpd_resp_set_hdr(req, "X-Boot-Num", bootHdr);
        httpd_resp_set_hdr(req, "X-Boot-Records", totalHdr);
        httpd_resp_set_hdr(req, "X-Boot-Dropped", dropHdr);

        uint32_t cursor = 0;
        uint32_t targetEnd = totalRec;
        bool ok = true;
        int emptyTries = 0;
        while (cursor < targetEnd) {
            uint32_t rem = targetEnd - cursor;
            size_t want = (rem < kChunkRecs) ? (size_t)rem : kChunkRecs;
            uint32_t actualStart = cursor;
            uint32_t totalNow = 0;
            size_t got = busLogCopyLiveRange(cursor, recBuf, want, &actualStart, &totalNow);
            if (got == 0) {
                // A mutex timeout used to end the stream cleanly
                // with a short body and a 200. Retry, then abort the
                // response so the client sees a failed download.
                if (++emptyTries < 5) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                    continue;
                }
                ok = false;
                break;
            }
            emptyTries = 0;
            if (httpd_resp_send_chunk(req, (const char*)recBuf, got * sizeof(BusLogRecord)) != ESP_OK) {
                ok = false;
                break;
            }
            cursor = actualStart + (uint32_t)got;
        }
        free(recBuf);
        if (!ok) {
            return ESP_FAIL;
        }
        return httpd_resp_send_chunk(req, nullptr, 0);
    }

    char path[64];
    char safeName[32];
    snprintf(path, sizeof(path), "/esfloppy_log/bus_%04lu.bin", (unsigned long)bootNum);
    snprintf(safeName, sizeof(safeName), "bus_%04lu.bin", (unsigned long)bootNum);
    return streamSdFileDownload(req, path, safeName);
}
#endif

static esp_err_t handleLogsGet(httpd_req_t* req) {
    char hdr[192];
    snprintf(hdr, sizeof(hdr), "FW=%s Slot=%s Mode=%u Uptime=%lus FreeHeap=%u FreePsram=%u\n---\n",
        FIRMWARE_VERSION,
        getOtaRunningLabel(),
        (unsigned)configSettings.emulMode,
        (unsigned long)(millis() / 1000),
        (unsigned)ESP.getFreeHeap(),
        (unsigned)ESP.getFreePsram());
    size_t hdrLen = strlen(hdr);

    size_t len = 0;
    size_t cap = 0;
    if (s_logMutex && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        len = s_logLen;
        cap = s_logCap;
        xSemaphoreGive(s_logMutex);
    }

    size_t total = hdrLen + len;
    char* out = (char*)ps_malloc(total + 1);
    if (!out) out = (char*)malloc(total + 1);
    if (!out) {
        httpd_resp_set_type(req, "text/plain");
        return httpd_resp_send(req, hdr, hdrLen);
    }
    memcpy(out, hdr, hdrLen);
    if (len > 0 && s_logBuf && cap > 0 && s_logMutex && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        size_t curLen = s_logLen;
        if (curLen > len) curLen = len;
        size_t start = (s_logHead + cap - curLen) % cap;
        if (start + curLen <= cap) {
            memcpy(out + hdrLen, s_logBuf + start, curLen);
        } else {
            size_t first = cap - start;
            memcpy(out + hdrLen, s_logBuf + start, first);
            memcpy(out + hdrLen + first, s_logBuf, curLen - first);
        }
        len = curLen;
        xSemaphoreGive(s_logMutex);
    } else {
        len = 0;
    }
    total = hdrLen + len;
    out[total] = '\0';
    httpd_resp_set_type(req, "text/plain");
    esp_err_t ret = httpd_resp_send(req, out, total);
    free(out);
    return ret;
}

static esp_err_t handleLogsClear(httpd_req_t* req) {
    if (!s_logMutex || xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return sendJsonErr(req, "Busy", 503);
    }
    s_logHead = 0;
    s_logLen = 0;
    xSemaphoreGive(s_logMutex);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handleMode(httpd_req_t* req) {
    char mStr[8];
    QueryParamResult mq = getQueryParam(req, "mode", mStr, sizeof(mStr));
    if (mq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    if (mq != QPARAM_OK || mStr[0] == '\0') return sendJsonErr(req, "Missing mode");
    int m = atoi(mStr);
#if ENABLE_MAC_LISA
    if (m < 0 || m > 9 || m == ModeTwiggy) return sendJsonErr(req, "Invalid mode");
#else
    if (!(m == ModeSmartPortHD || m == ModeSmartPortFD || m == ModeSingleDiskII ||
          m == ModeDualDiskII || m == ModeIntDisk3 || m == ModeExtDisk3 ||
          m == ModeApple2Unified
#if ENABLE_SONY
          || m == ModeApple2gsUnified
#endif
          )) {
        return sendJsonErr(req, "Invalid mode for Apple II build");
    }
#endif
    rtcStaging.settings = configSettings;
    rtcStaging.settings.emulMode = (uint32_t)m;
    rtcStaging.magicNumber = RTC_MAGIC_NUMBER;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    requestSafeReboot(300);
    return ESP_OK;
}

#if !ENABLE_MAC_LISA
static esp_err_t handleArmMenu(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_ARM_MENU;
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static bool parseTestOpParam(const char* s, uint8_t* outOp) {
    if (!s || !s[0] || !outOp) return false;
    uint32_t v = 0;
    if (parseStrictUint(s, &v) && v >= TEST_OP_PING && v <= TEST_OP_BOOT) {
        *outOp = (uint8_t)v;
        return true;
    }
    if (strcasecmp(s, "PING") == 0) { *outOp = TEST_OP_PING; return true; }
    if (strcasecmp(s, "SCREEN") == 0) { *outOp = TEST_OP_SCREEN; return true; }
    if (strcasecmp(s, "SP_STATUS") == 0) { *outOp = TEST_OP_SP_STATUS; return true; }
    if (strcasecmp(s, "SP_READ") == 0) { *outOp = TEST_OP_SP_READ; return true; }
    if (strcasecmp(s, "SP_WRITE") == 0) { *outOp = TEST_OP_SP_WRITE; return true; }
    if (strcasecmp(s, "D525_READ") == 0) { *outOp = TEST_OP_D525_READ; return true; }
    if (strcasecmp(s, "D525_WRITE") == 0) { *outOp = TEST_OP_D525_WRITE; return true; }
    if (strcasecmp(s, "SEEK_SWEEP") == 0) { *outOp = TEST_OP_SEEK_SWEEP; return true; }
    if (strcasecmp(s, "MIX") == 0) { *outOp = TEST_OP_MIX; return true; }
    if (strcasecmp(s, "BOOT") == 0) { *outOp = TEST_OP_BOOT; return true; }
    return false;
}

static esp_err_t handleTestArm(httpd_req_t* req) {
    char onStr[8] = {0};
    bool arm = true;
    QueryParamResult q = getQueryParam(req, "on", onStr, sizeof(onStr));
    if (q == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    if (q == QPARAM_OK && onStr[0] != '\0') {
        arm = (atoi(onStr) != 0);
    }
    WebJob* job = new WebJob();
    job->type = JOB_TEST_ARM;
    job->flag = arm;
    char err[96] = {0};
    String out;
    if (!runJob(job, err, sizeof(err), &out)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.c_str(), out.length());
}

static esp_err_t handleTestJob(httpd_req_t* req) {
    char opStr[24] = {0};
    QueryParamResult oq = getQueryParam(req, "op", opStr, sizeof(opStr));
    if (oq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    uint8_t op = 0;
    if (oq != QPARAM_OK || !parseTestOpParam(opStr, &op)) {
        return sendJsonErr(req, "Invalid or missing op");
    }

    WebJob* job = new WebJob();
    job->type = JOB_TEST_JOB;
    memset(&job->testReq, 0, sizeof(job->testReq));
    job->testReq.op = op;
    job->testReq.unit = 1;
    job->testReq.slot = SP_SLOT_BASE;
    job->testReq.count = 1;

    char buf[32];
    if (getQueryParam(req, "unit", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t u = 0;
        if (!parseStrictUint(buf, &u) || u > 255U) { delete job; return sendJsonErr(req, "Invalid unit"); }
        job->testReq.unit = (uint8_t)u;
    }
    if (getQueryParam(req, "slot", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t s = 0;
        if (!parseStrictUint(buf, &s) || s > 255U) { delete job; return sendJsonErr(req, "Invalid slot"); }
        job->testReq.slot = (uint8_t)s;
    }
    if (getQueryParam(req, "lba", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t l = 0;
        if (!parseStrictUint(buf, &l)) { delete job; return sendJsonErr(req, "Invalid lba"); }
        job->testReq.startLba = l;
    } else if (getQueryParam(req, "track", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t t = 0;
        if (!parseStrictUint(buf, &t)) { delete job; return sendJsonErr(req, "Invalid track"); }
        job->testReq.startLba = t;
    }
    if (getQueryParam(req, "count", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t c = 0;
        if (!parseStrictUint(buf, &c) || c > 65535U) { delete job; return sendJsonErr(req, "Invalid count"); }
        job->testReq.count = (uint16_t)c;
    }
    if (getQueryParam(req, "seed", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t sd = 0;
        if (!parseStrictUint(buf, &sd)) { delete job; return sendJsonErr(req, "Invalid seed"); }
        job->testReq.seed = sd;
    }
    if (getQueryParam(req, "flags", buf, sizeof(buf)) == QPARAM_OK && buf[0]) {
        uint32_t fl = 0;
        if (!parseStrictUint(buf, &fl) || fl > 255U) { delete job; return sendJsonErr(req, "Invalid flags"); }
        job->testReq.flags = (uint8_t)fl;
    }
    char pathRaw[256] = {0};
    QueryParamResult pq = getQueryParam(req, "path", pathRaw, sizeof(pathRaw));
    if (pq == QPARAM_TOO_LONG) { delete job; return sendJsonErr(req, "Path too long", 414); }
    if (pq == QPARAM_OK && pathRaw[0]) {
        if (!canonicalizePath(pathRaw, job->testReq.path, sizeof(job->testReq.path))) {
            delete job;
            return sendJsonErr(req, "Invalid path");
        }
    }

    char err[96] = {0};
    String out;
    if (!runJob(job, err, sizeof(err), &out)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.c_str(), out.length());
}

static esp_err_t handleTestResult(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_TEST_RESULT;
    char err[96] = {0};
    String out;
    if (!runJob(job, err, sizeof(err), &out)) return sendJsonErr(req, err, 503);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.c_str(), out.length());
}
#endif

static esp_err_t handleWifiGet(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_READ_WIFI;
    char err[96] = {0};
    String out;
    if (!runJob(job, err, sizeof(err), &out)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.c_str(), out.length());
}

static esp_err_t handleWifiPost(httpd_req_t* req) {
    WebJob* job = new WebJob();
    job->type = JOB_SAVE_WIFI;
    if (getQueryParam(req, "ssid", job->path1, sizeof(job->path1)) == QPARAM_TOO_LONG ||
        getQueryParam(req, "pass", job->path2, sizeof(job->path2)) == QPARAM_TOO_LONG) {
        delete job;
        return sendJsonErr(req, "WiFi parameter too long", 414);
    }
    char err[96] = {0};
    if (!runJob(job, err, sizeof(err), nullptr)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    requestSafeReboot(300);
    return ESP_OK;
}

static esp_err_t handleSettingsPost(httpd_req_t* req) {
    char bnameRaw[32] = {0};
    char autoStr[16] = {0};
    QueryParamResult bq = getQueryParam(req, "boardName", bnameRaw, sizeof(bnameRaw));
    if (bq == QPARAM_TOO_LONG) return sendJsonErr(req, "Board name too long", 414);
    QueryParamResult aq = getQueryParam(req, "autoBoot", autoStr, sizeof(autoStr));
    if (aq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    char pin9Str[8] = {0};
    QueryParamResult pq = getQueryParam(req, "pin9d2", pin9Str, sizeof(pin9Str));
    if (pq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    char menuStr[8] = {0};
    QueryParamResult mq = getQueryParam(req, "bootMenu", menuStr, sizeof(menuStr));
    if (mq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    char upperStr[8] = {0};
    QueryParamResult uq = getQueryParam(req, "menuUpper", upperStr, sizeof(upperStr));
    if (uq == QPARAM_TOO_LONG) return sendJsonErr(req, "Parameter too long", 414);
    if (bq == QPARAM_MISSING && aq == QPARAM_MISSING && pq == QPARAM_MISSING && mq == QPARAM_MISSING &&
        uq == QPARAM_MISSING) {
        return sendJsonErr(req, "Missing settings parameters");
    }
    uint8_t upperSet = 0;
    if (uq == QPARAM_OK) {
        if (strcmp(upperStr, "0") == 0) {
            upperSet = 1;
        } else if (strcmp(upperStr, "1") == 0) {
            upperSet = 2;
        } else {
            return sendJsonErr(req, "menuUpper must be 0 or 1");
        }
    }
    uint8_t menuSet = 0;
    if (mq == QPARAM_OK) {
        if (strcmp(menuStr, "0") == 0) {
            menuSet = 1;
        } else if (strcmp(menuStr, "1") == 0) {
            menuSet = 2;
        } else {
            return sendJsonErr(req, "bootMenu must be 0 or 1");
        }
    }
    uint8_t pin9Set = 0;
    if (pq == QPARAM_OK) {
        if (strcmp(pin9Str, "0") == 0) {
            pin9Set = 1;
        } else if (strcmp(pin9Str, "1") == 0) {
            pin9Set = 2;
        } else {
            return sendJsonErr(req, "pin9d2 must be 0 or 1");
        }
    }

    char bnameNorm[25] = {0};
    if (bq == QPARAM_OK) {
        if (!normalizeBoardName(bnameRaw, bnameNorm, sizeof(bnameNorm))) {
            return sendJsonErr(req, "Board name must be 1 to 24 chars: a-z, 0-9, hyphen, no edge hyphen");
        }
    }

    uint32_t autoSec = 0;
    bool setAuto = (aq == QPARAM_OK);
    if (setAuto) {
        if (!parseStrictUint(autoStr, &autoSec) ||
            (autoSec != 0 && autoSec != 3 && autoSec != 5 && autoSec != 10)) {
            return sendJsonErr(req, "Auto-boot timeout must be 0, 3, 5, or 10");
        }
    }

    WebJob* job = new WebJob();
    job->type = JOB_SAVE_SETTINGS;
    if (bq == QPARAM_OK) {
        strlcpy(job->path1, bnameNorm, sizeof(job->path1));
    }
    job->flag = setAuto;
    job->drive = (int)autoSec;
    job->pin9Set = pin9Set;
    job->menuSet = menuSet;
    job->upperSet = upperSet;

    char err[96] = {0};
    String out;
    if (!runJob(job, err, sizeof(err), &out)) return sendJsonErr(req, err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, out.length() ? out.c_str() : "{\"ok\":true}");
}

static esp_err_t handleReboot(httpd_req_t* req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    requestSafeReboot(300);
    return ESP_OK;
}

#if ENABLE_OLED_UI
static void registerWsClient(int fd) {
    taskENTER_CRITICAL(&s_wsMux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_wsFds[i] == fd) {
            taskEXIT_CRITICAL(&s_wsMux);
            return;
        }
    }
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_wsFds[i] < 0) {
            s_wsFds[i] = fd;
            taskEXIT_CRITICAL(&s_wsMux);
            return;
        }
    }
    for (int i = 0; i < MAX_WS_CLIENTS - 1; i++) {
        s_wsFds[i] = s_wsFds[i + 1];
    }
    s_wsFds[MAX_WS_CLIENTS - 1] = fd;
    taskEXIT_CRITICAL(&s_wsMux);
}

static void handleWsClose(httpd_handle_t hd, int sockfd) {
    (void)hd;
    taskENTER_CRITICAL(&s_wsMux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_wsFds[i] == sockfd) {
            s_wsFds[i] = -1;
        }
    }
    taskEXIT_CRITICAL(&s_wsMux);
    close(sockfd);
}

static void wsBroadcastWork(void* arg) {
    (void)arg;
    taskENTER_CRITICAL(&s_wsMux);
    s_wsWorkPending = false;
    int fds[MAX_WS_CLIENTS];
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        fds[i] = s_wsFds[i];
    }
    taskEXIT_CRITICAL(&s_wsMux);

    if (!s_httpd) return;

    uint8_t frameCopy[1024];
    if (!s_statusMutex || xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        oledFrameDirty = true;
        return;
    }
    memcpy(frameCopy, s_oledSnapshot, 1024);
    xSemaphoreGive(s_statusMutex);

    httpd_ws_frame_t pkt = {};
    pkt.final = true;
    pkt.fragmented = false;
    pkt.type = HTTPD_WS_TYPE_BINARY;
    pkt.payload = frameCopy;
    pkt.len = 1024;

    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (fds[i] < 0) continue;
        if (httpd_ws_get_fd_info(s_httpd, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET) {
            taskENTER_CRITICAL(&s_wsMux);
            if (s_wsFds[i] == fds[i]) s_wsFds[i] = -1;
            taskEXIT_CRITICAL(&s_wsMux);
            continue;
        }
        esp_err_t err = httpd_ws_send_frame_async(s_httpd, fds[i], &pkt);
        if (err != ESP_OK) {
            webLog("WS send failed fd=%d err=0x%x", fds[i], (unsigned)err);
            taskENTER_CRITICAL(&s_wsMux);
            if (s_wsFds[i] == fds[i]) s_wsFds[i] = -1;
            taskEXIT_CRITICAL(&s_wsMux);
        }
    }
}

static esp_err_t handleWs(httpd_req_t* req) {
    if (req->method == HTTP_GET) {
        // The server has already answered the upgrade when this runs, so a cross-origin
        // page's socket can't get a 403: fail here and the server closes it at once.
        if (!hostIsTrusted(req, s_bootBoardName) || !requestOriginOk(req)) {
            webLog("WS upgrade from another origin or unknown Host refused, closing fd=%d", httpd_req_to_sockfd(req));
            return ESP_FAIL;
        }
        int fd = httpd_req_to_sockfd(req);
        // A plain GET without the Upgrade header reaches this handler too. It is no WebSocket,
        // so answer it and keep it off the client list, where it would push out a real client
        if (httpd_ws_get_fd_info(req->handle, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            httpd_resp_set_hdr(req, "Connection", "close");
            return sendJsonErr(req, "WebSocket upgrade required");
        }
        registerWsClient(fd);
        return ESP_OK;
    }
    registerWsClient(httpd_req_to_sockfd(req));
    httpd_ws_frame_t pkt = {};
    pkt.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t ret = httpd_ws_recv_frame(req, &pkt, 0);
    if (ret != ESP_OK) return ret;
    if (pkt.len > 64) {
        webLog("WS frame too large (%u bytes), closing fd=%d", (unsigned)pkt.len, httpd_req_to_sockfd(req));
        return ESP_FAIL;
    }
    if (pkt.len == 0) return ESP_OK;
    uint8_t buf[65];
    pkt.payload = buf;
    ret = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (ret != ESP_OK) return ret;
    buf[pkt.len] = '\0';
    const char* msg = (const char*)buf;
    if (strcmp(msg, "sync") == 0) {
        uint8_t frameCopy[1024];
        if (s_statusMutex && xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            memcpy(frameCopy, s_oledSnapshot, 1024);
            xSemaphoreGive(s_statusMutex);
            httpd_ws_frame_t framePkt = {};
            framePkt.final = true;
            framePkt.fragmented = false;
            framePkt.type = HTTPD_WS_TYPE_BINARY;
            framePkt.payload = frameCopy;
            framePkt.len = 1024;
            httpd_ws_send_frame(req, &framePkt);
        }
        oledFrameDirty = true;
    }
    else if (strcmp(msg, "btn:p") == 0) triggerVirtualButton(0, 100);
    else if (strcmp(msg, "btn:s") == 0) triggerVirtualButton(1, 100);
    else if (strcmp(msg, "btn:n") == 0) triggerVirtualButton(2, 100);
    else if (strcmp(msg, "btn:hold-s") == 0) triggerVirtualButton(1, 750);
    return ESP_OK;
}
#endif

static bool isHiddenEntry(FatFile& entry, const char* name, bool inRoot) {
    if (!name || name[0] == '\0' || name[0] == '.') return true;
    if (inRoot && strcasecmp(name, kWifiFilePath + 1) == 0) return true;
    if (inRoot) {
        for (const char* path : kUploadWorkFiles) {
            if (strcasecmp(name, path + 1) == 0) return true;
        }
    }
    if (entry.isHidden() || entry.isSystem()) return true;
    if (strcasecmp(name, "System Volume Information") == 0) return true;
    if (strcasecmp(name, "$RECYCLE.BIN") == 0) return true;
    if (strcasecmp(name, "RECYCLER") == 0) return true;
    return false;
}

static void updateStatusSnapshot(bool drivesIdle, uint32_t waitMs = 0);

static const char* openResultStr(OpenResult res) {
    switch (res) {
        case ResultFailedOpen: return "Failed to open image";
        case ResultTooFragmented: return "Image too fragmented";
        case ResultInvalidTagSize: return "Invalid DC42 tag size";
        case ResultInvalidDiskEncoding: return "Incompatible image encoding";
        case ResultInvalidDiskFormat: return "Incompatible image format";
        case ResultDARTNotSupported: return "DART images not supported";
        case ResultInvalidImageSize: return "Invalid image size for mode";
        case ResultBadPartitionMap: return "Bad APM partition map";
        case ResultNoHFSPartition: return "No valid HFS partition";
        case ResultWozBadHeader: return "Invalid WOZ header";
        case ResultWozFluxNotSupported: return "WOZ3 FLUX tracks not supported";
        case ResultWozWrongDiskType: return "Wrong WOZ disk type";
        case ResultWozTrackTooLarge: return "WOZ track too large";
        case ResultWozBadCRC: return "WOZ bad CRC";
        default: return "Open failed";
    }
}

#if !ENABLE_MAC_LISA
// Writes the unwritten track data of every mounted real Disk II and 3.5" image to the card
static bool flushRealDrives(char* err, size_t errSize) {
    for (int d = 0; d < MAX_DRIVE_SLOTS; d++) {
        if (d >= SP_SLOT_BASE && d < SONY_SLOT_BASE) continue;
        if (diskMetadataPointers[d]->diskInserted && !diskMetadataPointers[d]->virtualMenu) {
            if (!sdTaskPostEject((uint32_t)d, EjectFlush, 2000)) {
                snprintf(err, errSize, "Drive %d busy, flush timed out", d + 1);
                return false;
            }
            uint32_t startMs = millis();
            bool flushed = false;
            while ((millis() - startMs) < 2000) {
                pumpSdTaskCommand(s_params);
                if (getTrackParams(d)->ejectRequested == EjectNone &&
                    !s_params->sdTaskInterface->start &&
                    s_params->sdTaskInterface->finished) {
                    flushed = true;
                    break;
                }
                vTaskDelay(1);
            }
            if (!flushed) {
                snprintf(err, errSize, "Drive %d busy, flush timed out", d + 1);
                return false;
            }
        }
    }
    return true;
}

// Flush the drives, then put the boot menu back on them. Used by JOB_ARM_MENU and by Boot
// Menu On.
static bool flushAndReArmMenu(char* err, size_t errSize) {
    if (!flushRealDrives(err, errSize)) return false;
    // Core 1 is held for the slot swap; a timeout, or new unwritten track data since the
    // flush, leaves every slot as it was, and an armed test agent armed
    if (!menuReArmVirtualDisks()) {
        snprintf(err, errSize, "Drive busy, try again");
        return false;
    }
    menuTestReset();
    return true;
}

// Mount the saved disks now (Boot Menu Off with the menu up). The commit holds Core 1 and
// refuses while a drive still has an eject running or unwritten track data; Core 1 finishes
// that once released, so retry for up to 3 s.
static bool commitBootMountsNow() {
    uint32_t startMs = millis();
    while (true) {
        if (menuCommitBootMounts()) return true;
        if ((millis() - startMs) >= 3000) return false;
        pumpSdTaskCommand(s_params);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
#endif

// Checks that an upload may write to the target canon, at the start and again at the end
static bool checkUploadTarget(const char* canon, bool overwrite, char* err, size_t errSize) {
    // Refuse a name that SdFat cannot create now, not after all the data was sent
    const char* name = strrchr(canon, '/') + 1;
    if (strlen(name) > 255) {
        snprintf(err, errSize, "File name too long");
        return false;
    }
    for (const char* c = name; *c; c++) {
        if ((unsigned char)*c >= 0x80 || strchr("\"*:<>?|", *c)) {
            snprintf(err, errSize, "File name must be plain ASCII without \" * : < > ? |");
            return false;
        }
    }
    if (isWifiFile(canon) || isUploadWorkFile(canon)) {
        snprintf(err, errSize, "Protected file");
        return false;
    }
    if (isPathMounted(canon)) {
        snprintf(err, errSize, "Cannot overwrite mounted image");
        return false;
    }
    if (isBeingDownloaded(canon)) {
        snprintf(err, errSize, "File is being downloaded");
        return false;
    }
    // The data goes to a staging file in the root, so check that the target folder exists
    const char* slash = strrchr(canon, '/');
    if (slash && slash != canon) {
        char parent[512];
        size_t parentLen = (size_t)(slash - canon);
        memcpy(parent, canon, parentLen);
        parent[parentLen] = '\0';
        FatFile dir;
        bool dirOk = dir.open(parent, O_RDONLY) && dir.isDir();
        dir.close();
        if (!dirOk) {
            snprintf(err, errSize, "Folder not found");
            return false;
        }
    }
    FatFile existing;
    bool exists = existing.open(canon, O_RDONLY);
    bool isDir = exists && existing.isDir();
    existing.close();
    if (isDir) {
        snprintf(err, errSize, "Target is a folder");
        return false;
    }
    if (exists && !overwrite) {
        snprintf(err, errSize, "File exists");
        return false;
    }
    return true;
}

// Cluster that starts at a sector given by FatFile::firstSector(). An empty file has none
static uint32_t sectorToCluster(uint32_t sector) {
    return sector ? ((sector - SDCard.dataStartSector()) >> SDCard.sectorsPerClusterShift()) + 2 : 0;
}

// What a directory entry says about a file: where its data starts and how long it is
struct EntryData {
    bool exists;    // False too when the folder of the file could not be opened
    bool readError; // The folder could not be read through, so the file may be there after all
    bool isFile;
    uint32_t sector;
    uint32_t size;
};

// Opens the folder that holds canon, which starts with a '/'
static bool openParent(const char* canon, FatFile* dir) {
    const char* slash = strrchr(canon, '/');
    char parent[512];
    size_t parentLen = (slash == canon) ? 1 : (size_t)(slash - canon);
    if (parentLen >= sizeof(parent)) return false;
    memcpy(parent, canon, parentLen);
    parent[parentLen] = '\0';
    return dir->open(parent, O_RDONLY) && dir->isDir();
}

// True when a read error, and not a missing folder, can be why the folder of canon did not open
static bool folderReadFailed(const char* canon) {
    FatFile level[2];
    int now = 0;
    if (!level[0].open("/", O_RDONLY)) return true;
    const char* name = canon + 1;
    while (const char* slash = strchr(name, '/')) {
        char part[256];
        size_t len = (size_t)(slash - name);
        if (len >= sizeof(part)) return false;
        memcpy(part, name, len);
        part[len] = '\0';
        FatFile& next = level[1 - now];
        next.close();
        if (!next.open(&level[now], part, O_RDONLY)) return level[now].getError() != 0;
        if (!next.isDir()) return false;
        now = 1 - now;
        name = slash + 1;
    }
    return true; // Every folder is there now, so the first try met a read error
}

static EntryData lookUpEntry(const char* canon) {
    EntryData d = {};
    FatFile dir;
    FatFile f;
    if (!openParent(canon, &dir)) {
        d.readError = folderReadFailed(canon);
    } else if (!f.open(&dir, strrchr(canon, '/') + 1, O_RDONLY)) {
        d.readError = dir.getError() != 0;
    } else {
        d.exists = true;
        d.isFile = f.isFile();
        d.sector = f.firstSector();
        d.size = d.isFile ? f.fileSize() : 0;
        f.close();
    }
    dir.close();
    return d;
}

// A read error while SdFat compares a long name looks like a missing file, with no error flag. So
// only a second look that finds nothing either counts
static EntryData readEntryData(const char* canon) {
    EntryData d = lookUpEntry(canon);
    return (d.exists || d.readError) ? d : lookUpEntry(canon);
}

static bool sameData(const EntryData& d, uint32_t sector, uint32_t size) {
    return d.exists && d.isFile && d.sector == sector && d.size == size;
}

// True when the clusters of an existing file are marked free. SdFat frees them before it deletes
// the entry, so a power loss in a remove leaves this. Other files may take those clusters, and
// SdFat can neither remove nor truncate such a file. After a read error it says free too: the
// callers then leave the clusters alone, which at worst wastes their space
static bool chainIsFreed(uint32_t firstSector) {
    if (firstSector == 0) return false;
    uint32_t next = 0;
    int8_t res = SDCard.dbgFat(sectorToCluster(firstSector), &next);
    return res < 0 || (res == 1 && next == 0);
}

// The card sector that holds the directory entry number dirIndex of canon's folder, or 0
static uint32_t findEntrySector(const char* canon, uint32_t dirIndex) {
    uint32_t sectorInDir = dirIndex / (512 / sizeof(DirFat_t));
    uint32_t cluster = 0;
    if (strrchr(canon, '/') != canon) {
        FatFile dir;
        if (openParent(canon, &dir)) cluster = sectorToCluster(dir.firstSector());
        dir.close();
    } else if (SDCard.fatType() == 32) {
        cluster = SDCard.rootDirStart();
    } else {
        // The FAT16 root folder is not in a cluster chain
        return SDCard.rootDirStart() + sectorInDir;
    }
    for (uint32_t skip = sectorInDir >> SDCard.sectorsPerClusterShift(); skip > 0 && cluster >= 2; skip--) {
        uint32_t next = 0;
        if (SDCard.dbgFat(cluster, &next) != 1) return 0;
        cluster = next;
    }
    if (cluster < 2) return 0;
    return SDCard.dataStartSector() + ((cluster - 2) << SDCard.sectorsPerClusterShift()) +
           (sectorInDir & (SDCard.sectorsPerCluster() - 1));
}

// Reads the card sector that holds the directory entry of canon into buf. Returns the entry in
// buf, or nullptr unless the sector holds the very entry that SdFat sees. SdFat's sector cache is
// written back and dropped, so SdFat reads the sector from the card again after it was changed
static DirFat_t* loadEntrySector(const char* canon, uint8_t* buf, uint32_t* sector) {
    FatFile f;
    if (!f.open(canon, O_RDONLY)) return nullptr;
    DirFat_t current;
    bool ok = f.dirEntry(&current);
    uint32_t dirIndex = f.dirIndex();
    f.close();
    if (!ok) return nullptr;
    *sector = findEntrySector(canon, dirIndex);
    if (*sector == 0 || !SDCard.cacheClear() || !card->readSector(*sector, buf)) return nullptr;
    DirFat_t* entry = (DirFat_t*)buf + dirIndex % (512 / sizeof(DirFat_t));
    return (memcmp(entry, &current, sizeof(current)) == 0) ? entry : nullptr;
}

static uint8_t s_entryBuf[512] __attribute__((aligned(4))); // Only used on the SD task

// Writes the FAT entry of a cluster, in both copies. SdFat has no public call for it
static bool putFatEntry(uint32_t cluster, uint32_t value) {
    const bool fat32 = SDCard.fatType() == 32;
    const uint32_t sector = SDCard.fatStartSector() + (fat32 ? cluster >> 7 : cluster >> 8);
    if (!SDCard.cacheClear() || !card->readSector(sector, s_entryBuf)) return false;
    if (fat32) {
        uint8_t* entry = s_entryBuf + (cluster & 127) * 4;
        setLe32(entry, (getLe32(entry) & 0xF0000000) | (value & 0x0FFFFFFF)); // The top 4 bits are reserved
    } else {
        setLe16(s_entryBuf + (cluster & 255) * 2, (uint16_t)value);
    }
    return card->writeSector(sector, s_entryBuf) && card->writeSector(sector + SDCard.sectorsPerFat(), s_entryBuf);
}

// Makes sure that the folder of canon has room for the entries of that name. SdFat links a new
// cluster to a full folder before it clears the cluster, so a power loss between the two shows
// old data as files, whose clusters belong to other files. Here the cluster is cleared
// first. False after a card error. With no cluster left it says true: SdFat then cannot grow the
// folder either, and may still find room for a short name
static bool makeRoomForName(const char* canon) {
    uint32_t tail = 0;
    const size_t need = (strlen(strrchr(canon, '/') + 1) + 12) / 13 + 1;
    size_t room = 0;
    {
        FatFile dir;
        if (!openParent(canon, &dir)) return false;
        if (dir.isRootFixed()) return true; // The FAT16 root folder cannot grow
        tail = (strrchr(canon, '/') == canon) ? SDCard.rootDirStart() : sectorToCluster(dir.firstSector());
        bool atEnd = false;
        uint32_t index = 0;
        for (; index < 65536; index++) {
            DirFat_t entry;
            int got = dir.read(&entry, sizeof(entry));
            if (got < 0) return false;
            if (got != (int)sizeof(entry)) break;
            atEnd = atEnd || entry.name[0] == FAT_NAME_FREE;
            room = (atEnd || entry.name[0] == FAT_NAME_DELETED) ? room + 1 : 0;
            if (room >= need) return true;
        }
        if (index >= 65536) return true; // As big as a folder can be: SdFat refuses the name
    }
    while (true) {
        uint32_t next = 0;
        int8_t res = SDCard.dbgFat(tail, &next);
        if (res < 0 || (res == 1 && next < 2)) return false;
        if (res == 0) break;
        tail = next;
    }
    const uint32_t last = SDCard.clusterCount() + 1;
    const uint32_t perCluster = SDCard.sectorsPerCluster();
    for (; room < need; room += perCluster * (512 / sizeof(DirFat_t))) {
        uint32_t cluster = tail;
        while (true) {
            cluster = (cluster >= last) ? 2 : cluster + 1;
            if (cluster == tail) return true; // Card full
            uint32_t value = 0;
            int8_t res = SDCard.dbgFat(cluster, &value);
            if (res < 0) return false;
            if (res == 1 && value == 0) break;
        }
        if (!SDCard.cacheClear()) return false;
        memset(s_entryBuf, 0, sizeof(s_entryBuf));
        const uint32_t sector = SDCard.dataStartSector() + ((cluster - 2) << SDCard.sectorsPerClusterShift());
        for (uint32_t i = 0; i < perCluster; i++) {
            if (!card->writeSector(sector + i, s_entryBuf)) return false;
        }
        // A power loss between these two costs one cluster of space, no more
        if (!putFatEntry(cluster, 0x0FFFFFFF) || !putFatEntry(tail, cluster)) return false;
        tail = cluster;
    }
    return true;
}

static void setEntryCluster(DirFat_t* entry, uint32_t cluster) {
    setLe16(entry->firstClusterLow, (uint16_t)(cluster & 0xFFFF));
    setLe16(entry->firstClusterHigh, (uint16_t)(cluster >> 16));
}

// Points an existing file at other data, in one sector write, so a power loss leaves either the
// old or the new state. SdFat has no call for this. No handle that may write the entry back later
// can be open on it
static bool setEntryData(const char* canon, uint32_t firstSector, uint32_t size) {
    uint32_t sector = 0;
    DirFat_t* entry = loadEntrySector(canon, s_entryBuf, &sector);
    if (!entry || (entry->attributes & FS_ATTRIB_DIRECTORY)) return false;
    setEntryCluster(entry, sectorToCluster(firstSector));
    setLe32(entry->fileSize, size);
    return card->writeSector(sector, s_entryBuf);
}

// Makes the entry canon stand for what the entry "from" stands for: data, size, dates and
// attributes, all but the name. One sector write, like setEntryData
static bool copyEntryTo(const char* canon, const DirFat_t& from) {
    uint32_t sector = 0;
    DirFat_t* entry = loadEntrySector(canon, s_entryBuf, &sector);
    if (!entry) return false;
    entry->attributes = from.attributes;
    // The rest, after the name and the byte that holds its upper and lower case
    const size_t rest = offsetof(DirFat_t, createTimeMs);
    memcpy((uint8_t*)entry + rest, (const uint8_t*)&from + rest, sizeof(DirFat_t) - rest);
    return card->writeSector(sector, s_entryBuf);
}

// Turns a file or folder into an empty file, in one sector write. Its clusters stay allocated.
// A folder entry must never be left without a cluster: that would stand for the root folder
static bool blankEntry(const char* canon) {
    uint32_t sector = 0;
    DirFat_t* entry = loadEntrySector(canon, s_entryBuf, &sector);
    if (!entry) return false;
    entry->attributes = FS_ATTRIB_ARCHIVE;
    setEntryCluster(entry, 0);
    setLe32(entry->fileSize, 0);
    return card->writeSector(sector, s_entryBuf);
}

// Removes an upload work file. If its clusters are free already, or belong to the file sharedWith
// as well (or that file cannot be read), only the entry goes. False when the work file is still
// there, or may be
static bool dropWorkFile(const char* path, const char* sharedWith) {
    EntryData d = readEntryData(path);
    if (!d.exists) return !d.readError;
    bool entryOnly = chainIsFreed(d.sector);
    if (!entryOnly && sharedWith && d.sector != 0) {
        EntryData other = readEntryData(sharedWith);
        entryOnly = !other.exists || other.sector == d.sector;
    }
    // The entry lets go of its clusters before they are freed, see deleteEntry
    FatFile f;
    if (!entryOnly && !f.open(path, O_RDWR)) return false;
    if (!blankEntry(path)) return false;
    return entryOnly ? SDCard.remove(path) : f.remove(); // f still knows the clusters
}

// The contents of kUploadJournalPath
struct UploadJournal {
    char magic[8];
    uint32_t newSector; // The staged data
    uint32_t newSize;
    uint32_t oldSector; // What the target held before, 0 and 0 if it was made for this upload
    uint32_t oldSize;
    uint32_t isFw;      // The staging file is kFwTempPath, not kUploadTempPath
    char dest[512];
    // A rename or a new folder: the entry that dest takes over from. Empty for an upload, whose
    // journal ends before this field, as in firmware without it
    char src[512];
};
static const char kJournalMagic[8] = "ESFUPJ1";
static const char kMoveJournalMagic[8] = "ESFUPJ2";
static const size_t kUploadJournalSize = offsetof(UploadJournal, src);
static UploadJournal s_journal; // Only used on the SD task. Too big for its stack
// The upload that left a journal was reported as failed. It must not be put in place later, over
// what a drive wrote to the old file since
static bool s_uploadFailed = false;

// True when it is certain that no journal is left
static bool isJournalGone() {
    EntryData d = readEntryData(kUploadJournalPath);
    return !d.exists && !d.readError;
}

static bool writeUploadJournal(const UploadJournal& j) {
    if (!dropWorkFile(kUploadJournalPath, nullptr) || !makeRoomForName(kUploadJournalPath)) return false;
    File32 f;
    if (!f.open(kUploadJournalPath, O_WRONLY | O_CREAT | O_EXCL)) return false;
    const size_t size = j.src[0] ? sizeof(j) : kUploadJournalSize;
    bool ok = (f.write(&j, size) == size) && f.sync();
    f.close();
    if (!ok) dropWorkFile(kUploadJournalPath, nullptr);
    return ok;
}

enum JournalState { JournalNone, JournalValid, JournalBad, JournalUnreadable };

static JournalState readUploadJournal(UploadJournal* j) {
    EntryData d = readEntryData(kUploadJournalPath);
    if (d.readError) return JournalUnreadable;
    // The size goes in last, so an empty journal is one that was not finished
    if (!d.exists || d.size == 0) return JournalNone;
    const bool isMove = (d.size == sizeof(*j));
    if (!isMove && d.size != kUploadJournalSize) return JournalBad;
    memset(j, 0, sizeof(*j));
    File32 f;
    bool ok = f.open(kUploadJournalPath, O_RDONLY) && f.read(j, d.size) == (int)d.size;
    f.close();
    if (!ok) return JournalUnreadable;
    if (memcmp(j->magic, isMove ? kMoveJournalMagic : kJournalMagic, sizeof(j->magic)) != 0 ||
        j->dest[0] != '/' || !memchr(j->dest, '\0', sizeof(j->dest))) {
        return JournalBad;
    }
    if (isMove && (j->src[0] != '/' || !memchr(j->src, '\0', sizeof(j->src)))) return JournalBad;
    return JournalValid;
}

// Deletes the long name entries in the folder of canon that belong to no file. A power loss or a
// card error leaves them, and SdFat then cannot make a file of that name
static void clearOrphanNames(const char* canon) {
    struct NamePart {
        uint16_t index;
        uint8_t order;
        uint8_t checksum;
    };
    static NamePart parts[40]; // Only used on the SD task. One name takes up to 20
    size_t count = 0;
    FatFile dir;
    if (!openParent(canon, &dir)) return;
    bool atEnd = false;
    for (uint32_t index = 0; !atEnd && index < 65536; index++) {
        DirFat_t entry;
        int got = dir.read(&entry, sizeof(entry));
        if (got < 0) return;
        atEnd = got != (int)sizeof(entry) || entry.name[0] == FAT_NAME_FREE;
        const bool deleted = !atEnd && entry.name[0] == FAT_NAME_DELETED;
        if (!atEnd && !deleted && entry.attributes == FAT_ATTRIB_LONG_NAME) {
            const DirLfn_t* part = (const DirLfn_t*)&entry;
            if (count == sizeof(parts) / sizeof(parts[0])) {
                memmove(&parts[0], &parts[1], sizeof(parts) - sizeof(parts[0]));
                count--;
            }
            parts[count++] = {(uint16_t)index, part->order, part->checksum};
            continue;
        }
        // The parts right before a file are its own: 1, 2, 3... back to the one marked as last
        size_t own = 0;
        if (!atEnd && !deleted) {
            uint8_t sum = 0;
            for (uint8_t c : entry.name) sum = (uint8_t)(((sum & 1) << 7) + (sum >> 1) + c);
            for (size_t k = 1; k <= count && own == 0; k++) {
                const NamePart& part = parts[count - k];
                if (part.checksum != sum || (part.order & 0x1F) != k) break;
                if (part.order & FAT_ORDER_LAST_LONG_ENTRY) own = k;
            }
        }
        for (size_t i = 0; i + own < count; i++) {
            uint32_t sector = findEntrySector(canon, parts[i].index);
            if (sector == 0 || !SDCard.cacheClear() || !card->readSector(sector, s_entryBuf)) return;
            DirLfn_t* part = (DirLfn_t*)s_entryBuf + parts[i].index % (512 / sizeof(DirLfn_t));
            if (part->attributes != FAT_ATTRIB_LONG_NAME || part->order != parts[i].order ||
                part->checksum != parts[i].checksum) {
                return;
            }
            part->order = FAT_NAME_DELETED;
            if (!card->writeSector(sector, s_entryBuf)) return;
        }
        count = 0;
    }
}

// Makes the empty file that a new upload goes to
static bool makeEmptyTarget(const char* dest) {
    // Orphan parts of the same name can hide the new entry now, or later, when another file takes
    // the free entry between them. A card error while the file is made leaves some too
    for (int tries = 0; tries < 2; tries++) {
        clearOrphanNames(dest);
        if (readEntryData(dest).exists) return tries > 0; // Made by the first try after all
        if (!makeRoomForName(dest)) continue;
        File32 f;
        bool made = f.open(dest, O_WRONLY | O_CREAT | O_EXCL) && f.sync();
        f.close();
        if (made && readEntryData(dest).exists) return true;
    }
    clearOrphanNames(dest);
    return false;
}

// Swaps the data of the staging file and the target. True once the target holds the new data.
// The staging file then holds the old data
static bool swapInStagedFile(const UploadJournal& j) {
    // This write is the step that counts. Between it and the next one both names hold the new data
    setEntryData(j.dest, j.newSector, j.newSize);
    if (!sameData(readEntryData(j.dest), j.newSector, j.newSize)) return false;
    setEntryData(j.isFw ? kFwTempPath : kUploadTempPath, j.oldSector, j.oldSize);
    return true;
}

// Removes the staging file and the journal after the swap, or after it failed. The journal goes
// last: it is what says that the staging file and the target may share their data
static bool clearUpload(const UploadJournal& j) {
    return dropWorkFile(j.isFw ? kFwTempPath : kUploadTempPath, j.dest) && dropWorkFile(kUploadJournalPath, nullptr);
}

// The ".." entry of a folder names the folder above it. Corrects it after a move
static bool fixDotDot(const char* canon) {
    FatFile f;
    if (!f.open(canon, O_RDONLY)) return false;
    bool isDir = f.isSubDir();
    uint32_t sector = f.firstSector();
    f.close();
    if (!isDir) return true;
    uint32_t parent = 0; // The root folder counts as 0, on FAT32 too
    if (strrchr(canon, '/') != canon) {
        FatFile dir;
        if (!openParent(canon, &dir)) return false;
        parent = sectorToCluster(dir.firstSector());
        dir.close();
    }
    if (sector == 0 || !SDCard.cacheClear() || !card->readSector(sector, s_entryBuf)) return false;
    DirFat_t* dotDot = (DirFat_t*)s_entryBuf + 1;
    if (memcmp(dotDot->name, "..         ", 11) != 0) return true; // None there to correct
    uint32_t now = ((uint32_t)getLe16(dotDot->firstClusterHigh) << 16) | getLe16(dotDot->firstClusterLow);
    if (now == parent) return true;
    setEntryCluster(dotDot, parent);
    return card->writeSector(sector, s_entryBuf);
}

// Brings a rename or a new folder to an end, from any point it got to: done when dest has taken
// over, else undone. True when nothing is left to do, so the journal can go
static bool settleMove(const UploadJournal& j) {
    EntryData src = readEntryData(j.src);
    EntryData dest = readEntryData(j.dest);
    if (src.readError || dest.readError) return false;
    auto holdsIt = [&j](const EntryData& d) {
        return d.exists && d.sector == j.newSector && (d.sector != 0 || d.isFile);
    };
    auto isEmptyFile = [](const EntryData& d) {
        return d.exists && d.isFile && d.sector == 0 && d.size == 0;
    };
    if (holdsIt(dest)) {
        if (holdsIt(src)) {
            // Both names stand for the same clusters. An open drive could write the old entry back
            if (isPathOrDescendantMounted(j.src) || isPathOrDescendantMounted(j.dest)) return false;
            if (!fixDotDot(j.dest) || !blankEntry(j.src)) return false;
            src = readEntryData(j.src);
            if (src.readError || (j.newSector != 0 && holdsIt(src))) return false;
        }
        return !isEmptyFile(src) || SDCard.remove(j.src);
    }
    // dest is the empty file that was made for this
    if (holdsIt(src) && isEmptyFile(dest) && !SDCard.remove(j.dest)) return false;
    return strcmp(j.src, kDirTempPath) != 0 || dropWorkFile(kDirTempPath, nullptr);
}

// Finishes putting an upload in place that a power loss or a pulled card stopped part way. The
// journal is written only after all the data is on the card, so the upload itself is complete.
// If the target changed since then (the card was in a computer, or a drive or the boot menu holds
// it), or the web page was told that the upload failed, the target stays as it is. After a read
// error everything stays, and the next start or upload tries again.
// Also finishes or undoes a rename or a new folder that was stopped part way
static void recoverInterruptedUpload() {
    const char* const stagePaths[] = {kUploadTempPath, kFwTempPath, kDirTempPath};
    JournalState state = readUploadJournal(&s_journal);
    if (state == JournalUnreadable) {
        webLog("Upload recovery: cannot read %s", kUploadJournalPath);
        return;
    }
    if (state == JournalValid && s_journal.src[0]) {
        bool ok = settleMove(s_journal);
        webLog("Rename recovery: %s %s", ok ? "settled" : "cannot settle", s_journal.dest);
        if (!ok) return;
    } else if (state == JournalValid) {
        const UploadJournal& j = s_journal;
        const char* stagePath = j.isFw ? kFwTempPath : kUploadTempPath;
        EntryData stage = readEntryData(stagePath);
        EntryData dest = readEntryData(j.dest);
        bool stageIsNew = sameData(stage, j.newSector, j.newSize) && !chainIsFreed(stage.sector);
        if (stageIsNew && sameData(dest, j.oldSector, j.oldSize)) {
            if (!s_uploadFailed && !isPathMounted(j.dest) && !isBeingDownloaded(j.dest)) {
                bool ok = swapInStagedFile(j);
                webLog("Upload recovery: %s %s", ok ? "finished" : "cannot finish", j.dest);
            }
        } else if (stageIsNew && !sameData(dest, j.newSector, j.newSize)) {
            // The target was changed, moved or removed. If that was after the first write of the
            // swap, a file under another name holds the new data too, so do not free it
            webLog("Upload recovery: %s changed, the upload is dropped", j.dest);
            if (!setEntryData(stagePath, 0, 0)) return;
        }
        if (!clearUpload(j)) {
            webLog("Upload recovery: cannot clean up after %s", j.dest);
            return;
        }
    } else if (state == JournalBad) {
        // Damaged after it was written. A staging file may share its data with an unknown target
        for (const char* path : stagePaths) {
            if (readEntryData(path).sector != 0 && !setEntryData(path, 0, 0)) return;
        }
    }
    // A remove that was cut off leaves an entry for clusters that are free. Clear it before
    // anything else on the card takes them
    for (const char* path : stagePaths) {
        if (chainIsFreed(readEntryData(path).sector)) dropWorkFile(path, nullptr);
    }
    if (dropWorkFile(kUploadJournalPath, nullptr)) s_uploadFailed = false;
}

// Puts the complete staging file in place of dest. The old file is complete until one sector
// write makes the new one take its place
static bool finishUpload(const char* stage, const char* dest, bool overwrite, char* err, size_t errSize) {
    // A drive (or the boot menu) may have mounted the old file while the upload ran
    if (!checkUploadTarget(dest, overwrite, err, errSize)) return false;
    // A rename that could not be finished while this upload ran still needs the journal
    if (!isJournalGone()) {
        snprintf(err, errSize, "Cannot finish the last change on the SD card");
        return false;
    }
    EntryData staged = readEntryData(stage);
    EntryData before = readEntryData(dest);
    bool isNewFile = !before.exists;
    if (!staged.isFile || before.readError || (isNewFile && !makeEmptyTarget(dest))) {
        snprintf(err, errSize, "Cannot create file");
        return false;
    }
    EntryData old = readEntryData(dest);
    if (!old.isFile) {
        snprintf(err, errSize, "Cannot read file");
        return false;
    }
    UploadJournal& j = s_journal;
    memset(&j, 0, sizeof(j));
    memcpy(j.magic, kJournalMagic, sizeof(j.magic));
    j.newSector = staged.sector;
    j.newSize = staged.size;
    j.oldSector = old.sector;
    j.oldSize = old.size;
    j.isFw = (strcmp(stage, kFwTempPath) == 0);
    strlcpy(j.dest, dest, sizeof(j.dest));
    bool ok = false;
    if (writeUploadJournal(j)) {
        ok = swapInStagedFile(j);
        if (!clearUpload(j)) webLog("Upload: cannot clean up after %s, retried later", j.dest);
    }
    if (!ok) {
        s_uploadFailed = !isJournalGone();
        snprintf(err, errSize, "Cannot save file (SD card full or failing)");
        if (isNewFile && sameData(readEntryData(dest), 0, 0)) SDCard.remove(dest);
    }
    return ok;
}

// Before a job changes names on the card: finishes what an earlier one left undone. Two names may
// stand for the same clusters until then
static bool settleLastChange(char* err, size_t errSize) {
    if (isJournalGone()) return true;
    if (!s_uploadOpen) recoverInterruptedUpload();
    if (isJournalGone()) return true;
    snprintf(err, errSize, "Cannot finish the last change on the SD card");
    return false;
}

// True when dest can be made: a name SdFat can create, in a folder that exists, and not taken
static bool checkNewName(const char* dest, char* err, size_t errSize) {
    const char* name = strrchr(dest, '/') + 1;
    bool nameOk = strlen(name) <= 255;
    for (const char* c = name; nameOk && *c; c++) {
        if ((unsigned char)*c >= 0x80 || strchr("\"*:<>?|", *c)) nameOk = false;
    }
    if (!nameOk) {
        snprintf(err, errSize, "Name must be plain ASCII without \" * : < > ? |");
        return false;
    }
    FatFile dir;
    if (!openParent(dest, &dir)) {
        snprintf(err, errSize, "Folder not found");
        return false;
    }
    dir.close();
    EntryData d = readEntryData(dest);
    if (d.exists || d.readError) {
        snprintf(err, errSize, d.exists ? "Already exists" : "SD read failed");
        return false;
    }
    return true;
}

// Moves what src stands for to the new name dest. SdFat's rename makes an entry with clusters of
// its own, then changes it in several writes, so a power loss can leave two names for the same
// clusters or a folder whose clusters are free. Here one sector write makes dest take over, and
// the journal says how to go on from there
static bool moveEntry(const char* src, const char* dest, bool asFolder) {
    FatFile f;
    DirFat_t entry;
    bool ok = f.open(src, O_RDONLY) && f.dirEntry(&entry);
    UploadJournal& j = s_journal;
    memset(&j, 0, sizeof(j));
    memcpy(j.magic, kMoveJournalMagic, sizeof(j.magic));
    j.newSector = f.firstSector();
    j.newSize = f.isFile() ? f.fileSize() : 0;
    f.close();
    if (!ok) return false;
    if (asFolder) {
        entry.attributes = FS_ATTRIB_DIRECTORY;
        setLe32(entry.fileSize, 0);
    }
    strlcpy(j.dest, dest, sizeof(j.dest));
    strlcpy(j.src, src, sizeof(j.src));
    if (!writeUploadJournal(j)) return false;
    if (makeEmptyTarget(dest)) copyEntryTo(dest, entry);
    // A second try gets past a single card error
    bool settled = settleMove(j) || settleMove(j);
    if (!settled || !dropWorkFile(kUploadJournalPath, nullptr)) {
        webLog("Rename: cannot clean up after %s, retried later", dest);
    }
    EntryData from = readEntryData(src);
    EntryData to = readEntryData(dest);
    return to.exists && to.sector == j.newSector && !from.exists && !from.readError;
}

static bool renameEntry(const char* src, const char* dest, char* err, size_t errSize) {
    if (!settleLastChange(err, errSize) || !checkNewName(dest, err, errSize)) return false;
    EntryData from = readEntryData(src);
    if (!from.exists) {
        snprintf(err, errSize, from.readError ? "SD read failed" : "Not found");
        return false;
    }
    if (moveEntry(src, dest, false)) return true;
    snprintf(err, errSize, "Rename failed (SD card full or failing)");
    return false;
}

// Deletes a file or an empty folder. SdFat frees the clusters first and the entry last, so a power
// loss leaves a name for clusters that other files then take. Here the entry lets go of them
// first: a power loss leaves the file as it was, or empty, with at worst some space lost
static bool deleteEntry(const char* canon, char* err, size_t errSize) {
    if (!settleLastChange(err, errSize)) return false;
    EntryData d = readEntryData(canon);
    if (!d.exists) {
        snprintf(err, errSize, d.readError ? "SD read failed" : "Not found");
        return false;
    }
    FatFile f;
    bool ok = f.open(canon, d.isFile ? O_RDWR : O_RDONLY);
    if (ok && !d.isFile) {
        FatFile inside;
        bool used = inside.openNext(&f, O_RDONLY);
        inside.close();
        if (used) {
            snprintf(err, errSize, "Cannot delete folder (must be empty)");
            return false;
        }
        ok = f.getError() == 0;
    }
    // Clusters that are free already, after a power loss in older firmware, may be another file's
    const bool entryOnly = chainIsFreed(d.sector);
    ok = ok && blankEntry(canon);
    if (ok && entryOnly) {
        f.close();
        ok = SDCard.remove(canon);
    } else if (ok) {
        // f still knows the clusters
        ok = d.isFile ? f.remove() : f.rmdir();
    }
    if (!ok) snprintf(err, errSize, "Delete failed");
    return ok;
}

// Makes a folder. Its cluster is complete on the card before the name points at it
static bool makeFolder(const char* canon, char* err, size_t errSize) {
    if (!settleLastChange(err, errSize) || !checkNewName(canon, err, errSize)) return false;
    uint32_t parent = 0;
    if (strrchr(canon, '/') != canon) {
        FatFile dir;
        if (openParent(canon, &dir)) parent = sectorToCluster(dir.firstSector());
        dir.close();
    }
    bool ok = dropWorkFile(kDirTempPath, nullptr) && makeRoomForName(kDirTempPath);
    File32 f;
    ok = ok && f.open(kDirTempPath, O_RDWR | O_CREAT | O_EXCL);
    memset(s_entryBuf, 0, sizeof(s_entryBuf));
    for (uint32_t i = 0; ok && i < SDCard.sectorsPerCluster(); i++) {
        ok = f.write(s_entryBuf, sizeof(s_entryBuf)) == sizeof(s_entryBuf);
    }
    ok = ok && f.sync() && f.firstSector() != 0;
    DirFat_t* dots = (DirFat_t*)s_entryBuf;
    ok = ok && f.dirEntry(&dots[0]);
    if (ok) {
        memcpy(dots[0].name, ".          ", 11);
        dots[0].attributes = FS_ATTRIB_DIRECTORY;
        dots[0].caseFlags = 0;
        setLe32(dots[0].fileSize, 0);
        dots[1] = dots[0];
        dots[1].name[1] = '.';
        setEntryCluster(&dots[0], sectorToCluster(f.firstSector()));
        setEntryCluster(&dots[1], parent);
        ok = f.seekSet(0) && f.write(s_entryBuf, sizeof(s_entryBuf)) == sizeof(s_entryBuf) && f.sync();
    }
    f.close();
    if (ok && moveEntry(kDirTempPath, canon, true)) return true;
    if (isJournalGone()) dropWorkFile(kDirTempPath, nullptr);
    snprintf(err, errSize, "Cannot make folder (SD card full or failing)");
    return false;
}

// For files that other code on the SD task removes or moves: the same order of writes as above, so
// a power loss leaves no name for clusters that are free. Not while a rename or an upload
// is unfinished: two names may stand for the same clusters then
bool webServerRemoveFile(const char* path) {
    return isJournalGone() && dropWorkFile(path, nullptr);
}

bool webServerMoveFile(const char* src, const char* dest) {
    char err[64];
    if (chainIsFreed(readEntryData(src).sector)) return false; // Nothing left worth keeping
    return webServerRemoveFile(dest) && renameEntry(src, dest, err, sizeof(err));
}

static void executeJobInSdTask(WebJob* job) {
    taskENTER_CRITICAL(&s_jobMux);
    bool isAbandonedCleanup = job->abandoned;
    bool allowAbandonedCleanup = (job->type == JOB_UPLOAD_END || job->type == JOB_DOWNLOAD_END);
    if (isAbandonedCleanup && !allowAbandonedCleanup) {
        taskEXIT_CRITICAL(&s_jobMux);
        destroyJob(job);
        return;
    }
    taskEXIT_CRITICAL(&s_jobMux);
    if (isAbandonedCleanup && job->type == JOB_UPLOAD_END) {
        job->removePartial = true;
    }

    bool needsCard = (job->type != JOB_UPLOAD_END && job->type != JOB_DOWNLOAD_END && job->type != JOB_EJECT);
    if (s_sdLost && needsCard) {
        snprintf(job->err, sizeof(job->err), "SD card not present");
        job->ok = false;
    } else switch (job->type) {
        case JOB_LIST_DIR: {
            char canonDir[512];
            if (!canonicalizePath(job->path1, canonDir, sizeof(canonDir))) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                job->ok = false;
                break;
            }
            FatFile dir;
            if (!dir.open(canonDir)) {
                snprintf(job->err, sizeof(job->err), "Cannot open dir");
                job->ok = false;
                break;
            }
            size_t cap = 65536;
            char* buf = (char*)ps_malloc(cap);
            if (!buf) {
                cap = 8192;
                buf = (char*)malloc(cap);
            }
            if (!buf) {
                dir.close();
                snprintf(job->err, sizeof(job->err), "Out of memory");
                job->ok = false;
                break;
            }
            size_t pos = 0;
            pos += (size_t)snprintf(buf + pos, cap - pos, "{\"files\":[");
            FatFile entry;
            char name[256];
            bool first = true;
            bool truncated = false;
            int count = 0;
            const int kMaxEntries = 256;
            bool inRoot = (strcmp(canonDir, "/") == 0);
            // Looked up once for the whole list: a mounted entry under another name has the
            // same first sector
            uint32_t mountedSectors[MAX_MOUNTED_NAMES];
            int mountedCount = collectMountedSectors(mountedSectors);
            while (entry.openNext(&dir, O_RDONLY)) {
                // A host read in the menu or the test agent waits 500 ms at most, and a long
                // list takes longer
                pumpSdTaskCommand(s_params);
                entry.getName(name, sizeof(name));
                if (!isHiddenEntry(entry, name, inRoot)) {
                    if (count >= kMaxEntries) {
                        truncated = true;
                        entry.close();
                        break;
                    }
                    char full[768];
                    if (strcmp(canonDir, "/") == 0) snprintf(full, sizeof(full), "/%s", name);
                    else snprintf(full, sizeof(full), "%s/%s", canonDir, name);
                    String escName = jsonEscape(name);
                    char item[960];
                    int itemLen = snprintf(item, sizeof(item),
                        "%s{\"name\":\"%s\",\"isDir\":%s,\"size\":%lu,\"mounted\":%s}",
                        first ? "" : ",",
                        escName.c_str(),
                        entry.isDir() ? "true" : "false",
                        (unsigned long)entry.fileSize(),
                        (isNameMounted(full) || isOpenFileMounted(entry, mountedSectors, mountedCount)) ? "true" : "false");
                    if (itemLen >= 0 && (size_t)itemLen >= sizeof(item)) {
                        // The escaped name does not fit, so leave this entry out
                        entry.close();
                        continue;
                    }
                    if (itemLen < 0 || pos + (size_t)itemLen + 24 >= cap) {
                        truncated = true;
                        entry.close();
                        break;
                    }
                    memcpy(buf + pos, item, (size_t)itemLen);
                    pos += (size_t)itemLen;
                    first = false;
                    count++;
                }
                entry.close();
            }
            dir.close();
            pos += (size_t)snprintf(buf + pos, cap - pos, "],\"truncated\":%s}", truncated ? "true" : "false");
            job->outBuf = buf;
            job->outLen = pos;
            job->ok = true;
            break;
        }
        case JOB_MOUNT: {
#if !ENABLE_MAC_LISA
            if (menuIsTestAgentArmed()) {
                // It would change what the slot is meant to hold, not what the host can write to
                // now, and the /test/ guard of the write jobs would look at the wrong one
                snprintf(job->err, sizeof(job->err), "Test agent armed, disarm it first");
                break;
            }
#endif
            if (!isValidDriveForMode(job->drive, configSettings.emulMode)) {
                snprintf(job->err, sizeof(job->err), "Invalid drive");
                break;
            }
#if !ENABLE_MAC_LISA
            if (isUnifiedApple2Mode(configSettings.emulMode) && menuIsMenuActive()) {
                if (menuGetPendingSlotPath(job->drive)[0] != '\0') {
                    snprintf(job->err, sizeof(job->err), "Eject current disk first");
                    break;
                }
                char canonPath[512];
                if (!canonicalizePath(job->path1, canonPath, sizeof(canonPath)) || strcmp(canonPath, "/") == 0) {
                    snprintf(job->err, sizeof(job->err), "Invalid path");
                    break;
                }
                if (isPathMounted(canonPath)) {
                    snprintf(job->err, sizeof(job->err), "Image already loaded in another drive");
                    break;
                }
                if (isWifiFile(canonPath) || isUploadWorkFile(canonPath)) {
                    snprintf(job->err, sizeof(job->err), "Not a disk image");
                    break;
                }
                if (isBeingDownloaded(canonPath)) {
                    // The boot commit mounts it writable, and the host could write to it while
                    // the download reads it
                    snprintf(job->err, sizeof(job->err), "File is being downloaded");
                    break;
                }
                File32 f;
                if (!f.open(canonPath, O_RDONLY) || f.isDir()) {
                    if (f.isOpen()) f.close();
                    snprintf(job->err, sizeof(job->err), "Failed to open image");
                    break;
                }
                uint32_t fsize = (uint32_t)f.fileSize();
                f.close();
                bool okFmt = false;
                if (job->drive < SP_SLOT_BASE) {
                    okFmt = checkExtension(canonPath, ".woz") || checkExtension(canonPath, ".dsk") ||
                            checkExtension(canonPath, ".do") || checkExtension(canonPath, ".nib") ||
                            ((checkExtension(canonPath, ".po") || checkExtension(canonPath, ".2mg") || checkExtension(canonPath, ".2img")) && fsize <= 204800U);
                } else if (job->drive < SONY_SLOT_BASE) {
                    okFmt = checkExtension(canonPath, ".hdv") ||
                            (checkExtension(canonPath, ".po") && fsize >= 512U && (fsize % 512U) == 0U) ||
                            ((checkExtension(canonPath, ".2mg") || checkExtension(canonPath, ".2img")) && fsize > 204800U);
                } else {
                    okFmt = ((checkExtension(canonPath, ".dsk") || checkExtension(canonPath, ".po")) &&
                             (fsize == DATA_SIZE_400K || fsize == DATA_SIZE_800K)) ||
                            ((checkExtension(canonPath, ".dc42") || checkExtension(canonPath, ".img")) &&
                             (fsize == DATA_SIZE_400K || fsize == DATA_SIZE_800K ||
                              fsize == (DATA_SIZE_400K + 84U) || fsize == (DATA_SIZE_400K + TAG_SIZE_400K + 84U) ||
                              fsize == (DATA_SIZE_800K + 84U) || fsize == (DATA_SIZE_800K + TAG_SIZE_800K + 84U))) ||
                            ((checkExtension(canonPath, ".2mg") || checkExtension(canonPath, ".2img")) &&
                             ((fsize >= (DATA_SIZE_400K + 64U) && fsize <= (DATA_SIZE_400K + 2048U)) ||
                              (fsize >= (DATA_SIZE_800K + 64U) && fsize <= (DATA_SIZE_800K + 2048U))));
                }
                if (!okFmt) {
                    snprintf(job->err, sizeof(job->err), "Incompatible image format");
                    break;
                }
                menuSyncSlotFromWeb(job->drive, canonPath, false);
                if (job->drive < SP_SLOT_BASE) {
                    strlcpy(diskAssignments.disk2ImagePaths[job->drive], canonPath, sizeof(diskAssignments.disk2ImagePaths[job->drive]));
                    diskAssignments.disk2PathStatus[job->drive] = 0;
                    diskAssignments.disk2Wp[job->drive] = false;
                } else if (job->drive < SONY_SLOT_BASE) {
                    int spIdx = job->drive - SP_SLOT_BASE;
                    strlcpy(diskAssignments.spHdImagePaths[spIdx], canonPath, sizeof(diskAssignments.spHdImagePaths[spIdx]));
                    diskAssignments.spHdPathStatus[spIdx] = 0;
                    diskAssignments.spHdWp[spIdx] = false;
                }
#if ENABLE_SONY
                else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                    int sIdx = job->drive - SONY_SLOT_BASE;
                    strlcpy(diskAssignments.sony35ImagePaths[sIdx], canonPath, sizeof(diskAssignments.sony35ImagePaths[sIdx]));
                    diskAssignments.sony35PathStatus[sIdx] = 0;
                    diskAssignments.sony35Wp[sIdx] = false;
                }
#endif
                writeConfigFile(&diskAssignments);
                updateStatusSnapshot(true, 50);
                job->ok = true;
                break;
            }
#endif
            if (configSettings.emulMode == ModeDCD || configSettings.emulMode == ModeSmartPortHD) {
                int chainLen = getActiveChainLength(0);
                if (job->drive != chainLen) {
                    snprintf(job->err, sizeof(job->err), "Mount drives in order (Drive %d next)", chainLen + 1);
                    break;
                }
            }
            if (diskMetadataPointers[job->drive]->diskInserted) {
                snprintf(job->err, sizeof(job->err), "Eject current disk first");
                break;
            }
            if (disk[job->drive].isOpen()) {
                // Ejected, but Core 1 has not closed the old image yet (it may still write it)
                snprintf(job->err, sizeof(job->err), "Drive busy, eject still running");
                break;
            }
            char canonPath[512];
            if (!canonicalizePath(job->path1, canonPath, sizeof(canonPath)) || strcmp(canonPath, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (isPathMounted(canonPath)) {
                snprintf(job->err, sizeof(job->err), "Image already loaded in another drive");
                break;
            }
            if (isWifiFile(canonPath) || isUploadWorkFile(canonPath)) {
                snprintf(job->err, sizeof(job->err), "Not a disk image");
                break;
            }
            if (isBeingDownloaded(canonPath)) {
                // The host could write to it while the download reads it
                snprintf(job->err, sizeof(job->err), "File is being downloaded");
                break;
            }
            OpenResult res = openImage(canonPath, &disk[job->drive], diskMetadataPointers[job->drive]);
            if (res != ResultSuccess) {
                snprintf(job->err, sizeof(job->err), "%s", openResultStr(res));
                break;
            }
            strlcpy(driveFilenames[job->drive], canonPath, sizeof(driveFilenames[job->drive]));
            if (configSettings.emulMode == ModeDCD) {
                strlcpy(diskAssignments.dcdImagePaths[job->drive], driveFilenames[job->drive], sizeof(diskAssignments.dcdImagePaths[job->drive]));
                diskAssignments.dcdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSmartPortHD) {
                strlcpy(diskAssignments.spHdImagePaths[job->drive], driveFilenames[job->drive], sizeof(diskAssignments.spHdImagePaths[job->drive]));
                diskAssignments.spHdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSmartPortFD) {
                strlcpy(diskAssignments.spFdImagePaths[job->drive], driveFilenames[job->drive], sizeof(diskAssignments.spFdImagePaths[job->drive]));
                diskAssignments.spFdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII) {
                if (job->drive < 2) {
                    strlcpy(diskAssignments.disk2ImagePaths[job->drive], driveFilenames[job->drive], sizeof(diskAssignments.disk2ImagePaths[job->drive]));
                    diskAssignments.disk2Wp[job->drive] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeIntDisk3) {
                if (job->drive == 0) {
                    strlcpy(diskAssignments.disk3ImagePaths[0], driveFilenames[job->drive], sizeof(diskAssignments.disk3ImagePaths[0]));
                    diskAssignments.disk3Wp[0] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeExtDisk3) {
                if (job->drive < 3) {
                    strlcpy(diskAssignments.disk3ImagePaths[job->drive + 1], driveFilenames[job->drive], sizeof(diskAssignments.disk3ImagePaths[job->drive + 1]));
                    diskAssignments.disk3Wp[job->drive + 1] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
                strlcpy(diskAssignments.sonyImagePath, driveFilenames[job->drive], sizeof(diskAssignments.sonyImagePath));
                diskAssignments.sonyWp = false;
                writeConfigFile(&diskAssignments);
#if !ENABLE_MAC_LISA
            } else if (isUnifiedApple2Mode(configSettings.emulMode)) {
                if (job->drive < SP_SLOT_BASE) {
                    strlcpy(diskAssignments.disk2ImagePaths[job->drive], driveFilenames[job->drive], sizeof(diskAssignments.disk2ImagePaths[job->drive]));
                    diskAssignments.disk2PathStatus[job->drive] = 0;
                    diskAssignments.disk2Wp[job->drive] = false;
                } else if (job->drive < SONY_SLOT_BASE) {
                    int spIdx = job->drive - SP_SLOT_BASE;
                    strlcpy(diskAssignments.spHdImagePaths[spIdx], driveFilenames[job->drive], sizeof(diskAssignments.spHdImagePaths[spIdx]));
                    diskAssignments.spHdPathStatus[spIdx] = 0;
                    diskAssignments.spHdWp[spIdx] = false;
                }
#if ENABLE_SONY
                else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                    int sIdx = job->drive - SONY_SLOT_BASE;
                    strlcpy(diskAssignments.sony35ImagePaths[sIdx], driveFilenames[job->drive], sizeof(diskAssignments.sony35ImagePaths[sIdx]));
                    diskAssignments.sony35PathStatus[sIdx] = 0;
                    diskAssignments.sony35Wp[sIdx] = false;
                }
#endif
                menuSyncSlotFromWeb(job->drive, driveFilenames[job->drive], false);
                writeConfigFile(&diskAssignments);
#endif
            }
            updateStatusSnapshot(true, 50);
            job->ok = true;
            break;
        }
        case JOB_EJECT: {
#if !ENABLE_MAC_LISA
            if (!job->flag && menuIsTestAgentArmed()) {
                // It would change what the slot is meant to hold, not what the host can write to
                // now, and the /test/ guard of the write jobs would look at the wrong one
                snprintf(job->err, sizeof(job->err), "Test agent armed, disarm it first");
                break;
            }
#endif
            if (!isValidDriveForMode(job->drive, configSettings.emulMode)) {
                snprintf(job->err, sizeof(job->err), "Invalid drive");
                break;
            }
#if !ENABLE_MAC_LISA
            // SD card lost (job->flag) with the menu up: the pending image is kept, but a real
            // image open in the slot (test agent) is closed below like any other
            if (isUnifiedApple2Mode(configSettings.emulMode) && menuIsMenuActive() &&
                !(job->flag && driveHoldsImage(job->drive))) {
                if (!job->flag) {
                    menuSyncSlotFromWeb(job->drive, "", false);
                    if (job->drive < SP_SLOT_BASE) {
                        diskAssignments.disk2ImagePaths[job->drive][0] = '\0';
                        diskAssignments.disk2PathStatus[job->drive] = 1;
                        diskAssignments.disk2Wp[job->drive] = false;
                    } else if (job->drive < SONY_SLOT_BASE) {
                        int spIdx = job->drive - SP_SLOT_BASE;
                        diskAssignments.spHdImagePaths[spIdx][0] = '\0';
                        diskAssignments.spHdPathStatus[spIdx] = 1;
                        diskAssignments.spHdWp[spIdx] = false;
                    }
#if ENABLE_SONY
                    else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                        int sIdx = job->drive - SONY_SLOT_BASE;
                        diskAssignments.sony35ImagePaths[sIdx][0] = '\0';
                        diskAssignments.sony35PathStatus[sIdx] = 1;
                        diskAssignments.sony35Wp[sIdx] = false;
                    }
#endif
                    writeConfigFile(&diskAssignments);
                }
                updateStatusSnapshot(true, 50);
                job->ok = true;
                break;
            }
#endif
            bool isChainMode = (configSettings.emulMode == ModeDCD || configSettings.emulMode == ModeSmartPortHD ||
                (isUnifiedApple2Mode(configSettings.emulMode) && job->drive >= SP_SLOT_BASE && job->drive < SP_SLOT_BASE + SP_MAX_UNITS));
            bool isDirectClose = (isChainMode || configSettings.emulMode == ModeSmartPortFD);
            // In Modes 10 and 11 every SmartPort unit stays on the chain, so any of them
            // ejects (it becomes an empty removable unit) and keeps its place
            if (isChainMode && !isUnifiedApple2Mode(configSettings.emulMode) && diskMetadataPointers[job->drive]->diskInserted) {
                if (job->drive != getLastFilledChainUnit(0)) {
                    snprintf(job->err, sizeof(job->err), "Eject last drive in chain first");
                    break;
                }
            }
            // An eject already running (diskInserted cleared, image still open) is waited for too
            bool wasInserted = diskMetadataPointers[job->drive]->diskInserted || disk[job->drive].isOpen();
            if (wasInserted) {
                if (isDirectClose) {
                    closeImage(&disk[job->drive], diskMetadataPointers[job->drive]);
                    driveFilenames[job->drive][0] = '\0';
                } else {
                    if (!sdTaskPostEject((uint32_t)job->drive, EjectForce, 2000)) {
                        snprintf(job->err, sizeof(job->err), "Drive busy, eject timed out");
                        break;
                    }
                    uint32_t startMs = millis();
                    bool closed = false;
                    while ((millis() - startMs) < 5000) {
                        pumpSdTaskCommand(s_params);
                        if (!diskMetadataPointers[job->drive]->diskInserted &&
                            getTrackParams(job->drive)->ejectRequested == EjectNone &&
                            !disk[job->drive].isOpen() &&
                            !s_params->sdTaskInterface->start &&
                            s_params->sdTaskInterface->finished) {
                            closed = true;
                            break;
                        }
                        vTaskDelay(1);
                    }
                    if (!closed) {
                        snprintf(job->err, sizeof(job->err), "Drive busy, eject timed out");
                        break;
                    }
                    driveFilenames[job->drive][0] = '\0';
                }
            } else {
                driveFilenames[job->drive][0] = '\0';
            }
            if (job->flag) {
                // SD card lost: keep the saved assignments, the card cannot be written anyway
            } else if (configSettings.emulMode == ModeDCD) {
                diskAssignments.dcdImagePaths[job->drive][0] = '\0';
                diskAssignments.dcdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSmartPortHD) {
                diskAssignments.spHdImagePaths[job->drive][0] = '\0';
                diskAssignments.spHdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSmartPortFD) {
                diskAssignments.spFdImagePaths[job->drive][0] = '\0';
                diskAssignments.spFdWp[job->drive] = false;
                writeConfigFile(&diskAssignments);
            } else if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII) {
                if (job->drive < 2) {
                    diskAssignments.disk2ImagePaths[job->drive][0] = '\0';
                    diskAssignments.disk2Wp[job->drive] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeIntDisk3) {
                if (job->drive == 0) {
                    diskAssignments.disk3ImagePaths[0][0] = '\0';
                    diskAssignments.disk3Wp[0] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeExtDisk3) {
                if (job->drive < 3) {
                    diskAssignments.disk3ImagePaths[job->drive + 1][0] = '\0';
                    diskAssignments.disk3Wp[job->drive + 1] = false;
                    writeConfigFile(&diskAssignments);
                }
            } else if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
                diskAssignments.sonyImagePath[0] = '\0';
                diskAssignments.sonyWp = false;
                writeConfigFile(&diskAssignments);
#if !ENABLE_MAC_LISA
            } else if (isUnifiedApple2Mode(configSettings.emulMode)) {
                if (job->drive < SP_SLOT_BASE) {
                    diskAssignments.disk2ImagePaths[job->drive][0] = '\0';
                    diskAssignments.disk2PathStatus[job->drive] = 1;
                    diskAssignments.disk2Wp[job->drive] = false;
                } else if (job->drive < SONY_SLOT_BASE) {
                    int spIdx = job->drive - SP_SLOT_BASE;
                    diskAssignments.spHdImagePaths[spIdx][0] = '\0';
                    diskAssignments.spHdPathStatus[spIdx] = 1;
                    diskAssignments.spHdWp[spIdx] = false;
                }
#if ENABLE_SONY
                else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                    int sIdx = job->drive - SONY_SLOT_BASE;
                    diskAssignments.sony35ImagePaths[sIdx][0] = '\0';
                    diskAssignments.sony35PathStatus[sIdx] = 1;
                    diskAssignments.sony35Wp[sIdx] = false;
                }
#endif
                menuSyncSlotFromWeb(job->drive, "", false);
                writeConfigFile(&diskAssignments);
#endif
            }
            updateStatusSnapshot(true, 50);
            job->ok = true;
            break;
        }
        case JOB_SET_WP: {
            if (!isValidDriveForMode(job->drive, configSettings.emulMode)) {
                snprintf(job->err, sizeof(job->err), "Invalid drive");
                break;
            }
#if !ENABLE_MAC_LISA
            if (isUnifiedApple2Mode(configSettings.emulMode) && menuIsMenuActive()) {
                const char* pending = menuGetPendingSlotPath(job->drive);
                if (!pending[0]) {
                    snprintf(job->err, sizeof(job->err), "No disk inserted");
                    break;
                }
                char canonPending[512];
                if (!job->flag && s_dlOpen && canonicalizePath(pending, canonPending, sizeof(canonPending)) &&
                    isBeingDownloaded(canonPending)) {
                    // The boot commit would mount it writable while the download reads it
                    snprintf(job->err, sizeof(job->err), "Image is being downloaded");
                    break;
                }
                menuSyncSlotFromWeb(job->drive, pending, job->flag);
                if (job->drive < SP_SLOT_BASE) {
                    diskAssignments.disk2Wp[job->drive] = job->flag;
                } else if (job->drive < SONY_SLOT_BASE) {
                    diskAssignments.spHdWp[job->drive - SP_SLOT_BASE] = job->flag;
                }
#if ENABLE_SONY
                else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                    diskAssignments.sony35Wp[job->drive - SONY_SLOT_BASE] = job->flag;
                }
#endif
                writeConfigFile(&diskAssignments);
                updateStatusSnapshot(true, 50);
#if ENABLE_OLED_UI
                redrawWholeScreen();
#endif
                job->ok = true;
                break;
            }
#endif
            if (!diskMetadataPointers[job->drive]->diskInserted) {
                snprintf(job->err, sizeof(job->err), "No disk inserted");
                break;
            }
            if (!job->flag && s_dlOpen && sameFatEntry(s_dlFile, disk[job->drive])) {
                // A download of a mounted image is allowed only while the host cannot write to it
                snprintf(job->err, sizeof(job->err), "Image is being downloaded");
                break;
            }
            if (job->flag && !diskMetadataPointers[job->drive]->readOnly) {
                uint32_t m = configSettings.emulMode;
                bool isFloppyTrackMode = (m == ModeSonyLisa || m == ModeSonyMac ||
                    m == ModeSingleDiskII || m == ModeDualDiskII || m == ModeIntDisk3 || m == ModeExtDisk3 ||
                    (isUnifiedApple2Mode(m) && (job->drive < SP_SLOT_BASE || job->drive >= SONY_SLOT_BASE)));
                if (isFloppyTrackMode) {
                    if (!sdTaskPostEject((uint32_t)job->drive, EjectFlush, 2000)) {
                        snprintf(job->err, sizeof(job->err), "Drive busy, write-protect timed out");
                        break;
                    }
                    uint32_t startMs = millis();
                    bool flushed = false;
                    while ((millis() - startMs) < 2000) {
                        pumpSdTaskCommand(s_params);
                        if (getTrackParams(job->drive)->ejectRequested == EjectNone &&
                            !s_params->sdTaskInterface->start &&
                            s_params->sdTaskInterface->finished) {
                            flushed = true;
                            break;
                        }
                        vTaskDelay(1);
                    }
                    if (!flushed) {
                        snprintf(job->err, sizeof(job->err), "Drive busy, write-protect timed out");
                        break;
                    }
                }
                diskMetadataPointers[job->drive]->userWriteProtect = true;
                diskMetadataPointers[job->drive]->readOnly = true;
                __sync_synchronize();
#if ENABLE_SONY
                if (diskMetadataPointers[job->drive]->imageType == DC42 && diskMetadataPointers[job->drive]->dc42Dirty) {
                    updateDc42HeaderChecksums(&disk[job->drive], diskMetadataPointers[job->drive]);
                } else
#endif
                if (diskMetadataPointers[job->drive]->imageType == WOZ && diskMetadataPointers[job->drive]->wozCrcCleared) {
                    updateWozHeaderCrc(&disk[job->drive], diskMetadataPointers[job->drive]);
                }
                disk[job->drive].sync();
            }
            diskMetadataPointers[job->drive]->userWriteProtect = job->flag;
            diskMetadataPointers[job->drive]->readOnly = diskMetadataPointers[job->drive]->imageReadOnly || job->flag;
            __sync_synchronize();
            if (configSettings.emulMode == ModeDCD) {
                diskAssignments.dcdWp[job->drive] = job->flag;
            } else if (configSettings.emulMode == ModeSmartPortHD) {
                diskAssignments.spHdWp[job->drive] = job->flag;
            } else if (configSettings.emulMode == ModeSmartPortFD) {
                diskAssignments.spFdWp[job->drive] = job->flag;
            } else if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII) {
                if (job->drive < 2) diskAssignments.disk2Wp[job->drive] = job->flag;
            } else if (configSettings.emulMode == ModeIntDisk3) {
                if (job->drive == 0) diskAssignments.disk3Wp[0] = job->flag;
            } else if (configSettings.emulMode == ModeExtDisk3) {
                if (job->drive < 3) diskAssignments.disk3Wp[job->drive + 1] = job->flag;
            } else if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
                diskAssignments.sonyWp = job->flag;
#if !ENABLE_MAC_LISA
            } else if (isUnifiedApple2Mode(configSettings.emulMode)) {
                if (job->drive < SP_SLOT_BASE) {
                    diskAssignments.disk2Wp[job->drive] = job->flag;
                } else if (job->drive < SONY_SLOT_BASE) {
                    diskAssignments.spHdWp[job->drive - SP_SLOT_BASE] = job->flag;
                }
#if ENABLE_SONY
                else if (job->drive >= SONY_SLOT_BASE && (job->drive - SONY_SLOT_BASE) < SONY_MAX_DRIVES) {
                    diskAssignments.sony35Wp[job->drive - SONY_SLOT_BASE] = job->flag;
                }
#endif
                menuSyncSlotFromWeb(job->drive, driveFilenames[job->drive], job->flag);
#endif
            }
            writeConfigFile(&diskAssignments);
            updateStatusSnapshot(true, 50);
#if ENABLE_OLED_UI
            redrawWholeScreen();
#endif
            job->ok = true;
            break;
        }
#if !ENABLE_MAC_LISA
        case JOB_ARM_MENU: {
            if (!isUnifiedApple2Mode(configSettings.emulMode)) {
                snprintf(job->err, sizeof(job->err), "Boot menu only available in Apple IIc or Apple IIgs Unified mode");
                break;
            }
            if (!flushAndReArmMenu(job->err, sizeof(job->err))) break;
            updateStatusSnapshot(true, 50);
#if ENABLE_OLED_UI
            redrawWholeScreen();
#endif
            job->ok = true;
            break;
        }
#endif
        case JOB_DELETE: {
            char canon[512];
            if (!canonicalizePath(job->path1, canon, sizeof(canon)) || strcmp(canon, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (isWifiFile(canon) || isUploadWorkFile(canon)) {
                snprintf(job->err, sizeof(job->err), "Protected file");
                break;
            }
            if (isPathOrDescendantMounted(canon)) {
                snprintf(job->err, sizeof(job->err), "Cannot delete mounted image or parent folder");
                break;
            }
            if (isBeingDownloaded(canon)) {
                snprintf(job->err, sizeof(job->err), "File is being downloaded");
                break;
            }
            job->ok = deleteEntry(canon, job->err, sizeof(job->err));
            break;
        }
        case JOB_RENAME: {
            char canon1[512];
            char canon2[512];
            if (!canonicalizePath(job->path1, canon1, sizeof(canon1)) ||
                !canonicalizePath(job->path2, canon2, sizeof(canon2)) ||
                strcmp(canon1, "/") == 0 || strcmp(canon2, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (strcmp(canon1, canon2) == 0) {
                snprintf(job->err, sizeof(job->err), "Source and target match");
                break;
            }
            if (isWifiFile(canon1) || isWifiFile(canon2) || isUploadWorkFile(canon1) || isUploadWorkFile(canon2)) {
                snprintf(job->err, sizeof(job->err), "Protected file");
                break;
            }
            size_t len1 = strlen(canon1);
            bool intoItself = (strncasecmp(canon2, canon1, len1) == 0 && canon2[len1] == '/');
            if (!intoItself) {
                // The target may reach the folder through another name for it
                FatFile src;
                if (src.open(canon1, O_RDONLY) && src.isDir()) {
                    intoItself = pathPassesThrough(canon2, src);
                }
                src.close();
            }
            if (intoItself) {
                snprintf(job->err, sizeof(job->err), "Cannot move folder into itself");
                break;
            }
            if (isPathOrDescendantMounted(canon1)) {
                snprintf(job->err, sizeof(job->err), "Cannot rename mounted image or parent folder");
                break;
            }
            if (isPathOrDescendantMounted(canon2)) {
                snprintf(job->err, sizeof(job->err), "Target path is mounted");
                break;
            }
            job->ok = renameEntry(canon1, canon2, job->err, sizeof(job->err));
            break;
        }
        case JOB_MKDIR: {
            char canon[512];
            if (!canonicalizePath(job->path1, canon, sizeof(canon)) || strcmp(canon, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (isWifiFile(canon) || isUploadWorkFile(canon)) {
                snprintf(job->err, sizeof(job->err), "Protected file");
                break;
            }
            job->ok = makeFolder(canon, job->err, sizeof(job->err));
            break;
        }
        case JOB_UPLOAD_BEGIN: {
            // path1 is the target, path2 the staging file the data goes to
            char canon[512];
            if (!canonicalizePath(job->path1, canon, sizeof(canon)) || strcmp(canon, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (s_uploadOpen) { s_uploadFile.close(); s_uploadOpen = false; }
            // A journal still here means an earlier upload could not be cleaned up. Its staging
            // file may share its data with that upload's target, so it must not be truncated
            if (!isJournalGone()) recoverInterruptedUpload();
            // Protected names, mounted images (any name for them, menu slots too), a file
            // being downloaded, a missing folder, a folder, or an existing file
            // without overwrite
            if (!checkUploadTarget(canon, job->overwrite, job->err, sizeof(job->err))) {
                break;
            }
            if (!isJournalGone() || !dropWorkFile(job->path2, nullptr) || !makeRoomForName(job->path2)) {
                snprintf(job->err, sizeof(job->err), "Cannot clear the last upload from the SD card");
                break;
            }
            if (!s_uploadFile.open(job->path2, O_WRONLY | O_CREAT | O_TRUNC)) {
                snprintf(job->err, sizeof(job->err), "Cannot create file");
                break;
            }
            strlcpy(s_uploadPath, job->path2, sizeof(s_uploadPath));
            strlcpy(s_uploadDest, canon, sizeof(s_uploadDest));
            s_uploadOverwrite = job->overwrite;
            if (job->totalSize > 0) {
                s_uploadFile.preAllocate(job->totalSize);
            }
            s_uploadOpen = true;
            job->ok = true;
            break;
        }
        case JOB_UPLOAD_CHUNK: {
            if (!s_uploadOpen) {
                snprintf(job->err, sizeof(job->err), "No upload open");
                break;
            }
            size_t w = s_uploadFile.write(job->ownedData, job->len);
            if (w != job->len) {
                snprintf(job->err, sizeof(job->err), "SD write failed");
                break;
            }
            job->ok = true;
            break;
        }
        case JOB_UPLOAD_END: {
            bool wasOpen = s_uploadOpen;
            bool synced = true;
            if (s_uploadOpen) {
                synced = s_uploadFile.sync();
                s_uploadFile.close();
                s_uploadOpen = false;
            }
            if (job->removePartial) {
                if (s_uploadPath[0] && !s_sdLost) dropWorkFile(s_uploadPath, nullptr);
                job->ok = true;
            } else if (s_sdLost || !wasOpen || !s_uploadPath[0] || !s_uploadDest[0]) {
                // The SD card was lost during the upload, which closed the file
                snprintf(job->err, sizeof(job->err), "Upload interrupted");
            } else if (!synced) {
                dropWorkFile(s_uploadPath, nullptr);
                snprintf(job->err, sizeof(job->err), "SD write failed");
            } else {
                // Checks the target again (a drive or the menu may have mounted it meanwhile),
                // then puts the staging file in its place
                job->ok = finishUpload(s_uploadPath, s_uploadDest, s_uploadOverwrite, job->err, sizeof(job->err));
                // With a journal left, the next upload or start cleans up
                if (!job->ok && isJournalGone()) dropWorkFile(s_uploadPath, nullptr);
            }
            s_uploadPath[0] = '\0';
            s_uploadDest[0] = '\0';
            break;
        }
        case JOB_DOWNLOAD_BEGIN: {
            char canonTarget[512];
            if (!canonicalizePath(job->path1, canonTarget, sizeof(canonTarget)) || strcmp(canonTarget, "/") == 0) {
                snprintf(job->err, sizeof(job->err), "Invalid path");
                break;
            }
            if (isWifiFile(canonTarget) || isUploadWorkFile(canonTarget)) {
                snprintf(job->err, sizeof(job->err), "Protected file");
                break;
            }
            if (s_dlOpen) { s_dlFile.close(); s_dlOpen = false; }
            if (!s_dlFile.open(canonTarget, O_RDONLY) || s_dlFile.isDirectory()) {
                if (s_dlFile.isOpen()) s_dlFile.close();
                snprintf(job->err, sizeof(job->err), "Cannot open file");
                break;
            }
            // A mounted image can be read only while the host cannot write to it. Compare the
            // open file too, so another name for the image is caught
            bool blocked = false;
            char canonMounted[512];
            for (int i = 0; i < MAX_DRIVE_SLOTS && !blocked; i++) {
                if (!driveHoldsImage(i)) continue;
                bool match = sameFatEntry(s_dlFile, disk[i]) ||
                    (driveFilenames[i][0] &&
                     canonicalizePath(driveFilenames[i], canonMounted, sizeof(canonMounted)) &&
                     strcasecmp(canonMounted, canonTarget) == 0);
                if (match && (!diskMetadataPointers[i]->diskInserted || !diskMetadataPointers[i]->readOnly)) {
                    blocked = true;
                }
            }
#if !ENABLE_MAC_LISA
            // With the boot menu up, a pending image is mounted at the boot commit with its
            // pending write protect, so it needs write protect on too
            if (!blocked && isMenuUp()) {
                for (int i = 0; i < MAX_DRIVE_SLOTS && !blocked; i++) {
                    const char* pending = menuGetPendingSlotPath(i);
                    if (!pending[0] || menuGetPendingSlotWp(i)) continue;
                    bool match = canonicalizePath(pending, canonMounted, sizeof(canonMounted)) &&
                                 strcasecmp(canonMounted, canonTarget) == 0;
                    if (!match) {
                        FatFile p;
                        match = p.open(pending, O_RDONLY) && sameFatEntry(p, s_dlFile);
                        p.close();
                    }
                    if (match) blocked = true;
                }
            }
#endif
            if (blocked) {
                s_dlFile.close();
                snprintf(job->err, sizeof(job->err), "Eject or write protect first");
                break;
            }
            s_dlOpen = true;
            job->outJson = String((unsigned long)s_dlFile.fileSize());
            job->ok = true;
            break;
        }
        case JOB_DOWNLOAD_CHUNK: {
            if (!s_dlOpen) {
                snprintf(job->err, sizeof(job->err), "No download open");
                break;
            }
            const size_t kChunk = 8192;
            char* buf = (char*)ps_malloc(kChunk);
            if (!buf) buf = (char*)malloc(kChunk);
            if (!buf) {
                snprintf(job->err, sizeof(job->err), "Out of memory");
                break;
            }
            int32_t r = s_dlFile.read(buf, kChunk);
            if (r < 0) {
                free(buf);
                snprintf(job->err, sizeof(job->err), "SD read failed");
                break;
            }
            if (r == 0) {
                free(buf);
                job->outBuf = nullptr;
                job->outLen = 0;
            } else {
                job->outBuf = buf;
                job->outLen = (size_t)r;
            }
            job->ok = true;
            break;
        }
        case JOB_DOWNLOAD_END: {
            if (s_dlOpen) {
                s_dlFile.close();
                s_dlOpen = false;
            }
            job->ok = true;
            break;
        }
        case JOB_READ_WIFI: {
            readWifiFileFromSd();
            job->outJson = "{\"ssid\":\"" + jsonEscape(s_wifiSsid) + "\"}";
            job->ok = true;
            break;
        }
        case JOB_SAVE_WIFI: {
            // WiFi.begin() refuses an SSID of more than 32 bytes or a password of more than 64
            if (job->path1[0] == '\0' || strlen(job->path1) > 32 || strlen(job->path2) > 64 ||
                strchr(job->path1, '\r') || strchr(job->path1, '\n') ||
                strchr(job->path2, '\r') || strchr(job->path2, '\n')) {
                snprintf(job->err, sizeof(job->err), "Invalid WiFi credentials");
                break;
            }
            File32 f;
            if (!webServerRemoveFile(kWifiFilePath) || !makeRoomForName(kWifiFilePath) ||
                !f.open(kWifiFilePath, O_WRONLY | O_CREAT | O_TRUNC)) {
                snprintf(job->err, sizeof(job->err), "Cannot write /esfloppy_wifi.txt");
                break;
            }
            char text[2 * 64 + 3];
            size_t textLen = (size_t)snprintf(text, sizeof(text), "%s\n%s\n", job->path1, job->path2);
            bool written = (f.write(text, textLen) == textLen) && f.sync();
            f.close();
            if (!written) {
                // No reboot then: the board would come up without WiFi
                snprintf(job->err, sizeof(job->err), "Cannot write /esfloppy_wifi.txt, save it again");
                break;
            }
            job->ok = true;
            break;
        }
        case JOB_SAVE_SETTINGS: {
#if !ENABLE_MAC_LISA
            if (job->menuSet == 1 && diskAssignments.bootMenu && menuIsTestAgentArmed()) {
                snprintf(job->err, sizeof(job->err), "Test agent armed, disarm it first");
                break;
            }
#endif
            if (job->path1[0] != '\0') {
                strlcpy(diskAssignments.boardName, job->path1, sizeof(diskAssignments.boardName));
            }
            if (job->flag) {
                diskAssignments.autoBootTimeoutSec = (uint8_t)job->drive;
#if !ENABLE_MAC_LISA
                menuSetAutoBootTimeoutSec((uint8_t)job->drive);
#endif
            }
#if !ENABLE_MAC_LISA
            if (job->pin9Set != 0) {
                diskAssignments.pin9IsD2 = (job->pin9Set == 2);
                s_params->sdTaskInterface->pin9Ignore = !diskAssignments.pin9IsD2;
            }
            // The menu picks this up from its next status read.
            if (job->upperSet != 0) {
                diskAssignments.menuUpper = (job->upperSet == 2);
            }
            // A Boot Menu change applies at once in Modes 10 and
            // 11. Off with the menu up mounts the saved disks now. On with
            // the menu down puts the menu back. The reply says which.
            const char* menuAction = "none";
            if (job->menuSet != 0) {
                bool wantMenu = (job->menuSet == 2);
                bool changed = (wantMenu != diskAssignments.bootMenu);
                diskAssignments.bootMenu = wantMenu;
                if (changed && isUnifiedApple2Mode(configSettings.emulMode)) {
                    if (!wantMenu && menuIsMenuActive()) {
                        menuAction = commitBootMountsNow() ? "mounted" : "busy";
                    } else if (wantMenu && !menuIsMenuActive()) {
                        if (!flushAndReArmMenu(job->err, sizeof(job->err))) {
                            writeConfigFile(&diskAssignments);
                            updateStatusSnapshot(true, 50);
                            break;
                        }
                        menuAction = "armed";
                    }
                }
            }
#endif
            writeConfigFile(&diskAssignments);
            updateStatusSnapshot(true, 50);
#if !ENABLE_MAC_LISA
            job->outJson = String("{\"ok\":true,\"menuAction\":\"") + menuAction + "\"}";
#else
            job->outJson = "{\"ok\":true,\"menuAction\":\"none\"}";
#endif
            job->ok = true;
            break;
        }
#if HAS_BUS_DIAG
        case JOB_BUSLOG_LIST: {
            uint32_t curBoot = busLogGetBootNum();
            uint32_t totalRec = 0, availRec = 0, flushedRec = 0, dropRec = 0;
            busLogGetStats(&totalRec, &availRec, &flushedRec, &dropRec);
            String out;
            out.reserve(1024);
            out += "{\"currentBoot\":" + String((unsigned long)curBoot);
            out += ",\"totalRecords\":" + String((unsigned long)totalRec);
            out += ",\"availRecords\":" + String((unsigned long)availRec);
            out += ",\"flushedRecords\":" + String((unsigned long)flushedRec);
            out += ",\"droppedRecords\":" + String((unsigned long)dropRec);
            out += ",\"boots\":[";
            struct BootItem { uint32_t num; uint32_t size; char name[32]; };
            const int kMaxBootItems = 128;
            BootItem* items = (BootItem*)ps_malloc(sizeof(BootItem) * kMaxBootItems);
            if (!items) items = (BootItem*)malloc(sizeof(BootItem) * kMaxBootItems);
            File32 dir;
            if (items && dir.open("/esfloppy_log") && dir.isDir()) {
                int nItems = 0;
                File32 ent;
                char name[64];
                // Keep the newest kMaxBootItems boots. When the
                // list is full, a newer boot replaces the oldest one held.
                while (ent.openNext(&dir, O_RDONLY)) {
                    if (!ent.isDir() && ent.getName(name, sizeof(name)) &&
                        strncasecmp(name, "bus_", 4) == 0) {
                        const char* p = name + 4;
                        if (isdigit((unsigned char)*p)) {
                            uint32_t bn = 0;
                            while (isdigit((unsigned char)*p)) {
                                bn = bn * 10U + (uint32_t)(*p - '0');
                                p++;
                            }
                            if (strcasecmp(p, ".bin") == 0) {
                                int slot = -1;
                                if (nItems < kMaxBootItems) {
                                    slot = nItems++;
                                } else {
                                    int oldest = 0;
                                    for (int k = 1; k < nItems; k++) {
                                        if (items[k].num < items[oldest].num) oldest = k;
                                    }
                                    if (bn > items[oldest].num) slot = oldest;
                                }
                                if (slot >= 0) {
                                    items[slot].num = bn;
                                    items[slot].size = (uint32_t)ent.fileSize();
                                    strlcpy(items[slot].name, name, sizeof(items[slot].name));
                                }
                            }
                        }
                    }
                    ent.close();
                }
                dir.close();
                for (int i = 0; i < nItems; i++) {
                    for (int j = i + 1; j < nItems; j++) {
                        if (items[j].num < items[i].num) {
                            BootItem tmp = items[i];
                            items[i] = items[j];
                            items[j] = tmp;
                        }
                    }
                }
                for (int i = 0; i < nItems; i++) {
                    if (i) out += ",";
                    out += "{\"boot\":" + String((unsigned long)items[i].num);
                    out += ",\"file\":\"/esfloppy_log/" + jsonEscape(items[i].name) + "\"";
                    out += ",\"size\":" + String((unsigned long)items[i].size) + "}";
                }
            } else if (dir.isOpen()) {
                dir.close();
            }
            if (items) free(items);
            out += "]}";
            job->outJson = out;
            job->ok = true;
            break;
        }
#endif
#if !ENABLE_MAC_LISA
        case JOB_TEST_ARM: {
            if (!isUnifiedApple2Mode(configSettings.emulMode)) {
                snprintf(job->err, sizeof(job->err), "Test agent requires Apple IIc or Apple IIgs Unified mode");
                break;
            }
            // Disarm too: the slot swap needs every track buffer clean, and a 3.5" write leaves
            // one dirty
            if (!flushRealDrives(job->err, sizeof(job->err))) break;
            if (!menuArmTestAgent(job->flag)) {
                snprintf(job->err, sizeof(job->err), "Drive busy, try again");
                break;
            }
            updateStatusSnapshot(true, 50);
            job->outJson = String("{\"ok\":true,\"armed\":") + (menuIsTestAgentArmed() ? "true}" : "false}");
            job->ok = true;
            break;
        }
        case JOB_TEST_JOB: {
            uint16_t jid = 0;
            // A job with a path reopens its slot. For a Disk II or 3.5"
            // slot, first write any dirty track buffer to the old image, then
            // drop the buffer, and wait for Core 1 to take both before the reopen.
            int ts = (int)job->testReq.slot;
#if ENABLE_SONY
            // The slot swap needs every track buffer clean, and a 3.5" write leaves
            // the Sony buffer dirty until the host steps, which an idle host never does. Tracks
            // put aside in the stash count too
            if (job->testReq.path[0] && configSettings.emulMode == ModeApple2gsUnified &&
                sonyDualUiBufferStatus &&
                (sonyDualUiBufferStatus->bufferDirty || sonyDualUiBufferStatus->stashCount > 0) &&
                !flushRealDrives(job->err, sizeof(job->err))) {
                break;
            }
#endif
            if (job->testReq.path[0] && ts < MAX_DRIVE_SLOTS &&
                (ts < SP_SLOT_BASE || ts >= SONY_SLOT_BASE) &&
                diskMetadataPointers[ts]->diskInserted && !diskMetadataPointers[ts]->virtualMenu) {
                bool ready = true;
                EjectType steps[2] = {EjectFlush, EjectInvalidate};
                for (int k = 0; k < 2 && ready; k++) {
                    if (!sdTaskPostEject((uint32_t)ts, steps[k], 2000)) {
                        ready = false;
                        break;
                    }
                    uint32_t startMs = millis();
                    ready = false;
                    while ((millis() - startMs) < 2000) {
                        pumpSdTaskCommand(s_params);
                        if (getTrackParams(ts)->ejectRequested == EjectNone &&
                            !s_params->sdTaskInterface->start &&
                            s_params->sdTaskInterface->finished) {
                            ready = true;
                            break;
                        }
                        vTaskDelay(1);
                    }
                }
                if (!ready) {
                    snprintf(job->err, sizeof(job->err), "Drive %d busy, flush timed out", ts + 1);
                    break;
                }
            }
            if (!menuTestSubmitJob(job->testReq, &jid, job->err, sizeof(job->err))) {
                break;
            }
            updateStatusSnapshot(true, 50);
            job->outJson = "{\"ok\":true,\"jobId\":" + String((unsigned)jid) + "}";
            job->ok = true;
            break;
        }
        case JOB_TEST_RESULT: {
            MenuTestResultState st;
            menuTestGetState(&st);
            String out;
            out.reserve(512);
            out += "{\"armed\":" + String(st.armed ? "true" : "false");
            out += ",\"busy\":" + String(st.busy ? "true" : "false");
            out += ",\"done\":" + String(st.done ? "true" : "false");
            out += ",\"jobId\":" + String((unsigned)st.jobId);
            out += ",\"op\":" + String((unsigned)st.op);
            out += ",\"unit\":" + String((unsigned)st.unit);
            out += ",\"slot\":" + String((unsigned)st.slot);
            out += ",\"agentStatus\":" + String((unsigned)st.agentStatus);
            out += ",\"errorCount\":" + String((unsigned)st.errorCount);
            out += ",\"blocksDone\":" + String((unsigned long)st.blocksDone);
            out += ",\"vblTicks\":" + String((unsigned long)st.vblTicks);
            out += ",\"agentCrc16\":" + String((unsigned)st.agentCrc16);
            out += ",\"sdCrc16\":" + String((unsigned)st.sdCrc16);
            out += ",\"sdVerified\":" + String(st.sdVerified ? "true" : "false");
            out += ",\"crcMatch\":" + String(st.crcMatch ? "true" : "false");
            out += ",\"firstBadIdx\":" + String((unsigned)st.firstBadIdx);
            out += ",\"detail\":" + String((unsigned long)st.detail);
            out += ",\"extraHex\":\"";
            static const char kHex[] = "0123456789ABCDEF";
            for (uint16_t i = 0; i < st.extraLen && i < sizeof(st.extra); i++) {
                out += kHex[(st.extra[i] >> 4) & 0x0FU];
                out += kHex[st.extra[i] & 0x0FU];
            }
            out += "\"}";
            job->outJson = out;
            job->ok = true;
            break;
        }
#endif
    }

    // 2.1.15 (point 5): Web UI mount, eject and write protect changes go in the
    // bus log, so a capture shows when a disk went in and when WP changed
#if !ENABLE_MAC_LISA
    if (job->type == JOB_MOUNT || job->type == JOB_EJECT || job->type == JOB_SET_WP) {
        uint32_t kind = (job->type == JOB_MOUNT) ? 1U : ((job->type == JOB_EJECT) ? 2U : 3U);
        uint32_t state = 0;
        if (job->drive >= 0 && job->drive < MAX_DRIVE_SLOTS && diskMetadataPointers[job->drive]) {
            state = (diskMetadataPointers[job->drive]->diskInserted ? 1U : 0U) |
                    (diskMetadataPointers[job->drive]->readOnly ? 2U : 0U);
        }
        busLogPushC0(BUS_EVT_WEB_DRIVE, (uint8_t)(job->drive & 0xFF), 0,
                     kind | (job->ok ? 0x100U : 0U) | (job->flag ? 0x200U : 0U), state);
    }
#endif

    taskENTER_CRITICAL(&s_jobMux);
    job->completed = true;
    bool wasAbandoned = job->abandoned;
    taskEXIT_CRITICAL(&s_jobMux);
    if (wasAbandoned) {
        destroyJob(job);
    } else {
        xSemaphoreGive(job->doneSem);
    }
}

static void updateStatusSnapshot(bool drivesIdle, uint32_t waitMs) {
    TickType_t ticks = waitMs ? pdMS_TO_TICKS(waitMs) : 0;
    if (!s_statusMutex || xSemaphoreTake(s_statusMutex, ticks) != pdTRUE) return;
    s_statusSnap.mode = configSettings.emulMode;
    s_statusSnap.drivesIdle = drivesIdle;
#if !ENABLE_MAC_LISA
    bool menuOn = isUnifiedApple2Mode(configSettings.emulMode) && menuIsMenuActive();
    s_statusSnap.menuActive = menuOn;
    s_statusSnap.autoBootTimeoutSec = isUnifiedApple2Mode(configSettings.emulMode)
        ? menuGetAutoBootTimeoutSec()
        : diskAssignments.autoBootTimeoutSec;
    s_statusSnap.pin9IsD2 = diskAssignments.pin9IsD2;
    s_statusSnap.bootMenu = diskAssignments.bootMenu;
    s_statusSnap.menuUpper = diskAssignments.menuUpper;
#else
    s_statusSnap.pin9IsD2 = true;
    s_statusSnap.bootMenu = true;
    s_statusSnap.menuUpper = false;
    s_statusSnap.menuActive = false;
    s_statusSnap.autoBootTimeoutSec = diskAssignments.autoBootTimeoutSec;
#endif
    strlcpy(s_statusSnap.boardName,
            diskAssignments.boardName[0] ? diskAssignments.boardName : "esfloppy",
            sizeof(s_statusSnap.boardName));
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
#if !ENABLE_MAC_LISA
        if (s_statusSnap.menuActive) {
            const char* pending = menuGetPendingSlotPath(i);
            s_statusSnap.inserted[i] = (pending[0] != '\0');
            s_statusSnap.writeProtect[i] = s_statusSnap.inserted[i] && menuGetPendingSlotWp(i);
            s_statusSnap.imageReadOnly[i] = false;
            if (s_statusSnap.inserted[i]) {
                strlcpy(s_statusSnap.filename[i], pending, sizeof(s_statusSnap.filename[i]));
            } else {
                s_statusSnap.filename[i][0] = '\0';
            }
            continue;
        }
#endif
        s_statusSnap.inserted[i] = diskMetadataPointers[i]->diskInserted;
        s_statusSnap.writeProtect[i] = diskMetadataPointers[i]->readOnly;
        s_statusSnap.imageReadOnly[i] = diskMetadataPointers[i]->imageReadOnly;
        if (s_statusSnap.inserted[i] && driveFilenames[i][0]) {
            if (!canonicalizePath(driveFilenames[i], s_statusSnap.filename[i], sizeof(s_statusSnap.filename[i]))) {
                strlcpy(s_statusSnap.filename[i], driveFilenames[i], sizeof(s_statusSnap.filename[i]));
            }
        } else {
            s_statusSnap.filename[i][0] = '\0';
        }
    }
    xSemaphoreGive(s_statusMutex);
}

void webServerStart(SdTaskParams* params) {
    s_params = params;
    initLogBuffer();
    s_jobQueue = xQueueCreate(8, sizeof(WebJob*));
    s_statusMutex = xSemaphoreCreateMutex();
    updateStatusSnapshot(true);
#if ENABLE_OLED_UI
    memcpy(s_oledSnapshot, OLED.getBufferPtr(), 1024);
    memcpy(s_lastPushedFb, s_oledSnapshot, 1024);
#endif

    readWifiFileFromSd();

    if (!normalizeBoardName(diskAssignments.boardName, s_bootBoardName, sizeof(s_bootBoardName))) {
        strlcpy(s_bootBoardName, "esfloppy", sizeof(s_bootBoardName));
    }

    if (s_wifiSsid[0] == '\0') {
        s_wifiEnabled = false;
        appendWifiLogOnSd("", "no /esfloppy_wifi.txt or empty SSID");
        webLog("WiFi disabled: no /esfloppy_wifi.txt or empty SSID");
    } else {
        s_wifiEnabled = true;
        WiFi.onEvent(onWiFiEvent);
        WiFi.persistent(false);
        WiFi.setHostname(s_bootBoardName);
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.setSleep(false);
        WiFi.begin(s_wifiSsid, s_wifiPass);
        if (MDNS.begin(s_bootBoardName)) {
            s_mdnsStarted = true;
        }
        s_wifiConnecting = true;
        s_wifiDeadlineMs = millis() + 20000;
        webLog("Hostname: %s.local", s_bootBoardName);
        webLog("WiFi connecting to %s...", s_wifiSsid);
#if HAS_BUS_DIAG
        busLogPushC0(BUS_EVT_WIFI, 1, 0, 0, 0);
#endif
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id = 0;
    config.task_priority = 5;
    config.stack_size = 6144;
    config.max_uri_handlers = 32;
    // When every socket is taken, close the least recently used one instead of refusing new ones
    config.lru_purge_enable = true;
#if ENABLE_OLED_UI
    config.close_fn = handleWsClose;
#endif

    if (httpd_start(&s_httpd, &config) == ESP_OK) {
        const httpd_uri_t uris[] = {
            {"/", HTTP_GET, handleRoot, nullptr, false, false, nullptr},
#if ENABLE_OLED_UI
            {"/api/cat.bin", HTTP_GET, handleCat, nullptr, false, false, nullptr},
#endif
            {"/f/c.woff2", HTTP_GET, handleFontChicago, nullptr, false, false, nullptr},
            {"/f/g.woff2", HTTP_GET, handleFontGeneva, nullptr, false, false, nullptr},
            {"/f/m.woff2", HTTP_GET, handleFontMonaco, nullptr, false, false, nullptr},
            {"/api/status", HTTP_GET, handleStatus, nullptr, false, false, nullptr},
            {"/api/files", HTTP_GET, handleFiles, nullptr, false, false, nullptr},
            {"/api/mount", HTTP_POST, handleMount, nullptr, false, false, nullptr},
            {"/api/eject", HTTP_POST, handleEject, nullptr, false, false, nullptr},
            {"/api/wp", HTTP_POST, handleWriteProtect, nullptr, false, false, nullptr},
            {"/api/delete", HTTP_POST, handleDelete, nullptr, false, false, nullptr},
            {"/api/rename", HTTP_POST, handleRename, nullptr, false, false, nullptr},
            {"/api/mkdir", HTTP_POST, handleMkdir, nullptr, false, false, nullptr},
            {"/api/upload", HTTP_POST, handleUpload, nullptr, false, false, nullptr},
            {"/api/download", HTTP_GET, handleDownload, nullptr, false, false, nullptr},
            {"/api/fwupdate", HTTP_POST, handleFwUpdate, nullptr, false, false, nullptr},
            {"/api/mode", HTTP_POST, handleMode, nullptr, false, false, nullptr},
#if !ENABLE_MAC_LISA
            {"/api/menu/arm", HTTP_POST, handleArmMenu, nullptr, false, false, nullptr},
            {"/api/test/arm", HTTP_POST, handleTestArm, nullptr, false, false, nullptr},
            {"/api/test/job", HTTP_POST, handleTestJob, nullptr, false, false, nullptr},
            {"/api/test/result", HTTP_GET, handleTestResult, nullptr, false, false, nullptr},
#endif
#if HAS_BUS_DIAG
            {"/api/buslog", HTTP_GET, handleBusLog, nullptr, false, false, nullptr},
#endif
            {"/api/wifi", HTTP_GET, handleWifiGet, nullptr, false, false, nullptr},
            {"/api/wifi", HTTP_POST, handleWifiPost, nullptr, false, false, nullptr},
            {"/api/settings", HTTP_POST, handleSettingsPost, nullptr, false, false, nullptr},
            {"/api/reboot", HTTP_POST, handleReboot, nullptr, false, false, nullptr},
            {"/api/logs", HTTP_GET, handleLogsGet, nullptr, false, false, nullptr},
            {"/api/logs/clear", HTTP_POST, handleLogsClear, nullptr, false, false, nullptr},
#if ENABLE_OLED_UI
            {"/ws", HTTP_GET, handleWs, nullptr, true, false, nullptr},
#endif
        };
        for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
            httpd_uri_t route = uris[i];
            if (route.method == HTTP_POST) {
                // Every POST changes state: check X-ESFloppy and Origin first (csrfPostGuard)
                route.user_ctx = (void*)route.handler;
                route.handler = csrfPostGuard;
            } else if (!route.is_websocket) {
                route.user_ctx = (void*)route.handler;
                route.handler = hostGetGuard;
            }
            esp_err_t regErr = httpd_register_uri_handler(s_httpd, &route);
            if (regErr != ESP_OK) {
                webLog("HTTP route %s registration failed: %d", uris[i].uri, (int)regErr);
            }
        }
        webLog("HTTP server started on port 80");
    }
}

#if USE_SDMMC
// Closes every image after the SD card was lost: JOB_EJECT with flag set keeps the saved
// assignments, uses the drive's own eject path (Core 1 eject for Disk II and 3.5", direct
// close for SmartPort), and with the boot menu up closes only real images (test agent slots),
// never the virtual menu disks. Chain modes eject from the end of the chain first.
static void ejectAllDrivesForCardLoss() {
    WebJob* job = new WebJob();
    job->doneSem = xSemaphoreCreateBinary();
    if (!job->doneSem) {
        delete job;
        return;
    }
    for (int i = MAX_DRIVE_SLOTS - 1; i >= 0; i--) {
        if (!isValidDriveForMode(i, configSettings.emulMode) || !driveHoldsImage(i)) continue;
        job->type = JOB_EJECT;
        job->drive = i;
        job->flag = true;
        job->ok = false;
        job->abandoned = false;
        job->completed = false;
        job->err[0] = '\0';
        executeJobInSdTask(job);
        xSemaphoreTake(job->doneSem, 0);
        if (!job->ok) webLog("Drive %d eject failed: %s", i + 1, job->err);
    }
    vSemaphoreDelete(job->doneSem);
    delete job;
}

static bool allDrivesClosed() {
    for (int i = 0; i < MAX_DRIVE_SLOTS; i++) {
        if (driveHoldsImage(i)) return false;
    }
    return true;
}

// The S3 CAM has no card detect pin, so poll the card while the drives are idle.
// On loss, eject every drive so no image keeps writing to sectors mapped from the old card.
static void sdCardCheck() {
    static uint8_t s_sdFailCount = 0;
    static bool s_remountBlockedLogged = false;
    uint32_t now = millis();
    // Check once a second, and sooner after a failed check
    uint32_t interval = (s_sdFailCount > 0 && !s_sdLost) ? 200 : 1000;
    if ((now - s_sdCheckMs) < interval) return;
    s_sdCheckMs = now;
    if (!s_sdLost) {
        if (sdCardPresent()) {
            s_sdFailCount = 0;
            return;
        }
        // One missed status reply is not a lost card. Three in a row are
        if (++s_sdFailCount < 3) return;
        s_sdFailCount = 0;
        webLog("SD card lost, ejecting all drives");
        if (s_uploadOpen) {
            s_uploadFile.close();
            s_uploadOpen = false;
        }
        // Forget the staging file name, so nothing is removed on a card put in later
        s_uploadPath[0] = '\0';
        s_uploadDest[0] = '\0';
        if (s_dlOpen) {
            s_dlFile.close();
            s_dlOpen = false;
        }
        s_sdLost = true;
        s_remountBlockedLogged = false;
        ejectAllDrivesForCardLoss();
        updateStatusSnapshot(true, 50);
        return;
    }
    // A drive that still holds an image keeps a sector map of the old card, and would write
    // to those sectors on the new one. So remount only once every drive is closed
    if (!allDrivesClosed()) {
        ejectAllDrivesForCardLoss();
        if (!allDrivesClosed()) {
            if (!s_remountBlockedLogged) {
                webLog("SD card remount waits for every drive to close");
                s_remountBlockedLogged = true;
            }
            return;
        }
    }
    if (sdCardRemount()) {
        s_sdLost = false;
        webLog("SD card found and remounted");
        // The card may have been pulled while an upload was put in place
        recoverInterruptedUpload();
    }
}
#endif

void webServerPoll(bool drivesIdle) {
    // A Disk II drive with its motor on is in use even when the
    // track buffer serves it with no SD command.
    {
        uint32_t m = configSettings.emulMode;
        int disk2Count = 0;
        if (m == ModeSingleDiskII || m == ModeIntDisk3) disk2Count = 1;
        else if (m == ModeDualDiskII || isUnifiedApple2Mode(m)) disk2Count = 2;
        for (int d = 0; d < disk2Count; d++) {
            if (getTrackParams(d)->motorOn) webNoteDriveAccess((uint32_t)d);
        }
        // One log line per change of the most recent drive, at most one a
        // second, so a boot that swaps drives fast does not fill the log.
        uint32_t nowMs = millis();
        int cur = s_lastAccessDrive;
        if (!driveRecentlyActive(cur, DRIVE_ACTIVE_LOG_HOLD_MS, nowMs)) cur = -1;
        if (cur != s_loggedActiveDrive && (nowMs - s_lastActiveLogMs) >= DRIVE_ACTIVE_LOG_GAP_MS) {
            s_loggedActiveDrive = cur;
            s_lastActiveLogMs = nowMs;
            if (cur < 0) {
                webLog("Active drive: none");
            } else {
                char lbl[16];
                driveLabelFor(m, cur, lbl, sizeof(lbl));
                webLog("Active drive: %s", lbl);
            }
        }
    }
#if USE_SDMMC
    if (drivesIdle && (!s_params || !s_params->sdTaskInterface->start)) {
        sdCardCheck();
    }
#endif
#if HAS_BUS_DIAG
    if (drivesIdle && !s_sdLost && (!s_params || !s_params->sdTaskInterface->start)) {
        busLogFlushToSd(false);
    }
#endif
    if (s_wifiEnabled) {
        bool staUp = (WiFi.status() == WL_CONNECTED) || WiFi.isConnected();
        if (staUp) {
            if (s_wifiConnecting) {
                s_wifiConnecting = false;
                webLog("WiFi connected: %s", WiFi.localIP().toString().c_str());
#if HAS_BUS_DIAG
                busLogPushC0(BUS_EVT_WIFI, 2, 0, (uint32_t)WiFi.localIP(), 0);
#endif
            }
            if (!s_mdnsStarted && MDNS.begin(s_bootBoardName)) {
                s_mdnsStarted = true;
            }
            s_discEventPending = false;
        } else {
            if (s_wifiConnecting && (int32_t)(millis() - s_wifiDeadlineMs) >= 0) {
                s_wifiConnecting = false;
                uint8_t r = s_lastDiscReason;
                s_discEventPending = false;
                if (r != 0) {
                    snprintf(s_pendingWifiReason, sizeof(s_pendingWifiReason),
                        "join timeout (%s, code %u)", wifiDisconnectReasonStr(r), (unsigned)r);
                } else {
                    wl_status_t st = WiFi.status();
                    const char* stStr = (st == WL_NO_SSID_AVAIL) ? "SSID_NOT_FOUND" :
                                        (st == WL_CONNECT_FAILED) ? "CONNECT_FAILED" : "NO_IP";
                    snprintf(s_pendingWifiReason, sizeof(s_pendingWifiReason),
                        "join timeout (%s, status %d)", stStr, (int)st);
                }
                s_pendingWifiLog = true;
                webLog("WiFi %s", s_pendingWifiReason);
#if HAS_BUS_DIAG
                busLogPushC0(BUS_EVT_WIFI, 4, 0, (uint32_t)r, (uint32_t)WiFi.status());
#endif
            } else if (!s_wifiConnecting && s_discEventPending) {
                uint8_t r = s_lastDiscReason;
                s_discEventPending = false;
                snprintf(s_pendingWifiReason, sizeof(s_pendingWifiReason),
                    "disconnected (%s, code %u)", wifiDisconnectReasonStr(r), (unsigned)r);
                s_pendingWifiLog = true;
                webLog("WiFi %s", s_pendingWifiReason);
#if HAS_BUS_DIAG
                busLogPushC0(BUS_EVT_WIFI, 3, 0, (uint32_t)r, 0);
#endif
            }
            // The core does not reconnect after every disconnect reason (not when the access
            // point sends the station away with reason 8, or after a second AUTH_FAIL). Try
            // again once it has been quiet for a minute, or the board stays off the network.
            // No flash write: WiFi.persistent(false) keeps the WiFi settings in RAM
            const uint32_t kWifiRetryMs = 60000;
            uint32_t lastDiscMs = s_lastDiscMs; // Read before millis(), the event task can change it
            uint32_t now = millis();
            if (!s_wifiConnecting && (now - lastDiscMs) >= kWifiRetryMs && (now - s_lastWifiRetryMs) >= kWifiRetryMs) {
                s_lastWifiRetryMs = now;
                WiFi.reconnect();
            }
        }
    }

    if (s_pendingWifiLog && drivesIdle) {
        uint32_t now = millis();
        if (!s_hasLoggedWifi || (now - s_lastWifiLogMs) >= 60000UL) {
            appendWifiLogOnSd(s_wifiSsid, s_pendingWifiReason);
            s_lastWifiLogMs = now;
            s_hasLoggedWifi = true;
        }
        s_pendingWifiLog = false;
    }

    int jobsDone = 0;
    while ((!s_params || !s_params->sdTaskInterface->start) && s_jobQueue && jobsDone < 4) {
        WebJob* job = nullptr;
        if (!drivesIdle) {
            // The test agent keeps the bus busy all the time (mailbox polls), so
            // while it is armed the test jobs and the folder listing run anyway. Every other
            // job (mount, eject, upload...) still waits for idle drives.
            WebJob* head = nullptr;
            if (xQueuePeek(s_jobQueue, &head, 0) != pdTRUE || !head) break;
            bool testOk = false;
#if !ENABLE_MAC_LISA
            testOk = menuIsTestAgentArmed() &&
                     (head->type == JOB_TEST_ARM || head->type == JOB_TEST_JOB ||
                      head->type == JOB_TEST_RESULT || head->type == JOB_LIST_DIR);
#endif
            if (!testOk) {
                // A job whose caller gave up must not hold up the test jobs behind it.
                // executeJobInSdTask only frees it. The two END jobs have work to do, so they wait
                taskENTER_CRITICAL(&s_jobMux);
                bool dead = head->abandoned && head->type != JOB_UPLOAD_END && head->type != JOB_DOWNLOAD_END;
                taskEXIT_CRITICAL(&s_jobMux);
                if (!dead) break;
            }
        }
        if (xQueueReceive(s_jobQueue, &job, 0) == pdTRUE && job) {
            executeJobInSdTask(job);
            jobsDone++;
        } else {
            break;
        }
    }

    updateStatusSnapshot(drivesIdle);

#if ENABLE_OLED_UI
    const uint8_t* fb = OLED.getBufferPtr();
    bool fbChanged = oledFrameDirty || (memcmp(s_lastPushedFb, fb, 1024) != 0);
    if (fbChanged && s_httpd && (millis() - s_lastWsPushMs >= 50)) {
        if (s_statusMutex && xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            oledFrameDirty = false;
            s_lastWsPushMs = millis();
            memcpy(s_lastPushedFb, fb, 1024);
            memcpy(s_oledSnapshot, fb, 1024);
            xSemaphoreGive(s_statusMutex);

            bool hasClient = false;
            bool queueWork = false;
            taskENTER_CRITICAL(&s_wsMux);
            for (int i = 0; i < MAX_WS_CLIENTS; i++) {
                if (s_wsFds[i] >= 0) {
                    hasClient = true;
                    break;
                }
            }
            if (hasClient && !s_wsWorkPending) {
                s_wsWorkPending = true;
                queueWork = true;
            }
            taskEXIT_CRITICAL(&s_wsMux);

            if (queueWork) {
                if (httpd_queue_work(s_httpd, wsBroadcastWork, nullptr) != ESP_OK) {
                    taskENTER_CRITICAL(&s_wsMux);
                    s_wsWorkPending = false;
                    taskEXIT_CRITICAL(&s_wsMux);
                }
            }
        }
    }
#endif
}

bool webServerSdLost() {
    return s_sdLost;
}

// Finishes an interrupted upload. Runs on the SD task at start, before the SD updater, the web
// server and the drives use the card
void webServerRecoverUpload() {
    recoverInterruptedUpload();
}

// True when a web download is reading the file at path (any name for it). SD task only
bool webServerFileIsDownloading(const char* path) {
    if (!s_dlOpen || !path || !path[0]) return false;
    char canon[512];
    if (!canonicalizePath(path, canon, sizeof(canon))) return false;
    return isBeingDownloaded(canon);
}

void webServerCloseUpload() {
    if (s_uploadOpen) {
        s_uploadFile.sync();
        s_uploadFile.close();
        s_uploadOpen = false;
    }
    s_uploadPath[0] = '\0';
    s_uploadDest[0] = '\0';
    if (s_dlOpen) {
        s_dlFile.close();
        s_dlOpen = false;
    }
}

bool webServerIsStaConnected() {
    return s_wifiEnabled && ((WiFi.status() == WL_CONNECTED) || WiFi.isConnected());
}

void webServerGetIpString(char* out, size_t cap) {
    if (!out || cap == 0) return;
    out[0] = '\0';
    if (webServerIsStaConnected()) {
        String ip = WiFi.localIP().toString();
        strlcpy(out, ip.c_str(), cap);
    }
}

bool webServerIsRunning() {
    return s_httpd != nullptr;
}

bool webServerWifiConfigured() {
    return s_wifiEnabled;
}

bool webServerHasStaIp() {
    return webServerIsStaConnected() && (uint32_t)WiFi.localIP() != 0;
}

#endif // HAS_WIFI
