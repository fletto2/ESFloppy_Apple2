#pragma once
#include <stdint.h>
#include <stddef.h>
#include "board.h"
#include "types.h"

#if !ENABLE_MAC_LISA || defined(MENU_MAILBOX_HOST_TEST)

#define MENU_PROTO_VERSION      1
#define MENU_CMD_TRACK          34
#define MENU_RSP_TRACK          35
#define MENU_SP_CMD_BLOCK       272
#define MENU_SP_RSP_BLOCK_BASE  280
#define MENU_SP_RSP_BLOCKS      8
#define MENU_SP_TOTAL_BLOCKS    288

#define MENU_CMD_STATUS         0x01
#define MENU_CMD_CHDIR          0x02
#define MENU_CMD_LIST_PAGE      0x03
#define MENU_CMD_MOUNT          0x04
#define MENU_CMD_EJECT          0x05
#define MENU_CMD_TOGGLE_WP      0x06
#define MENU_CMD_BOOT           0x07
#define MENU_CMD_SAVE_PREFS     0x08
#define MENU_CMD_TEST_NEXT      0x40
#define MENU_CMD_TEST_RESULT    0x41

#define MENU_OK                 0
#define MENU_ERR_BAD_PACKET     1
#define MENU_ERR_BAD_OPCODE     2
#define MENU_ERR_BAD_SLOT       3
#define MENU_ERR_BAD_INDEX      4
#define MENU_ERR_NOT_DIR        5
#define MENU_ERR_BAD_FORMAT     6
#define MENU_ERR_OPEN_FAILED    7
#define MENU_ERR_BAD_ARG        8

// CMD_STATUS reply byte with the REM (removable) setting, one bit per slot
// index. The folder name ends at byte 108, the slot names start at 128.
#define MENU_STATUS_REM_MASK    112

#define MENU_FLAG_SD_PRESENT    0x0001
#define MENU_FLAG_WIFI_UP       0x0002
#define MENU_FLAG_SP_ACTIVE     0x0004
#define MENU_FLAG_TEST_AGENT    0x0008
#define MENU_FLAG_UPPER         0x0010  // show text in capitals only

#define MENU_ITEM_DIR           0x01
#define MENU_ITEM_DISK2         0x02
#define MENU_ITEM_SMARTPORT     0x04
#define MENU_ITEM_SONY35        0x08

#define MENU_PAGE_SIZE          12
#define MENU_ENTRY_REC_SIZE     40
#define MENU_MAX_DIR_ENTRIES    512
#define MENU_OVERRIDE_SIZE      (4 * 4096)

enum MenuTestJobOp : uint8_t {
    TEST_OP_IDLE       = 0,
    TEST_OP_PING       = 1,
    TEST_OP_SCREEN     = 2,
    TEST_OP_SP_STATUS  = 3,
    TEST_OP_SP_READ    = 4,
    TEST_OP_SP_WRITE   = 5,
    TEST_OP_D525_READ  = 6,
    TEST_OP_D525_WRITE = 7,
    TEST_OP_SEEK_SWEEP = 8,
    TEST_OP_MIX        = 9,
    TEST_OP_BOOT       = 10
};

struct MenuTestJobRequest {
    uint8_t op;
    uint8_t unit;
    uint8_t slot;
    uint8_t flags;
    uint32_t startLba;
    uint16_t count;
    uint32_t seed;
    char path[256];
};

struct MenuTestResultState {
    bool armed;
    bool busy;
    bool done;
    uint16_t jobId;
    uint8_t op;
    uint8_t unit;
    uint8_t slot;
    uint8_t agentStatus;
    uint16_t errorCount;
    uint32_t blocksDone;
    uint32_t vblTicks;
    uint16_t agentCrc16;
    uint16_t sdCrc16;
    bool sdVerified;
    bool crcMatch;
    uint16_t firstBadIdx;
    uint32_t detail;
    uint16_t extraLen;
    uint8_t extra[224];
};

// Track 0..3 virtual menu init and reboot helpers
void menuArmVirtualDisks(bool holdButton);
bool menuReArmVirtualDisks();  // false: Core 1 busy or unflushed data, nothing changed
void menuEnsureDirScanned();

// Boot commit lifecycle after CMD_BOOT
bool menuIsMenuActive();
bool menuIsBootCommitPending();
extern volatile bool g_menuCommitBusy;  // set while the boot commit swaps slots
bool menuCommitBootMounts();  // false: not committed (Core 1 hold timed out or eject running)
bool menuIsBootReplyRead();   // CMD_BOOT pending and its reply already served to the host
void menuPollBootCommit(volatile SdTaskInterface* sdTaskInterface, TrackParams* d1Params);

// Virtual Disk II and SmartPort handlers called on Core 0 from SDTask.cpp
void menuHandleDiskIIWriteTrack(const uint8_t* decoded4K);
bool menuServeDiskIITrack(uint8_t track, uint8_t* decoded4K);
bool menuServeSmartPortBlock(uint32_t lba, uint8_t* block512);
bool menuHandleSmartPortWriteBlock(uint32_t lba, const uint8_t* block512);

// Direct command processor (also exposed for host unit tests)
void menuProcessCommandPacket(const uint8_t* cmd256, uint8_t* reply4096);
const uint8_t* menuGetReplyBuffer();

// Remembered slot state accessors used by WebServer and GPIO 21 runtime controls
int menuGetActiveSlotCount();
const char* menuGetCurrentDir();
const char* menuGetPendingSlotPath(int slot);
bool menuGetPendingSlotWp(int slot);
uint8_t menuGetAutoBootTimeoutSec();
bool menuIsHoldButtonActive();
void menuSyncSlotFromWeb(int slot, const char* path, bool wp);
void menuSetAutoBootTimeoutSec(uint8_t sec);
bool menuCycleOrSwapDisks();

// WiFi test rig helpers
uint16_t menuCrc16Ccitt(const uint8_t* data, size_t len, uint16_t init = 0xFFFFU);
bool menuArmTestAgent(bool armed);
bool menuIsTestAgentArmed();
bool menuTestSubmitJob(const MenuTestJobRequest& req, uint16_t* outJobId, char* outErr, size_t outErrCap);
void menuTestGetState(MenuTestResultState* out);
void menuTestReset();

#ifdef MENU_MAILBOX_HOST_TEST
void menuHostSetRoot(const char* rootPath);
void menuHostSetWifiIp(const char* ipStr, bool connected);
void menuHostSetBootConfigPath(const char* cfgPath);
void menuHostSetDownloading(const char* path); // "" = no web download running
#endif

#endif
