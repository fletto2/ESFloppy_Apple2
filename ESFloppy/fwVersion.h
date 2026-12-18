// ESFloppy's current firmware version and a struct representing a header for ESFloppy firmware update files
#pragma once
#include "board.h"

#if !ENABLE_MAC_LISA
#define FIRMWARE_VERSION "2.1.48"
#else
#define FIRMWARE_VERSION "2.0.9"
#endif

// Firmware Changelog:
// 1.0 - Initial release
// 2.0 - Added DCD (HD20), SmartPort, and Disk II/III emulation
// 2.0.1 - S3 CAM web OTA validation, rollback guard, and status reporting
// 2.0.2 - S3 CAM Mac System 6 Control Panel web UI
// 2.0.3 - S3 CAM draggable System 6 UI, 50% gray desktop, 72dpi bitmap fonts
// 2.0.4 - S3 CAM bug fixes
// 2.0.5 - S3 CAM Sony mode: Mac disk-in polling no longer blocks Web UI jobs
// 2.0.6 - S3 CAM Web UI grays out MFM (720K, 1.44MB) images in Sony mode
// 2.0.7 - S3 CAM HD20 mode: Mac status polling no longer blocks Web UI jobs
// 2.0.8 - S3 CAM SD card pull and reinsert recovery, file list follows host eject and insert
// 2.0.9 - S3 CAM rebased on the public ESFloppy 2.0 source with the author's bug fixes
// 2.1.0 - Apple II boot menu: unified Disk II and SmartPort loop (Mode 10), 6502 menu, mailbox, remembered mounts, auto-boot
// 2.1.1 - Live bus state in /api/status and the bus event log (/api/buslog)
// 2.1.2 - Boot menu keeps the screen holes and $03F0-$03FF, longer settle wait, SEI and CLD before the boot jump
// 2.1.3 - Remove OLED/button UI on web builds, add board name and auto-boot UI settings, inline menu countdown
// 2.1.4 - Apple IIc and IIgs Unified modes, dual Sony 3.5" drives, full-slot 40x24 boot menu, multi-file web upload, WiFi test rig
// 2.1.5 - Fix loop: DB-19 pin 9 setting, no Sony setup in IIc mode, IIgs menu on Disk II only, IIgs menu order S6 S5 SP
// 2.1.6 - Boot menu bypass setting (menu=0): modes 10 and 11 serve the mounted images at power-on
// 2.1.7 - Menu Disk II read and write loops at standard timing, Boot Menu Off applies at once, active drive in the Web UI, Disk II write bus log records, idle IIgs no longer shows drive activity
// 2.1.8 - Menu keys: digits select, Return mounts, B boots. Web UI mount swaps in one step, removable SmartPort units (REM), 140K .po on SmartPort, quieter bus log
// 2.1.9 - Core 1 held during menu commit and disk swap, SmartPort SD timeout keeps its buffer, 3.5" stash no longer stalls with the motor on, IIgs 3.5" polling no longer commits the menu early, host 3.5" eject persists, board marker check on firmware updates, X-ESFloppy header and Origin check on web POSTs, OTA confirmed only after WiFi gets an IP, mounts wait for an eject to close the image
// 2.1.10 - GS/OS: 3.5" disk switched sense reads 1 = switched (MAME), Modes 10 and 11 keep all 4 SmartPort units on the chain (empty and floppy-size units removable, larger images fixed, REM setting removed), the boot menu commit no longer reports a disk switch on SmartPort or 3.5"
// 2.1.11 - The boot commit's 3.5" "no disk switch" mark covers only the commit's own invalidate: a Web UI eject or flush that replaces it drops the mark, so later inserts still report a switch
// 2.1.12 - Review fixes: Web UI and button ejects and flushes wait for a drive's pending request instead of replacing it (a replaced invalidate kept the old image's track buffer); a Core 1 hold no longer aborts a SmartPort command in mid-handshake; the boot menu refuses to mount one image in two slots
// 2.1.13 - Port of the S3 CAM 2.0.11 and 2.0.12 web and SD fixes: mounted checks catch FAT name aliases (8.3 names, trailing dot or space), WiFi file hidden and protected, staged uploads with power-cut recovery, downloads block WP-off, delete, replace and mount of the file, SD card loss needs 3 failed checks and remount waits for every drive to close, superfloppy cards mount, update file removed before the boot switch, idle boot menu no longer blocks web jobs
// 2.1.14 - SmartPort in Modes 10 and 11: the first READ or WRITE after a disk insert is served (UniDisk 3.5 behavior), the switch is reported by STATUS bit 0 only; ACK is driven low with its output latch cleared, so a write-protected 5.25" disk or the 3.5" sense no longer kills SmartPort until a board restart; new SP_UNFIN bus log record for a SmartPort command that never finished
// 2.1.15 - A 140K .dsk or .do (DOS sector order) is refused on every SmartPort unit, on every mount path, with "Incompatible image format" (GS/OS asked to format one); new WEB_DRIVE bus log record for Web UI mount, eject and write protect changes
// 2.1.16 - Review fixes: a SmartPort disk swapped in the Web UI while the bus was idle now reports the switch; a reboot, mode change, update or SD card loss no longer empties the saved 3.5" slots; a power cut during a config save can no longer damage the SD card's file system or the config; a STATUS reply with an error no longer clears a pending disk switch
// 2.1.17 - Port of the S3 CAM 2.0.13 fixes: a web upload takes the place of a file in one sector write, so a power cut can no longer lose the file or damage the card, also after read and write errors; uploads without a usable Content-Length and names the card cannot hold are refused before any data is sent; WiFi save checks its writes and the 32 byte SSID limit; a lost WiFi connection is tried again after a quiet minute; web page file list and write protect box fixes
// 2.1.18 - New Folder in the Files tab and POST /api/mkdir?path= (the test runner needs /test/)
// 2.1.19 - SmartPort reads and writes of the virtual menu or test agent unit no longer count as drive activity, so the test agent's mailbox polling no longer holds every web job
// 2.1.20 - While the test agent is armed, test jobs and the folder listing run with the bus busy (the agent's Disk II mailbox keeps it busy all the time), other web jobs still wait for idle drives
// 2.1.21 - Test agent looks for SmartPort from slot 5 down, not slot 7 (a SCSI card in slot 7 hung its STATUS)
// 2.1.22 - Test agent turns the Disk II motor off and waits 300 ms before a SmartPort call (with the motor on the IIgs SmartPort call never reached the bus)
// 2.1.23 - Test agent Disk II mailbox seeks Drive 1 from its own saved track, not the Drive 2 head left by a D2 job
// 2.1.24 - 6502 Disk II seek (menu and test agent) starts its phase walk from the selected drive's own track, so D1 and D2 no longer share one phase index
// 2.1.25 - Mode 11: a 3.5" eject or flush request is taken while the host holds a Disk II drive enabled, not only on an idle bus
// 2.1.26 - /api/status bus.sonyEjReq: pending 3.5" eject or flush request per drive
// 2.1.27 - /api/status bus.d2PassMaxCyc and d2PassSlips: Core 1 pass time while Disk II owns the bus
// 2.1.28 - /api/status bus: Disk II track buffer state (loads copied, waits on WRQ low, load pending, owner drive and track)
// 2.1.29 - /api/status bus: RDA pin routing, output enable and disk inserted while a Disk II drive is selected
// 2.1.30 - /api/status bus pinRda and pinWrprot: full GPIO matrix, pin and IO MUX registers
// 2.1.31 - Core 1 Disk II probes of 2.1.27 to 2.1.29 built only with ISS140_DIAG=1
// 2.1.32 - Disk II read: 1 us RDA pulse and return right after it, so the main loop has 3 us before the next edge, not 2 us (Mode 11 Disk II lost sectors)
// 2.1.33 to 2.1.40 - bisect and probe builds (ISS140_NOSONY levels, Disk II edge lateness probe)
// 2.1.41 - Mode 11: the 3.5" request check in the Disk II branch runs once in 4096 passes, not every pass, so Disk II read edges are on time
// 2.1.42 - Disk II read: up to 8 bits a pass while the phases, enables, WRQ and /EN3.5 stay still, so the per pass housekeeping runs once a byte, not once a bit
// 2.1.43 - Test agent waits 3 VBL frames after a D525 seek before it reads, as DOS lets the head settle
// 2.1.44 - Test agent then waits for the first nibble, up to 1 s, before a D525 read: a track load can queue behind the D1 mailbox write-back
// 2.1.45 - Test job route flushes a dirty 3.5" buffer of another slot before a slot swap: after a 3.5" write an idle host never steps, so the swap was refused as "Drive busy" for good
// 2.1.46 - Web rename, delete and New Folder are safe against power cuts and card errors, and leftover long name parts no longer block or hide a file
// 2.1.47 - Review fixes: a 5.25" read after a pause of 9 to 18 s no longer freezes the board for up to 9 s; Disk II read edges after a burst are on time and every RDA pulse is 1 us; removing old bus logs and growing a full folder are safe against power cuts; test agent: a write job can no longer reach a user image, disarm works after a 3.5" write, no endless waits
// 2.1.48 - Smaller firmware (90% of the app partition, was 97%): boot disk images stored once, status reply and track encoder built for size

struct FirmwareUpdateHeader {
    char magicString[8]; // A magic string "ESFloppy" that identifies this as an ESFloppy firmware update file
    char versionString[8]; // The firmware version string for this update file
    uint32_t firmwareSize; // The size of the firmware binary in bytes
    uint32_t firmwareCRC; // A 32-bit CRC of the firmware binary
};