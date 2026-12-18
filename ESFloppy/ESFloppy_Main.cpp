#include <Arduino.h>
#include "types.h"
#if ENABLE_MAC_LISA
#include "dcdInterface.h"
#include "twiggyInterface.h"
#endif
#if ENABLE_SONY
#include "LEDC.h"
#include "BusDiag.h"
#include "sonyInterface.h"
#endif
#include "disk2Interface.h"
#include "SDTask.h"
#include "smartPortInterface.h"
#if !ENABLE_MAC_LISA
#include "apple2Interface.h"
#endif

// Watchdog timer write enable register and value
#define TIMG1_WDT_WE_REG 0x60020064
#define TIMG1_WDT_WE 0x050D83AA1

// Watchdog timer configuration register and enable bit
#define TIMG1_WDT_CONF_REG 0x60020048
#define TIMG1_WDT_EN 1 << 31

#if ENABLE_MAC_LISA
// Buffer for decoded sectors for each side of the disk (2 sides, max 22 sectors per track)
static DecodedSonyTwiggySector trackBufferDecoded[2][SONY_MAX_SECTORS];
static GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS]; // Buffer for GCR-encoded sectors for each side of the disk
#else
// Dedicated Apple II buffers: 8 KB live + 8 KB staging Disk II flux and 520 B SmartPort block
static uint8_t disk2LiveBuffer[DISK_II_MAX_TRACK_SIZE];
static uint8_t disk2StagingBuffer[DISK_II_MAX_TRACK_SIZE];
static uint8_t spBlockBuffer[SP_BLOCK_BUFFER_SIZE];
#if ENABLE_SONY
// Sony 3.5" track buffers: GCR in internal DRAM (Core 1 streams it), decoded sectors allocated in PSRAM (Core 0 only)
static GcrSonyTwiggySector trackBufferGCR[2][SONY_MAX_SECTORS];
#if !defined(BOARD_S3CAM)
static DecodedSonyTwiggySector trackBufferDecodedStorage[2][SONY_MAX_SECTORS];
#endif
#endif
#endif

DiskImageMetadata diskMetadata[MAX_DRIVE_SLOTS]; // Metadata for the disk images, one for each drive
#if ENABLE_MAC_LISA
DiskImageMetadata* diskMetadataPointers[4] = {&diskMetadata[0], &diskMetadata[1], &diskMetadata[2], &diskMetadata[3]};
#elif ENABLE_SONY
DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS] = {
    &diskMetadata[0], &diskMetadata[1], &diskMetadata[2], &diskMetadata[3],
    &diskMetadata[4], &diskMetadata[5], &diskMetadata[6], &diskMetadata[7]
};
#else
DiskImageMetadata* diskMetadataPointers[MAX_DRIVE_SLOTS] = {
    &diskMetadata[0], &diskMetadata[1], &diskMetadata[2], &diskMetadata[3], &diskMetadata[4], &diskMetadata[5]
};
#endif
// Make an SdTaskInterface struct; make sure it's volatile since it's shared between two cores
volatile SdTaskInterface sdTaskInterface = {0, 0, 1, 1, READ_TRACK, false, true, 0, false, false, false, false};

#if ENABLE_MAC_LISA
// Make an instance of the SdTaskParams struct and initialize it with the appropriate pointers
SdTaskParams sdTaskParams = {&sdTaskInterface, trackBufferGCR, trackBufferDecoded, {diskMetadataPointers[0], diskMetadataPointers[1], diskMetadataPointers[2], diskMetadataPointers[3]}};
#elif ENABLE_SONY
SdTaskParams sdTaskParams = {
    &sdTaskInterface,
    disk2LiveBuffer,
    disk2StagingBuffer,
    spBlockBuffer,
    trackBufferGCR,
#if defined(BOARD_S3CAM)
    nullptr,
#else
    trackBufferDecodedStorage,
#endif
    {diskMetadataPointers[0], diskMetadataPointers[1], diskMetadataPointers[2], diskMetadataPointers[3],
     diskMetadataPointers[4], diskMetadataPointers[5], diskMetadataPointers[6], diskMetadataPointers[7]}
};
#else
SdTaskParams sdTaskParams = {&sdTaskInterface, disk2LiveBuffer, disk2StagingBuffer, spBlockBuffer, {diskMetadataPointers[0], diskMetadataPointers[1], diskMetadataPointers[2], diskMetadataPointers[3], diskMetadataPointers[4], diskMetadataPointers[5]}};
#endif

// This is the struct that holds all of the system settings that are saved to NVS and loaded on boot
extern ConfigSettings configSettings;

void setup() {
    init(); // Init the ESP32 Arduino core
#if ENABLE_MAC_LISA && ENABLE_SONY
    initLEDC(RDA); // Initialize the LEDC peripheral on the RDA pin for sending TACH pulses
    setDuty(128); // Set the LEDC duty cycle to 50%
    enableLEDCOutput(true); // And enable its output (note that this doesn't actually connect it to the pin though)
#endif
    // On Apple II builds the Sony LEDC and decoded buffer are set up
    // by the SD task once it has read the mode, and only in mode 11 (IIgs)
    // Keep shared bus enable lines pulled up before initPins(), and set RDA high until setup finishes
    pinMode(DR1_ENABLE1, INPUT_PULLUP);
    pinMode(DR0_ENABLE2, INPUT_PULLUP);
    pinMode(MT1_EN35_INT_EXT, INPUT_PULLUP);
    pinMode(RDA, OUTPUT);
    digitalWrite(RDA, 1);

    // Now we need to create a task to handle SD card ops, the OLED, and serial comms on the other core
    // This way, the main core can focus solely on the time-critical task of sending data to the Lisa
    // Now that I think about it, we're basically doing what Floppy Emu does, with our main core being the CPLD and our SD core being the AVR
    xTaskCreatePinnedToCore(
        sdCardTask, // The function to run on the other core
        "sdCardTask", // A name for the task, it doesn't really matter
#if defined(BOARD_S3CAM)
        10240, // Stack for SDMMC, WiFi, mDNS, and httpd polling
        &sdTaskParams, // Pass a pointer to the SdTaskParams struct
        10, // Above httpd (5), below lwIP (18) and WiFi (23)
#else
        8192, // The stack size for the task in bytes
        &sdTaskParams, // Pass a pointer to the SdTaskParams struct
        1, // Give it a priority of 1, same as the main core loop task
#endif
        NULL, // Don't return a handle to the task since we don't need it
        xPortGetCoreID() == 0 ? 1 : 0 // Put the task on whichever core we're not currently running on
    );

    while(!sdTaskInterface.initDone); // Wait for the SD card task to finish initializing before we continue

    // Just like ESProFile, we need to disable the interrupt watchdog timer
    // For the sake of speed, we have to disable interrupts throughout our entire program, and the watchdog would trigger and break everything
    // Note that this ONLY disables things on this core; the other core is still free to use interrupts all it wants
    REG_WRITE(TIMG1_WDT_WE_REG, TIMG1_WDT_WE); // Enable writing to the watchdog timer registers
    REG_CLR_BIT(TIMG1_WDT_CONF_REG, TIMG1_WDT_EN); // And clear the timer's enable bit to disable it
    noInterrupts(); // Now that it's safe to do so, disable interrupts for the rest of the program
}

__attribute__((optimize("Ofast"))) IRAM_ATTR void loop() {
#if ENABLE_MAC_LISA
    // In the main loop here, we just need to run the appropriate drive interface loop based on the emulation mode set in configSettings
    if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
        // If it's a 400K or 800K disk, then run the Sony loop
        sonyLoop(&sdTaskInterface, trackBufferGCR, diskMetadataPointers);
    }
    else if (configSettings.emulMode == ModeTwiggy) {
        // If it's a Twiggy disk, then run the Twiggy loop (duh)
        twiggyLoop(&sdTaskInterface, trackBufferGCR, diskMetadataPointers);
    } else if (configSettings.emulMode == ModeDCD) {
        // If it's a DCD-compatible (Hard Disk 20) disk, then run the DCD loop
        dcdLoop(&sdTaskInterface, (uint8_t *)trackBufferDecoded, diskMetadataPointers);
    } else if (configSettings.emulMode == ModeSmartPortHD || configSettings.emulMode == ModeSmartPortFD) {
        // If it's a SmartPort disk, then run the SmartPort loop
        smartPortLoop(&sdTaskInterface, (uint8_t *)trackBufferDecoded, diskMetadataPointers);
    } else if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3) {
        // And finally, if it's a Disk II (or ///) disk, then run the Disk II loop
        // Just reuse the Sony/Twiggy TrackBufferGCR and TrackBufferDecoded as our live and staging buffers since they're otherwise unused
        disk2Loop(&sdTaskInterface, (uint8_t*)trackBufferDecoded, (uint8_t*)trackBufferGCR, diskMetadataPointers);
    }
#else
    if (configSettings.emulMode == ModeApple2Unified) {
        apple2Loop(&sdTaskInterface, disk2StagingBuffer, disk2LiveBuffer, spBlockBuffer,
#if ENABLE_SONY
                   nullptr,
#endif
                   diskMetadataPointers, false);
#if ENABLE_SONY
    } else if (configSettings.emulMode == ModeApple2gsUnified) {
        apple2Loop(&sdTaskInterface, disk2StagingBuffer, disk2LiveBuffer, spBlockBuffer, trackBufferGCR, diskMetadataPointers, ISS140_NOSONY != 1);
#endif
    } else if (configSettings.emulMode == ModeSmartPortHD || configSettings.emulMode == ModeSmartPortFD) {
        smartPortLoop(&sdTaskInterface, spBlockBuffer, diskMetadataPointers);
    } else if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3) {
        disk2Loop(&sdTaskInterface, disk2StagingBuffer, disk2LiveBuffer, diskMetadataPointers);
    }
#endif
    // Otherwise, just don't do anything
}