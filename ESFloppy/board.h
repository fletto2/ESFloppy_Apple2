// Board selection and pin/feature definitions for ESFloppy
#pragma once

#if !defined(BOARD_ESFLOPPY) && !defined(BOARD_S3CAM)
#define BOARD_ESFLOPPY 1
#endif

#ifndef ENABLE_MAC_LISA
#define ENABLE_MAC_LISA 1
#endif

#ifndef ENABLE_SONY
#define ENABLE_SONY 1
#endif

// IIgs 3.5" SENSE routing: 0=WRPROT (GPIO 6), 1=RDA (GPIO 4), 2=both (matching A9M0106)
#ifndef SONY_IIGS_SENSE_MODE
#define SONY_IIGS_SENSE_MODE 2
#endif

#ifndef IIGS_SONY_TACH_FLUTTER
#define IIGS_SONY_TACH_FLUTTER 0
#endif

#ifndef ENABLE_OLED_UI
#define ENABLE_OLED_UI 1
#endif

#define SP_SLOT_BASE 2
#define SP_MAX_UNITS 4
#define SONY_SLOT_BASE 6
#define SONY_MAX_DRIVES 2

#if ENABLE_MAC_LISA
#define MAX_DRIVE_SLOTS 4
#define SONY_MAX_SECTORS 22
#elif ENABLE_SONY
#define MAX_DRIVE_SLOTS 8
#define SONY_MAX_SECTORS 12
#else
#define MAX_DRIVE_SLOTS 6
#define SONY_MAX_SECTORS 12
#endif

#if defined(BOARD_ESFLOPPY)
#define HAS_OLED_BUTTONS 1
#define HAS_LISAFPGA_SENSE 1
#define HAS_WIFI 0
#define USE_SDMMC 0

// Pin definitions for both the standalone and LisaFPGA ESFloppies
#define LED 1 // The activity LED
#define OLED_SCL 2 // I2C clock for the OLED
#define RDA 4 // Read data
#define WRD 5 // Write data
#define SNS_PWM_WRPROT 6 // SNS on Twiggy, PWM on Sony, and WRPROT on Disk II and ///
#define SNS SNS_PWM_WRPROT
#define PWM SNS_PWM_WRPROT
#define WRPROT SNS_PWM_WRPROT
#define WRQ 7 // Write request
#define HDS_A2EMUL 8 // HDS on Sony/Twiggy, nothing on Disk II, and /A2EMUL on Disk ///
#define HDS HDS_A2EMUL
#define A2EMUL HDS_A2EMUL
#define PH3 9 // The four stepper motor phase signals; also used for register selection on Sony
#define PH2 10
#define PH1 11
#define PH0 12
#define SD_SCK 41 // The SD card SPI interface
#define SD_MOSI 40
#define SD_MISO 13
#define SD_CS 16
#define MT1_EN35_INT_EXT 17 // MT1 on Twiggy, /EN3.5 on Disk II, and INT/EXT on Disk ///
#define MT1 MT1_EN35_INT_EXT
#define EN35 MT1_EN35_INT_EXT
#define INT_EXT MT1_EN35_INT_EXT
#define MT0_ENABLE3 18 // MT0 on Twiggy and /ENABLE3 on Disk ///
#define MT0 MT0_ENABLE3
#define ENABLE3 MT0_ENABLE3
#define DR1_ENABLE1 21 // /DR1 on Sony and Twiggy, /ENABLE1 on Disk II and ///
#define DR1 DR1_ENABLE1
#define ENABLE1 DR1_ENABLE1
#define DR0_ENABLE2 33 // /DR0 on Twiggy, /ENABLE2 on Disk II and ///
#define DR0 DR0_ENABLE2
#define ENABLE2 DR0_ENABLE2
#define PREV 34 // The UI navigation buttons
#define SEL 35
#define NEXT 36
#define LISAFPGA_SENSE 37 // A sense pin we use to figure out if we're a standalone ESFloppy or a LisaFPGA ESFloppy; pulled low on LisaFPGA and high on standalone
#define OLED_SDA 46 // I2C data for the OLED

#elif defined(BOARD_S3CAM)
#define HAS_OLED_BUTTONS 0
#define HAS_LISAFPGA_SENSE 0
#ifndef HAS_WIFI
#define HAS_WIFI 1
#endif
#define USE_SDMMC 1

// Pin definitions for generic ESP32-S3 WROOM CAM board (no OLED, no buttons, SDMMC 1-bit)
#define LED 1 // Activity LED. Change this if the board's LED is on another pin
#define RDA 4 // Read data
#define WRD 5 // Write data
#define SNS_PWM_WRPROT 6 // PWM on Sony, WRPROT on Disk II and ///
#define SNS SNS_PWM_WRPROT
#define PWM SNS_PWM_WRPROT
#define WRPROT SNS_PWM_WRPROT
#define WRQ 7 // Write request
#define HDS_A2EMUL 8 // HDS on Sony, nothing on Disk II, /A2EMUL on Disk ///
#define HDS HDS_A2EMUL
#define A2EMUL HDS_A2EMUL
#define PH3 9 // Stepper motor phase signals; register selection on Sony
#define PH2 10
#define PH1 11
#define PH0 12
#define MT1_EN35_INT_EXT 17 // /EN3.5 on Disk II, INT/EXT on Disk ///
#define MT1 MT1_EN35_INT_EXT
#define EN35 MT1_EN35_INT_EXT
#define INT_EXT MT1_EN35_INT_EXT
#define MT0_ENABLE3 18 // /ENABLE3 on Disk ///
#define MT0 MT0_ENABLE3
#define ENABLE3 MT0_ENABLE3
#define DR1_ENABLE1 13 // Moved from GPIO 21 (Side 2) to free Side 1 GPIO 13
#define DR1 DR1_ENABLE1
#define ENABLE1 DR1_ENABLE1
#define DR0_ENABLE2 14 // Moved from GPIO 33 (octal PSRAM pin) to free GPIO 14
#define DR0 DR0_ENABLE2
#define ENABLE2 DR0_ENABLE2

// SDMMC 1-bit slot pins on ESP32-S3 CAM
#define SDMMC_CLK 39
#define SDMMC_CMD 38
#define SDMMC_D0 40
#define RGB_LED_PIN 48 // Onboard addressable WS2812 RGB LED (GPIO 38 is SDMMC_CMD)
#if !ENABLE_MAC_LISA && ENABLE_OLED_UI
#define MENU_BTN_PIN 21 // Side 2 pin 4 active-low menu/swap button
#define BOOT_BTN_PIN 0  // Onboard BOOT button runtime short-press fallback
#endif

#endif
