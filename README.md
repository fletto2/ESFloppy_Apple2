# ESFloppy Apple II boot menu for the ESP32-S3 CAM board

This is a fork of ESFloppy by Alex Anderson-McLeod ([alexthecat123](https://github.com/alexthecat123)). Alex wrote the ESFloppy firmware. This fork runs on a generic ESP32-S3 N16R8 CAM development board and adds a boot menu for the Apple IIc and IIgs.

It is an Apple II and Apple IIgs build. The Mac and Lisa modes and the OLED screen are turned off in it. For the Mac and Lisa, use [ESFloppy_S3CAM](https://github.com/fletto2/ESFloppy_S3CAM).

## What this fork adds

- A boot menu on the Apple II screen. The computer boots into it, and you pick the disk images there.
- Apple IIc Unified mode: two 5.25" drives and four SmartPort units at once.
- Apple IIgs Unified mode: two 5.25" drives, two 3.5" drives and four SmartPort units at once.
- A web interface over WiFi: mount, eject and write protect images, manage the files on the SD card, change the settings, update the firmware.
- Uploads, renames, deletes and settings saves are written so that a power cut does not damage the SD card.

## Boot menu

Pick Apple IIc Unified or Apple IIgs Unified as the emulation mode on the web page. The IIc can start the menu from the 5.25" drive or from SmartPort, the IIgs starts it from slot 6.

| Key | Action |
|---|---|
| Digits | Pick the slot row |
| Up, Down, or I, K, M | Move in the files |
| Left, Right, or J, L | Page back, next |
| Return | Mount the file in the slot, or open the folder |
| Esc | Up one folder |
| E | Eject the disk in the slot |
| B | Save the mounts and boot the slot |
| W | Write protect on or off |
| T | Auto-boot countdown: off, 3, 5 or 10 seconds |
| H | Help |

The boot menu can be turned off on the web page. The board then starts with the mounted disks. A II or II Plus without lower case needs the "Uppercase only" setting.

## SmartPort units

In both Unified modes all 4 SmartPort units are always on the chain. The image sets the unit type: an empty unit, or an image with 1.44 MB of data or less, is removable. A larger image is a fixed hard drive.

In Apple IIgs Unified mode the slot 5 chain holds the two 3.5" drives first, then the SmartPort units. The IIgs boots slot 5 from the first 3.5" drive only. To boot a SmartPort hard disk image on a IIgs, use SmartPort HD mode, or put a bootable 800K image in the first 3.5" drive.

## Hardware

- Board: ESP32-S3 N16R8 CAM development board (16 MB flash, 8 MB PSRAM).
- Solder it to a DB-19 cable, or to a 20-pin IDC ribbon that plugs into Alex's DB-19 Adapter. The [wiring diagram](https://fletto2.github.io/ESFloppy_S3CAM/db19_wiring.html) has both harnesses (`db19_wiring.html` in this repo).
- Unplug the camera ribbon first and leave it out. The drive signals use the camera pins.

BEWARE: never plug in USB while the DB-19 +5V is connected. USB power and the host's +5V are wired straight together. For bench work on USB, unplug the whole harness from the host.

Alex's PCB files, his stock firmware and the full ESFloppy manual are in [his repo](https://github.com/alexthecat123/ESFloppy).

## WiFi

Make a file named `esfloppy_wifi.txt` in the root of the SD card. Put the SSID on the first line and the password on the second. The board prints `WiFi connected: <address>` on the USB serial port at 115200 baud. Open that address in a browser, or find it in your router.

The web interface has no password. Use it on a network you trust.

## Building

You need `arduino-cli`, the "esp32 by Espressif Systems" board package 3.3.11, "SdFat by Bill Greiman" 2.3.0 and "U8g2 by oliver" 2.36.19. From the top of the repo:

```
arduino-cli compile -b esp32:esp32:esp32s3:EventsCore=0,PSRAM=opi --build-property "compiler.cpp.extra_flags=-DBOARD_S3CAM=1 -DUSE_BLOCK_DEVICE_INTERFACE=1 -DENABLE_MAC_LISA=0 -DENABLE_OLED_UI=0" --build-property "compiler.c.extra_flags=-DBOARD_S3CAM=1 -DUSE_BLOCK_DEVICE_INTERFACE=1 -DENABLE_MAC_LISA=0 -DENABLE_OLED_UI=0" --output-dir out ESFloppy
python3 pack_fw.py out/ESFloppy.ino.bin esfloppy_s3cam_fw.bin
```

- The web page is `ESFloppy/webui/index.html`. After a change run `ESFloppy/webui/build_webui.py`.
- The boot menu is in `ESFloppy/menu6502/`. After a change run `build_menu.py` there. It needs the ACME assembler.

For the first flash, plug the USB-C port marked TTL into the PC and upload with `arduino-cli upload` and the same board settings. After that, update from the web page with `build/esfloppy_s3cam_fw.bin`, or copy that file to the root of the SD card. Never put it on the SD card of a stock ESFloppy board.

## Credits

- ESFloppy: Alex Anderson-McLeod ([alexthecat123](https://github.com/alexthecat123/ESFloppy)).
- The web fonts in `ESFloppy/WebFonts.h` are the files that ship with [system.css](https://github.com/sakofchit/system.css) by Sakun Acharige: ChiKareGo2 and FindersKeepers by Giles Booth, and Monaco by Jamie Place.

## Licensing

- The firmware is under the GNU General Public License version 2, the same as Alex's ESFloppy. See `LICENSE`.
- ChiKareGo2 and FindersKeepers: Creative Commons Attribution.
- Monaco: [Creative Commons Attribution-ShareAlike 3.0](https://creativecommons.org/licenses/by-sa/3.0/).
