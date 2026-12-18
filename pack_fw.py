"""Make an ESFloppy SD card update file from a built app image.

Does the same job as the author's package_fw.py, but takes the input and
output paths as arguments and never deletes or overwrites a file. The file is
a 24 byte FirmwareUpdateHeader (see ESFloppy/fwVersion.h) followed by the app:

  8 bytes  "ESFloppy"
  8 bytes  version string, NUL padded (max 7 chars + NUL, from fwVersion.h)
  4 bytes  app size, uint32 little endian
  4 bytes  CRC32 of the app (zlib.crc32, same as esp_rom_crc32_le seed 0)

Usage: python pack_fw.py <app.bin> <out file> [version]
The version defaults to FIRMWARE_VERSION read from ESFloppy/fwVersion.h.
Name the output esfloppy_s3cam_fw.bin for the S3 CAM build (the board reads
that name first, then esfloppy_fw.bin) and esfloppy_fw.bin for the stock board.

Since 2.0.10 each build holds a board marker string, ESFLOPPY-BOARD:<name>,
and the firmware only installs an update that carries its own board's marker.
This script prints the marker it finds, as a check that the right build was
packed.
"""

import os
import re
import struct
import sys
import zlib


def read_version():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "ESFloppy", "fwVersion.h")) as f:
        m = re.search(r'#define\s+FIRMWARE_VERSION\s+"([^"]*)"', f.read())
    if not m:
        sys.exit("FIRMWARE_VERSION not found in ESFloppy/fwVersion.h")
    return m.group(1)


def main():
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    app_path, out_path = sys.argv[1], sys.argv[2]
    version = sys.argv[3] if len(sys.argv) == 4 else read_version()
    if len(version) > 7:
        sys.exit("Version string longer than 7 bytes: " + version)
    if os.path.exists(out_path):
        sys.exit("Output exists, not overwriting: " + out_path)
    with open(app_path, "rb") as f:
        app = f.read()
    if not app or app[0] != 0xE9:
        sys.exit("Not an ESP32 app image (first byte is not 0xE9): " + app_path)
    marker = re.search(rb"ESFLOPPY-BOARD:([A-Z0-9]+)\0", app)
    if marker:
        print("Board marker: " + marker.group(1).decode("ascii"))
    else:
        print("Warning: no board marker, firmware 2.0.10 and later will "
              "refuse this file")
    header = struct.pack("<8s8sII", b"ESFloppy", version.encode("ascii"),
                         len(app), zlib.crc32(app) & 0xFFFFFFFF)
    with open(out_path, "wb") as f:
        f.write(header + app)
    print("Wrote %s: version %s, app %d bytes, CRC 0x%08X"
          % (out_path, version, len(app), zlib.crc32(app) & 0xFFFFFFFF))


if __name__ == "__main__":
    main()
