#pragma once
#include <stdint.h>

// (2.1.15): a SmartPort unit serves its image as raw 512-byte ProDOS blocks, in file
// order. A 140K (143,360 byte) `.dsk` or `.do` is a Disk II image in DOS 3.3 sector order, so
// served as blocks its ProDOS volume comes out scrambled and GS/OS asks to format it (seen on
// the IIgs with 2.1.12). Such an image is refused on every SmartPort unit, as a DOS-order 2MG
// already is (diskLib.cpp, imageFormat 0). A 140K `.po` is block order and stays allowed.
// A ProDOS-order image with a `.dsk` name must be renamed to `.po` to go on SmartPort.
//
// openImage() calls this for every raw SmartPort open, so it covers the Web UI mount (menu up
// or not), the boot menu commit, Boot Menu Off and Mode 4. The menu's own file list
// (classifyEntry) and the Web UI's menu-time check never offer `.dsk` or `.do` on SmartPort.
//
// Pure function, checked on the host by tests/test_sp_image_order.cpp.

#define SP_DOS_ORDER_140K_SIZE 143360U

static inline bool spImageNameEndsWith(const char* name, const char* ext) {
    if (!name || !ext) return false;
    uint32_t ln = 0;
    uint32_t le = 0;
    while (name[ln]) ln++;
    while (ext[le]) le++;
    if (le == 0 || ln < le) return false;
    const char* s = name + (ln - le);
    for (uint32_t i = 0; i < le; i++) {
        char a = s[i];
        char b = ext[i];
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
        if (a != b) return false;
    }
    return true;
}

// True if a raw (headerless) image of this name and size is a DOS-order 140K Disk II image,
// which a SmartPort unit must not serve
static inline bool spRawImageIsDosOrder(const char* name, uint32_t fileSize) {
    if (fileSize != SP_DOS_ORDER_140K_SIZE) return false;
    return spImageNameEndsWith(name, ".dsk") || spImageNameEndsWith(name, ".do");
}
