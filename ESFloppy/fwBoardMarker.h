#pragma once
#include <stddef.h>
#include <stdint.h>
#include "board.h"

// Board marker for firmware files. Every build carries exactly one marker string, chosen by
// board.h, so an update file for one board can be told from one for the other before
// anything is written to flash or staged:
//   BOARD_S3CAM     "ESFLOPPY-BOARD:S3CAM"
//   BOARD_ESFLOPPY  "ESFLOPPY-BOARD:ESFLOPPY"
// The update header ("ESFloppy" magic, version, size, CRC) is unchanged.
//
// An update is accepted only when its app image holds this build's marker (with its NUL) and
// no other "ESFLOPPY-BOARD:" string. The scan streams over the image in chunks of any size
// (KMP state carries across chunks, so a marker split between two chunks is found).
//
// The marker text appears only in fwBoardMarker.cpp. Don't write the prefix or a marker in any
// other string (log text, web UI): it would end up in the binary and make it reject itself.

#if defined(BOARD_S3CAM)
#define FW_BOARD_MARKER_TEXT_LEN 20   // strlen("ESFLOPPY-BOARD:S3CAM")
#else
#define FW_BOARD_MARKER_TEXT_LEN 23   // strlen("ESFLOPPY-BOARD:ESFLOPPY")
#endif
#define FW_BOARD_MARKER_PREFIX_LEN 15 // strlen("ESFLOPPY-BOARD:")
#define FW_BOARD_MARKER_MAX_PATTERN 32

#ifdef __cplusplus
extern "C" {
#endif
// The marker of this build (fwBoardMarker.cpp). Kept with __attribute__((used)).
extern const char g_esfFwBoardMarker[FW_BOARD_MARKER_TEXT_LEN + 1];
#ifdef __cplusplus
}
#endif

struct FwMarkerMatcher {
    const uint8_t* pat;
    uint32_t len;
    uint32_t state;
    uint32_t count;
    uint8_t fail[FW_BOARD_MARKER_MAX_PATTERN];
};

struct FwMarkerScan {
    FwMarkerMatcher own;     // this board's marker, NUL included
    FwMarkerMatcher prefix;  // "ESFLOPPY-BOARD:", taken from the marker itself (no second literal)
};

static inline void fwMarkerMatcherInit(FwMarkerMatcher* m, const uint8_t* pat, uint32_t len) {
    m->pat = pat;
    m->len = len;
    m->state = 0;
    m->count = 0;
    m->fail[0] = 0;
    uint32_t k = 0;
    for (uint32_t i = 1; i < len; i++) {
        while (k > 0 && pat[i] != pat[k]) k = m->fail[k - 1];
        if (pat[i] == pat[k]) k++;
        m->fail[i] = (uint8_t)k;
    }
}

static inline void fwMarkerMatcherFeed(FwMarkerMatcher* m, const uint8_t* data, size_t n) {
    const uint8_t* pat = m->pat;
    uint32_t len = m->len;
    uint32_t k = m->state;
    for (size_t i = 0; i < n; i++) {
        uint8_t c = data[i];
        while (k > 0 && c != pat[k]) k = m->fail[k - 1];
        if (c == pat[k]) k++;
        if (k == len) {
            m->count++;
            k = m->fail[k - 1];
        }
    }
    m->state = k;
}

static inline void fwMarkerScanInitFor(FwMarkerScan* s, const char* marker, uint32_t markerLen, uint32_t prefixLen) {
    // markerLen + 1: match the terminating NUL too, so "...:ESFLOPPY" is not a prefix of a longer name
    fwMarkerMatcherInit(&s->own, (const uint8_t*)marker, markerLen + 1);
    fwMarkerMatcherInit(&s->prefix, (const uint8_t*)marker, prefixLen);
}

static inline void fwMarkerScanInit(FwMarkerScan* s) {
    fwMarkerScanInitFor(s, g_esfFwBoardMarker, FW_BOARD_MARKER_TEXT_LEN, FW_BOARD_MARKER_PREFIX_LEN);
}

static inline void fwMarkerScanFeed(FwMarkerScan* s, const uint8_t* data, size_t n) {
    fwMarkerMatcherFeed(&s->own, data, n);
    fwMarkerMatcherFeed(&s->prefix, data, n);
}

// 0: this board's firmware. 1: no marker (older than 2.1.9, or not ESFloppy). 2: another board's.
static inline int fwMarkerScanResult(const FwMarkerScan* s) {
    if (s->own.count == 0) {
        return (s->prefix.count == 0) ? 1 : 2;
    }
    return (s->prefix.count == s->own.count) ? 0 : 2;
}

static inline const char* fwMarkerScanError(int result) {
    return (result == 2) ? "FW is for another board" : "FW has no board marker";
}
