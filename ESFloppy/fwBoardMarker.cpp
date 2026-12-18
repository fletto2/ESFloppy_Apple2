#include "fwBoardMarker.h"

// The one copy of this build's board marker (see fwBoardMarker.h). The update checks of the
// SD card updater and the web OTA upload read it, so the linker keeps it in the image.
#if defined(BOARD_S3CAM)
#define FW_BOARD_MARKER_INIT "ESFLOPPY-BOARD:S3CAM"
#else
#define FW_BOARD_MARKER_INIT "ESFLOPPY-BOARD:ESFLOPPY"
#endif
static_assert(sizeof(FW_BOARD_MARKER_INIT) == FW_BOARD_MARKER_TEXT_LEN + 1, "FW_BOARD_MARKER_TEXT_LEN is wrong");

extern "C" __attribute__((used)) const char g_esfFwBoardMarker[FW_BOARD_MARKER_TEXT_LEN + 1] = FW_BOARD_MARKER_INIT;
