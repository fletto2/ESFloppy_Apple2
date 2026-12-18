#pragma once

#include "board.h"

#if HAS_WIFI

#include <Arduino.h>
#include "types.h"

void webServerStart(SdTaskParams* params);
void webServerPoll(bool drivesIdle);
void webServerCloseUpload();
bool webServerSdLost();           // SD task: the card was pulled and is not mounted again yet
bool webServerRemoveFile(const char* path);                 // SD task: power-cut safe remove
bool webServerMoveFile(const char* src, const char* dest);  // SD task: the same for a rename, replaces dest
void webServerRecoverUpload();   // SD task, at start: undo or finish a cut-off upload replace
bool webServerFileIsDownloading(const char* path); // SD task: a web download reads this file
bool webServerIsStaConnected();
bool webServerIsRunning();
bool webServerWifiConfigured();  // /esfloppy_wifi.txt names an SSID, so the board joins a network
bool webServerHasStaIp();        // joined, with an IP address
void webServerGetIpString(char* out, size_t cap);
void webLog(const char* fmt, ...);
void webLogRaw(const char* msg);
void webNoteDriveAccess(uint32_t drive);

#endif // HAS_WIFI
