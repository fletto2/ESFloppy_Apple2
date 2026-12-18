#include <Arduino.h>
#include "types.h"

// Header file for all of our routines relating to accessing/manipulating the config file on the SD card

// Creates a new empty config file on the SD card with the default header and comment lines
void createEmptyConfig();

// Opens the config file on the SD card and returns a struct containing the parsed config settings
// If the file doesn't exist or is invalid, then a new file is created and default empty settings are returned
void readConfigFile(DiskConfig* config);

// Writes the given DiskConfig struct to the config file on the SD card
void writeConfigFile(DiskConfig* config);

#if defined(BOARD_S3CAM)
// Validates and lowercases a board hostname (1 to 24 chars: a-z, 0-9, hyphen, no edge hyphen)
bool normalizeBoardName(const char* in, char* out, size_t outSize);
#endif