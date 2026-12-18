#include <Arduino.h>
#include <SdFat.h>
#include "configFileSD.h"
#include "types.h"

// This source file contains all of the necessary code for reading and writing the config file on the SD card

// This file contains the disk image assignments for DCD and SmartPort modes, and may contain default floppy images for other modes in the future
// The file is a simple text file called ESFloppy.cfg in the following format:
/*
ESFloppy Config                                      - Must be on the first line of the file, otherwise the file is ignored
// This is a comment                                 - Any line starting with // is ignored as a comment
dcd1=path/to/disk/to/load/into/dcd/drive/1.image
dcd2=...
dcd3=...
dcd4=...
sp1=path/to/disk/to/load/into/smartport/drive/1.image
sp2=...
sp3=...
sp4=...
*/
// Any of the disk assignment lines can be omitted, in which case the corresponding drive will just be empty
// And these lines can be in any order (except for the first line which must be at the top)

extern ConfigSettings configSettings; // The struct that holds all of the system settings that are saved to NVS and loaded on boot

#if defined(BOARD_S3CAM)
static void validateSony35Path(DiskConfig* config, uint32_t idx) {
    if (!config || idx >= 2) return;
    config->sony35PathStatus[idx] = 0;
    char* p = config->sony35ImagePaths[idx];
    if (p[0] == '\0') {
        config->sony35PathStatus[idx] = 1;
        return;
    }
    if (p[0] != '/') {
        char normalizedPath[1024];
        snprintf(normalizedPath, sizeof(normalizedPath), "/%s", p);
        strcpy(p, normalizedPath);
    }
    size_t len = strlen(p);
    if (len > 1 && p[len - 1] == '/') {
        p[len - 1] = '\0';
    }
    FatFile rootDir;
    rootDir.open("/");
    File32 testFile;
    if (!testFile.open(&rootDir, p, O_RDONLY) || testFile.isDirectory()) {
        config->sony35PathStatus[idx] = 2;
    } else {
        uint32_t other = 1 - idx;
        if (strcasecmp(p, config->sony35ImagePaths[other]) == 0) {
            config->sony35PathStatus[idx] = 3;
        }
        testFile.close();
    }
    rootDir.close();
}

bool normalizeBoardName(const char* in, char* out, size_t outSize) {
    if (!in || !out || outSize < 2) return false;
    size_t len = strlen(in);
    if (len == 0 || len > 24 || len >= outSize) return false;
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c + ('a' - 'A'));
        bool isAlnum = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
        if (!isAlnum && c != '-') {
            out[0] = '\0';
            return false;
        }
        if ((i == 0 || i == len - 1) && c == '-') {
            out[0] = '\0';
            return false;
        }
        out[i] = (char)c;
    }
    out[len] = '\0';
    return true;
}
#endif

// Creates a new empty config file on the SD card with the default header and comment lines
void createEmptyConfig() {
    // First open the new file
    FatFile rootDir;
    rootDir.open("/");
    File32 configFile;
    configFile.open(&rootDir, "ESFloppy.cfg", O_CREAT | O_TRUNC | O_RDWR);
    // Write the header line to it so that we know it's a valid file in the future
    configFile.println("ESFloppy Config");
    // Also put some comment lines telling the user how to use the file
    configFile.println("// This is the config file for ESFloppy. You'll probably never edit it manually, but here's how it works.");
    configFile.println("// The first line must be \"ESFloppy Config\" or the file will be thrown away and a new one will be written.");
    configFile.println("// Lines starting with \"//\" are comments and are ignored.");
    configFile.println("// All the other lines in the file are disk image assignments for several different types of drives that ESFloppy can emulate.");
    configFile.println("// This allows ESFloppy to remember which disk images to load into the drives when it starts up.");
    configFile.println("// The supported drive types are DCD (Hard Disk 20), SmartPort HD, SmartPort FD, Disk ][, and Disk ///.");
    configFile.println("// DCD drives are specified by \"dcd\", SmartPort hard drives are \"sphd\", SmartPort floppy drives are \"spfd\", Disk ][ drives are \"dtwo\", and Disk /// drives are \"dthree\".");
    configFile.println("// To insert an image into a drive, add a line in the format \"dcdN=path/to/disk/image\" or \"dtwoN=path/to/disk/image\", where N is the drive number.");
    configFile.println("// Any of the disk assignment lines can be omitted, in which case the corresponding drive will just be empty.");
    configFile.println("// And these lines can be in any order after the header.");
    configFile.println("// An example config line that loads the file \"meow/myDisk.image\" into SmartPort FD drive 1 would be:");
    configFile.println("// spfd1=meow/myDisk.image");
    configFile.close(); // And then close it
}

// If ESFloppy.cfg is missing but ESFloppy.bak is there (power lost
// between the two renames of a save by firmware before 2.1.16), put the backup back.
static void restoreConfigFromBackup(FatFile* rootDir) {
    if (!rootDir || rootDir->exists("ESFloppy.cfg")) return;
    File32 bakFile;
    if (bakFile.open(rootDir, "ESFloppy.bak", O_RDONLY)) {
        bakFile.rename(rootDir, "ESFloppy.cfg");
        bakFile.close();
    }
}

// A save writes the whole new config to ESFLOPPY.NEW first, and only then over
// ESFloppy.cfg. Both files are written in place: no rename and no remove. SdFat needs several
// directory writes for those, and a power cut between two of them left two names on one cluster
// chain (a later save then freed clusters still in use, and other files were written over each
// other) or a long name entry with no file, behind which SdFat finds no more files.
// The name is plain 8.3, so making the file is one directory entry.
// Its first line says whether the content is complete. That line is written last, in one sector.
static const char kCfgNewPath[] = "ESFLOPPY.NEW";
static const char kCfgHeader[] = "ESFloppy Config";     // complete: copy it to ESFloppy.cfg
static const char kCfgHeaderDraft[] = "ESFloppy Draft "; // not complete, or copied already (same length)
static const char kCfgEndLine[] = "// End of new config";  // what follows is left from a longer save

static bool markConfigNew(File32* newFile, const char* header) {
    return newFile->seekSet(0) && newFile->write(header, sizeof(kCfgHeader) - 1) == sizeof(kCfgHeader) - 1 && newFile->sync();
}

// Copies a complete ESFLOPPY.NEW to ESFloppy.cfg: the last step of a save, and again at the next
// read or save when the power went off during it.
static void finishConfigSave(FatFile* rootDir) {
    File32 newFile;
    if (!newFile.open(rootDir, kCfgNewPath, O_RDWR)) return;
    char line[1030];
    uint32_t length = 0;
    bool complete = newFile.fgets(line, sizeof(line)) > 0 && strncmp(line, kCfgHeader, sizeof(kCfgHeader) - 1) == 0;
    while (complete) {
        length = newFile.curPosition();
        if (newFile.fgets(line, sizeof(line)) <= 0) {
            complete = false; // no end line
        } else if (strncmp(line, kCfgEndLine, sizeof(kCfgEndLine) - 1) == 0) {
            break;
        }
    }
    File32 configFile;
    if (complete && newFile.seekSet(0) && configFile.open(rootDir, "ESFloppy.cfg", O_RDWR | O_CREAT)) {
        bool ok = true;
        for (uint32_t done = 0; ok && done < length;) {
            uint32_t n = length - done;
            if (n > 512) n = 512;
            ok = newFile.read(line, n) == (int)n && configFile.write(line, n) == n;
            done += n;
        }
        if (ok && configFile.fileSize() > length) ok = configFile.truncate(length);
        ok = ok && configFile.sync();
        configFile.close();
        // After an error it stays marked complete, and the next read or save tries again
        if (ok) markConfigNew(&newFile, kCfgHeaderDraft);
    }
    newFile.close();
}

// Validates that the specified image path is a valid disk image file and returns a status code for pathStatus accordingly
// 0 means all is well, 1 means the path isn't set, 2 means it's set but the file doesn't exist, 3 means the file exists but is a duplicate of another image already loaded, and 4 means the file exists but is not contiguous
// The 4 code (not contiguous) is no longer used since we now support fragmented files
void validateImagePath(char imagePaths[4][1024], uint32_t pathStatuses[4], uint32_t pathToValidate) {
    // Start by assuming that the path is actually valid and set the status to 0
    pathStatuses[pathToValidate] = 0;
    // If the path is empty, then mark it as not set
    if (imagePaths[pathToValidate][0] == '\0') {
        pathStatuses[pathToValidate] = 1;
    } else {
        // If the path isn't empty, then check to see if the file actually exists on the SD card
        FatFile rootDir;
        rootDir.open("/");
        File32 testFile;
        // Begin by normalizing the path to make sure that it always has one leading slash and no trailing slash
        if (imagePaths[pathToValidate][0] != '/') {
            // If the first character isn't a slash, then add one to the front of the path
            char normalizedPath[1024];
            snprintf(normalizedPath, sizeof(normalizedPath), "/%s", imagePaths[pathToValidate]);
            strcpy(imagePaths[pathToValidate], normalizedPath);
        }
        // Then remove any trailing slash from the path
        if (imagePaths[pathToValidate][strlen(imagePaths[pathToValidate]) - 1] == '/') {
            imagePaths[pathToValidate][strlen(imagePaths[pathToValidate]) - 1] = '\0';
        }
        // Now check to see if the file exists and is not a directory
        if (!testFile.open(&rootDir, imagePaths[pathToValidate], O_RDONLY) || testFile.isDirectory()) {
            // If we can't open the file or it's a directory, then mark it as not found
            pathStatuses[pathToValidate] = 2;
        } else {
            // And finally, check to see if it's a duplicate of another image already loaded; if so mark it as such
            // We can do this by simply comparing the path to the paths of the other drive slots
            // This works a bit differently between the Disk /// modes and all of the other modes; start with Disk ///
            if (configSettings.emulMode == ModeIntDisk3) {
                // There's no need to check for duplicates in internal Disk /// mode since there's only one drive
            } else if (configSettings.emulMode == ModeExtDisk3) {
                // But in external Disk /// mode, we only check the other external drives for duplicates, NOT the internal drive at index 0
                for (uint32_t i = 1; i < 4; i++) {
                    if (strcasecmp(imagePaths[pathToValidate], imagePaths[i]) == 0 && i != pathToValidate) {
                        pathStatuses[pathToValidate] = 3;
                        break;
                    }
                }
            } else {
                // For all other modes, just check all four slots for duplicates
                for (uint32_t i = 0; i < 4; i++) {
                    if (strcasecmp(imagePaths[pathToValidate], imagePaths[i]) == 0 && i != pathToValidate) {
                        pathStatuses[pathToValidate] = 3;
                        break;
                    }
                }
            }
            testFile.close(); // We're finally done with testFile, so close it now
        }
    }
}

// Opens the config file on the SD card and returns a struct containing the parsed config settings
// If the file doesn't exist or is invalid, then a new file is created and default empty settings are returned
void readConfigFile(DiskConfig* config) {
    // First, initialize all of the config paths to empty strings and the statuses to 1 (path not set)
    for (uint32_t i = 0; i < 4; i++) {
        config->dcdImagePaths[i][0] = '\0';
        config->spHdImagePaths[i][0] = '\0';
        config->spFdImagePaths[i][0] = '\0';
        config->disk2ImagePaths[i][0] = '\0';
        config->disk3ImagePaths[i][0] = '\0';
        config->dcdPathStatus[i] = 1;
        config->spHdPathStatus[i] = 1;
        config->spFdPathStatus[i] = 1;
        config->disk2PathStatus[i] = 1;
        config->disk3PathStatus[i] = 1;
#if defined(BOARD_S3CAM)
        config->dcdWp[i] = false;
        config->spHdWp[i] = false;
        config->spFdWp[i] = false;
        config->disk2Wp[i] = false;
        config->disk3Wp[i] = false;
#endif
    }
#if defined(BOARD_S3CAM)
    config->sonyImagePath[0] = '\0';
    config->sonyPathStatus = 1;
    config->sonyWp = false;
    for (uint32_t i = 0; i < 2; i++) {
        config->sony35ImagePaths[i][0] = '\0';
        config->sony35PathStatus[i] = 1;
        config->sony35Wp[i] = false;
    }
    config->autoBootTimeoutSec = 5;
    config->pin9IsD2 = true;
    config->bootMenu = true;
    config->menuUpper = false;
    strlcpy(config->boardName, "esfloppy", sizeof(config->boardName));
#endif
    // Now try to open the config file on the SD card; start by seeing if we can even open the root directory
    FatFile rootDir;
    if (!rootDir.open("/")) {
        // If we can't open the root directory, then just return the default empty config
        return;
    }
    restoreConfigFromBackup(&rootDir);
    finishConfigSave(&rootDir);
    // If that succeeds, then try to open the config file itself
    File32 configFile;
    if (!configFile.open(&rootDir, "ESFloppy.cfg", O_RDONLY)) {
        // If we can't open it, then create a new config file
        createEmptyConfig();
        rootDir.close();
        return;
    } else {
        // If we opened it successfully, then read the first line and make sure that it's the header line
        char headerLine[256];
        if (configFile.fgets(headerLine, sizeof(headerLine)) <= 0) {
            // If there wasn't a first line to read at all, then create a new config file and return the default empty config
            configFile.close();
            createEmptyConfig();
            rootDir.close();
            return;
        }
        // The fgets function includes the newline character in the string, so strip that off if it's there
        uint32_t lineLength = strlen(headerLine);
        if (lineLength > 0 && headerLine[lineLength - 1] == '\n') {
            headerLine[--lineLength] = '\0';
        }
        if (lineLength > 0 && headerLine[lineLength - 1] == '\r') {
            headerLine[--lineLength] = '\0';
        }
        if (strcmp(headerLine, "ESFloppy Config") != 0) {
            // If not, then create a new default config file again and return the empty config
            configFile.close();
            createEmptyConfig();
            rootDir.close();
            return;
        } else {
            // If everything looks good though, then read the rest of the lines in the file and parse them into the config struct
            while (true) {
                char lineBuffer[1030];
                if (configFile.fgets(lineBuffer, sizeof(lineBuffer)) <= 0) {
                    break; // If we can't read any more lines, then we're done
                }
                // Strip the newline off again
                lineLength = strlen(lineBuffer);
                if (lineLength > 0 && lineBuffer[lineLength - 1] == '\n') {
                    lineBuffer[lineLength - 1] = '\0';
                    lineLength--;
                }
#if defined(BOARD_S3CAM)
                if (lineLength > 0 && lineBuffer[lineLength - 1] == '\r') {
                    lineBuffer[lineLength - 1] = '\0';
                }
#endif
                // If the line starts with "//", then it's a comment and we can ignore it
                if (strncmp(lineBuffer, "//", 2) == 0) {
                    continue;
                }
                // Otherwise, we need to parse the line and see if it's a valid disk assignment
                // Remember that the line should be in the format "dcdN=path/to/disk/image" or "spfdN=path/to/disk/image" and so on
                if (strncmp(lineBuffer, "dcd", 3) == 0 && lineBuffer[3] >= '1' && lineBuffer[3] <= '4' && lineBuffer[4] == '=') {
                    // If it's a DCD assignment, then copy the path into the appropriate slot in the config struct
                    strncpy(config->dcdImagePaths[lineBuffer[3] - '1'], lineBuffer + 5, sizeof(config->dcdImagePaths[0]) - 1);
                    // Add a null terminator at the end just in case the path was too long and got truncated
                    config->dcdImagePaths[lineBuffer[3] - '1'][sizeof(config->dcdImagePaths[0]) - 1] = '\0';
                    // Now do a few checks to see if the path is actually valid; this will set the path status accordingly
                    // Only do the checks if the line type matches the current emulation mode; no need to waste time checking unnecessary paths
                    if (configSettings.emulMode == ModeDCD) {
                        validateImagePath(config->dcdImagePaths, config->dcdPathStatus, lineBuffer[3] - '1');
                    }
                } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && lineBuffer[5] == '=') {
                    // And do the same for SmartPort hard drives too
                    strncpy(config->spHdImagePaths[lineBuffer[4] - '1'], lineBuffer + 6, sizeof(config->spHdImagePaths[0]) - 1);
                    config->spHdImagePaths[lineBuffer[4] - '1'][sizeof(config->spHdImagePaths[0]) - 1] = '\0';
                    if (configSettings.emulMode == ModeSmartPortHD || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
                        validateImagePath(config->spHdImagePaths, config->spHdPathStatus, lineBuffer[4] - '1');
                    }
                } else if (strncmp(lineBuffer, "spfd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && lineBuffer[5] == '=') {
                    // Now SmartPort floppy drives
                    strncpy(config->spFdImagePaths[lineBuffer[4] - '1'], lineBuffer + 6, sizeof(config->spFdImagePaths[0]) - 1);
                    config->spFdImagePaths[lineBuffer[4] - '1'][sizeof(config->spFdImagePaths[0]) - 1] = '\0';
                    if (configSettings.emulMode == ModeSmartPortFD) {
                        validateImagePath(config->spFdImagePaths, config->spFdPathStatus, lineBuffer[4] - '1');
                    }
                } else if (strncmp(lineBuffer, "dtwo", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '2' && lineBuffer[5] == '=') {
                    // Disk ][ drives
                    strncpy(config->disk2ImagePaths[lineBuffer[4] - '1'], lineBuffer + 6, sizeof(config->disk2ImagePaths[0]) - 1);
                    config->disk2ImagePaths[lineBuffer[4] - '1'][sizeof(config->disk2ImagePaths[0]) - 1] = '\0';
                    if (configSettings.emulMode == ModeSingleDiskII || configSettings.emulMode == ModeDualDiskII || configSettings.emulMode == ModeApple2Unified || configSettings.emulMode == ModeApple2gsUnified) {
                        validateImagePath(config->disk2ImagePaths, config->disk2PathStatus, lineBuffer[4] - '1');
                    }
                } else if (strncmp(lineBuffer, "dthree", 6) == 0 && lineBuffer[6] >= '1' && lineBuffer[6] <= '4' && lineBuffer[7] == '=') {
                    // And finally Disk /// drives
                    strncpy(config->disk3ImagePaths[lineBuffer[6] - '1'], lineBuffer + 8, sizeof(config->disk3ImagePaths[0]) - 1);
                    config->disk3ImagePaths[lineBuffer[6] - '1'][sizeof(config->disk3ImagePaths[0]) - 1] = '\0';
                    if (configSettings.emulMode == ModeIntDisk3 || configSettings.emulMode == ModeExtDisk3) {
                        validateImagePath(config->disk3ImagePaths, config->disk3PathStatus, lineBuffer[6] - '1');
                    }
#if defined(BOARD_S3CAM)
                } else if (strncmp(lineBuffer, "sony", 4) == 0 && (lineBuffer[4] == '1' || lineBuffer[4] == '2') && lineBuffer[5] == '=') {
                    int idx = lineBuffer[4] - '1';
                    strncpy(config->sony35ImagePaths[idx], lineBuffer + 6, sizeof(config->sony35ImagePaths[0]) - 1);
                    config->sony35ImagePaths[idx][sizeof(config->sony35ImagePaths[0]) - 1] = '\0';
                    if (configSettings.emulMode == ModeApple2gsUnified) {
                        validateSony35Path(config, idx);
                    }
                } else if (strncmp(lineBuffer, "sony=", 5) == 0) {
                    strncpy(config->sonyImagePath, lineBuffer + 5, sizeof(config->sonyImagePath) - 1);
                    config->sonyImagePath[sizeof(config->sonyImagePath) - 1] = '\0';
                    if (configSettings.emulMode == ModeSonyLisa || configSettings.emulMode == ModeSonyMac) {
                        if (config->sonyImagePath[0] == '\0') {
                            config->sonyPathStatus = 1;
                        } else {
                            File32 testFile;
                            if (!testFile.open(&rootDir, config->sonyImagePath, O_RDONLY) || testFile.isDirectory()) {
                                config->sonyPathStatus = 2;
                            } else {
                                config->sonyPathStatus = 0;
                                testFile.close();
                            }
                        }
                    }
                } else if (strncmp(lineBuffer, "sony", 4) == 0 && (lineBuffer[4] == '1' || lineBuffer[4] == '2') && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
                    config->sony35Wp[lineBuffer[4] - '1'] = (atoi(lineBuffer + 8) != 0);
                } else if (strncmp(lineBuffer, "dcd", 3) == 0 && lineBuffer[3] >= '1' && lineBuffer[3] <= '4' && strncmp(lineBuffer + 4, "wp=", 3) == 0) {
                    config->dcdWp[lineBuffer[3] - '1'] = (atoi(lineBuffer + 7) != 0);
                } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
                    config->spHdWp[lineBuffer[4] - '1'] = (atoi(lineBuffer + 8) != 0);
                } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "rem=", 4) == 0) {
                    // The REM setting is gone (the image size sets the unit type). Lines
                    // from 2.1.8 and 2.1.9 configs are read and ignored, and dropped at the next save.
                } else if (strncmp(lineBuffer, "spfd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
                    config->spFdWp[lineBuffer[4] - '1'] = (atoi(lineBuffer + 8) != 0);
                } else if (strncmp(lineBuffer, "dtwo", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '2' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
                    config->disk2Wp[lineBuffer[4] - '1'] = (atoi(lineBuffer + 8) != 0);
                } else if (strncmp(lineBuffer, "dthree", 6) == 0 && lineBuffer[6] >= '1' && lineBuffer[6] <= '4' && strncmp(lineBuffer + 7, "wp=", 3) == 0) {
                    config->disk3Wp[lineBuffer[6] - '1'] = (atoi(lineBuffer + 10) != 0);
                } else if (strncmp(lineBuffer, "sonywp=", 7) == 0) {
                    config->sonyWp = (atoi(lineBuffer + 7) != 0);
                } else if (strncmp(lineBuffer, "autoboot=", 9) == 0) {
                    // The Web UI, the server and the 6502 menu take
                    // only 0, 3, 5 or 10. Snap a hand-edited value to the
                    // nearest of those (the lower one on a tie).
                    static const uint8_t kAutoBootChoices[4] = {0, 3, 5, 10};
                    int val = atoi(lineBuffer + 9);
                    if (val < 0) val = 0;
                    if (val > 1000) val = 1000;
                    uint8_t best = kAutoBootChoices[0];
                    int bestDist = abs(val - (int)best);
                    for (uint32_t c = 1; c < 4; c++) {
                        int d = abs(val - (int)kAutoBootChoices[c]);
                        if (d < bestDist) {
                            bestDist = d;
                            best = kAutoBootChoices[c];
                        }
                    }
                    config->autoBootTimeoutSec = best;
                } else if (strncmp(lineBuffer, "pin9d2=", 7) == 0) {
                    // 0 means DB-19 pin 9 is not the drive 2
                    // enable in modes 10 and 11 (on the IIc it is /EXTINT).
                    config->pin9IsD2 = (atoi(lineBuffer + 7) != 0);
                } else if (strncmp(lineBuffer, "menu=", 5) == 0) {
                    // 0 skips the boot menu in modes 10 and 11.
                    config->bootMenu = (atoi(lineBuffer + 5) != 0);
                } else if (strncmp(lineBuffer, "menuupper=", 10) == 0) {
                    // 1 shows the boot menu in capitals only.
                    config->menuUpper = (atoi(lineBuffer + 10) == 1);
                } else if (strncmp(lineBuffer, "boardname=", 10) == 0) {
                    // Drop trailing spaces and tabs from a
                    // hand-edited line before the name check.
                    size_t bl = strlen(lineBuffer);
                    while (bl > 10 && (lineBuffer[bl - 1] == ' ' || lineBuffer[bl - 1] == '\t')) {
                        lineBuffer[--bl] = '\0';
                    }
                    char norm[25];
                    if (normalizeBoardName(lineBuffer + 10, norm, sizeof(norm))) {
                        strlcpy(config->boardName, norm, sizeof(config->boardName));
                    }
#endif
                }
            }

            // Once we're done reading the file, close it and the root directory and return the parsed config struct
            configFile.close();
            rootDir.close();
        }
    }
}

// Writes the given DiskConfig struct to the config file on the SD card
void writeConfigFile(DiskConfig* config) {
    // First, open the config file and do all of the same checks that we do in readConfigFile to make sure it's valid
    FatFile rootDir;
    if (!rootDir.open("/")) {
        return;
    }
    restoreConfigFromBackup(&rootDir);
    finishConfigSave(&rootDir);
    File32 configFile;
    if (!configFile.open(&rootDir, "ESFloppy.cfg", O_RDWR)) {
        createEmptyConfig();
    } else {
        configFile.close();
    }

    // Once we end up here, we should have a config file that exists, although it may not be valid because the header might be wrong
    // So let's check that next, same as we do in readConfigFile, and create a new one if it's not valid
    configFile.open(&rootDir, "ESFloppy.cfg", O_RDWR);
    char headerLine[256];
    // If there isn't even a first line to read, then that's another case where we want to create a new file
    if (configFile.fgets(headerLine, sizeof(headerLine)) <= 0) {
        configFile.close();
        createEmptyConfig();
        configFile.open(&rootDir, "ESFloppy.cfg", O_RDWR);
        if (configFile.fgets(headerLine, sizeof(headerLine)) <= 0) {
            // If it somehow still fails to read the first line, then just give up
            configFile.close();
            rootDir.close();
            return;
        }
    }
    // Strip the newline off again
    uint32_t lineLength = strlen(headerLine);
    if (lineLength > 0 && headerLine[lineLength - 1] == '\n') {
        headerLine[--lineLength] = '\0';
    }
    if (lineLength > 0 && headerLine[lineLength - 1] == '\r') {
        headerLine[--lineLength] = '\0';
    }
    configFile.close();
    if (strcmp(headerLine, "ESFloppy Config") != 0) {
        createEmptyConfig();
    }

    // Now we have a known-good config file, so open it again and write the new config to it
    // Keep in mind that we do NOT want to directly overwrite the existing file because we want to keep the user's comments and structure
    // So we need to read the existing file line by line and write it to a temp file (ESFLOPPY.NEW), replacing any lines that are disk assignments with the new ones
    // And of course we need to add any new disk assignments that weren't already in the file to the end of the file
    configFile.open(&rootDir, "ESFloppy.cfg", O_RDWR);
    // Here's that temp file
    File32 tempFile;
    // If we fail to open it, just return so that we don't clobber the original file later on
    if (!tempFile.open(&rootDir, kCfgNewPath, O_CREAT | O_RDWR)) {
        // Don't forget to close the config file too
        configFile.close();
        return;
    }
    // These bools will trach whether we've already written each of the disk assignments to the temp file or not
    bool dcdWritten[4] = {false, false, false, false};
    bool spHdWritten[4] = {false, false, false, false};
    bool spFdWritten[4] = {false, false, false, false};
    bool disk2Written[4] = {false, false, true, true}; // There are only two Disk II drives, so the last two are always considered written
    bool disk3Written[4] = {false, false, false, false};
#if defined(BOARD_S3CAM)
    bool sonyWritten = false;
    bool sony35Written[2] = {false, false};
    bool dcdWpWritten[4] = {false, false, false, false};
    bool spHdWpWritten[4] = {false, false, false, false};
    bool spFdWpWritten[4] = {false, false, false, false};
    bool disk2WpWritten[4] = {false, false, true, true};
    bool disk3WpWritten[4] = {false, false, false, false};
    bool sonyWpWritten = false;
    bool sony35WpWritten[2] = {false, false};
    bool autoBootWritten = false;
    bool pin9Written = false;
    bool menuWritten = false;
    bool menuUpperWritten = false;
    bool boardNameWritten = false;
#endif
    // Now read lines from the original file and write them to the temp one
    // The first line becomes ESFloppy Config once everything else is on the card
    tempFile.println(kCfgHeaderDraft);
    while (true) {
        char lineBuffer[1030];
        if (configFile.fgets(lineBuffer, sizeof(lineBuffer)) <= 0) {
            break; // If we can't read any more lines, then we're done with the original file
        }
        // Strip the newline off
        uint32_t lineLength = strlen(lineBuffer);
        if (lineLength > 0 && lineBuffer[lineLength - 1] == '\n') {
            lineBuffer[lineLength - 1] = '\0';
            lineLength--;
        }
#if defined(BOARD_S3CAM)
        if (lineLength > 0 && lineBuffer[lineLength - 1] == '\r') {
            lineBuffer[lineLength - 1] = '\0';
        }
#endif
        if (strncmp(lineBuffer, "//", 2) == 0) {
            // If the line is a comment, then just write it to the temp file as-is
            tempFile.println(lineBuffer);
        } else if (strncmp(lineBuffer, "dcd", 3) == 0 && lineBuffer[3] >= '1' && lineBuffer[3] <= '4' && lineBuffer[4] == '=') {
            // If it's a DCD assignment, then write the new one to the temp file instead of the old one
            tempFile.printf("dcd%c=%s\n", lineBuffer[3], config->dcdImagePaths[lineBuffer[3] - '1']);
            dcdWritten[lineBuffer[3] - '1'] = true; // And mark that we've written this assignment already
        } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && lineBuffer[5] == '=') {
            // And do the same for all the other assignments too
            tempFile.printf("sphd%c=%s\n", lineBuffer[4], config->spHdImagePaths[lineBuffer[4] - '1']);
            spHdWritten[lineBuffer[4] - '1'] = true;
        } else if (strncmp(lineBuffer, "spfd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && lineBuffer[5] == '=') {
            // And do the same for all the other assignments too
            tempFile.printf("spfd%c=%s\n", lineBuffer[4], config->spFdImagePaths[lineBuffer[4] - '1']);
            spFdWritten[lineBuffer[4] - '1'] = true;
        } else if (strncmp(lineBuffer, "dtwo", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '2' && lineBuffer[5] == '=') {
            // And do the same for all the other assignments too
            tempFile.printf("dtwo%c=%s\n", lineBuffer[4], config->disk2ImagePaths[lineBuffer[4] - '1']);
            disk2Written[lineBuffer[4] - '1'] = true;
        } else if (strncmp(lineBuffer, "dthree", 6) == 0 && lineBuffer[6] >= '1' && lineBuffer[6] <= '4' && lineBuffer[7] == '=') {
            // And do the same for all the other assignments too
            tempFile.printf("dthree%c=%s\n", lineBuffer[6], config->disk3ImagePaths[lineBuffer[6] - '1']);
            disk3Written[lineBuffer[6] - '1'] = true;
#if defined(BOARD_S3CAM)
        } else if (strncmp(lineBuffer, "sony", 4) == 0 && (lineBuffer[4] == '1' || lineBuffer[4] == '2') && lineBuffer[5] == '=') {
            int idx = lineBuffer[4] - '1';
            tempFile.printf("sony%c=%s\n", lineBuffer[4], config->sony35ImagePaths[idx]);
            sony35Written[idx] = true;
        } else if (strncmp(lineBuffer, "sony=", 5) == 0) {
            tempFile.printf("sony=%s\n", config->sonyImagePath);
            sonyWritten = true;
        } else if (strncmp(lineBuffer, "dcd", 3) == 0 && lineBuffer[3] >= '1' && lineBuffer[3] <= '4' && strncmp(lineBuffer + 4, "wp=", 3) == 0) {
            int idx = lineBuffer[3] - '1';
            tempFile.printf("dcd%cwp=%d\n", lineBuffer[3], config->dcdWp[idx] ? 1 : 0);
            dcdWpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
            int idx = lineBuffer[4] - '1';
            tempFile.printf("sphd%cwp=%d\n", lineBuffer[4], config->spHdWp[idx] ? 1 : 0);
            spHdWpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "sphd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "rem=", 4) == 0) {
            // REM setting gone, old lines are dropped
        } else if (strncmp(lineBuffer, "spfd", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '4' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
            int idx = lineBuffer[4] - '1';
            tempFile.printf("spfd%cwp=%d\n", lineBuffer[4], config->spFdWp[idx] ? 1 : 0);
            spFdWpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "dtwo", 4) == 0 && lineBuffer[4] >= '1' && lineBuffer[4] <= '2' && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
            int idx = lineBuffer[4] - '1';
            tempFile.printf("dtwo%cwp=%d\n", lineBuffer[4], config->disk2Wp[idx] ? 1 : 0);
            disk2WpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "dthree", 6) == 0 && lineBuffer[6] >= '1' && lineBuffer[6] <= '4' && strncmp(lineBuffer + 7, "wp=", 3) == 0) {
            int idx = lineBuffer[6] - '1';
            tempFile.printf("dthree%cwp=%d\n", lineBuffer[6], config->disk3Wp[idx] ? 1 : 0);
            disk3WpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "sony", 4) == 0 && (lineBuffer[4] == '1' || lineBuffer[4] == '2') && strncmp(lineBuffer + 5, "wp=", 3) == 0) {
            int idx = lineBuffer[4] - '1';
            tempFile.printf("sony%cwp=%d\n", lineBuffer[4], config->sony35Wp[idx] ? 1 : 0);
            sony35WpWritten[idx] = true;
        } else if (strncmp(lineBuffer, "sonywp=", 7) == 0) {
            tempFile.printf("sonywp=%d\n", config->sonyWp ? 1 : 0);
            sonyWpWritten = true;
        } else if (strncmp(lineBuffer, "autoboot=", 9) == 0) {
            tempFile.printf("autoboot=%u\n", (unsigned)config->autoBootTimeoutSec);
            autoBootWritten = true;
        } else if (strncmp(lineBuffer, "pin9d2=", 7) == 0) {
            tempFile.printf("pin9d2=%d\n", config->pin9IsD2 ? 1 : 0);
            pin9Written = true;
        } else if (strncmp(lineBuffer, "menu=", 5) == 0) {
            tempFile.printf("menu=%d\n", config->bootMenu ? 1 : 0);
            menuWritten = true;
        } else if (strncmp(lineBuffer, "menuupper=", 10) == 0) {
            tempFile.printf("menuupper=%d\n", config->menuUpper ? 1 : 0);
            menuUpperWritten = true;
        } else if (strncmp(lineBuffer, "boardname=", 10) == 0) {
            const char* bname = config->boardName[0] ? config->boardName : "esfloppy";
            tempFile.printf("boardname=%s\n", bname);
            boardNameWritten = true;
#endif
        }
    }

    // When we end up here, there may be some disk assignments that weren't already in the file, so we need to add those to the end
    for (uint32_t i = 0; i < 4; i++) {
        // If the xWritten bools are false for a given drive, then append its assignment to the end
        if (!dcdWritten[i]) {
            tempFile.printf("dcd%c=%s\n", (int)('1' + i), config->dcdImagePaths[i]);
        }
        if (!spHdWritten[i]) {
            tempFile.printf("sphd%c=%s\n", (int)('1' + i), config->spHdImagePaths[i]);
        }
        if (!spFdWritten[i]) {
            tempFile.printf("spfd%c=%s\n", (int)('1' + i), config->spFdImagePaths[i]);
        }
        if (!disk2Written[i]) {
            tempFile.printf("dtwo%c=%s\n", (int)('1' + i), config->disk2ImagePaths[i]);
        }
        if (!disk3Written[i]) {
            tempFile.printf("dthree%c=%s\n", (int)('1' + i), config->disk3ImagePaths[i]);
        }
#if defined(BOARD_S3CAM)
        if (!dcdWpWritten[i] && config->dcdWp[i]) {
            tempFile.printf("dcd%cwp=1\n", (int)('1' + i));
        }
        if (!spHdWpWritten[i] && config->spHdWp[i]) {
            tempFile.printf("sphd%cwp=1\n", (int)('1' + i));
        }
        if (!spFdWpWritten[i] && config->spFdWp[i]) {
            tempFile.printf("spfd%cwp=1\n", (int)('1' + i));
        }
        if (!disk2WpWritten[i] && config->disk2Wp[i]) {
            tempFile.printf("dtwo%cwp=1\n", (int)('1' + i));
        }
        if (!disk3WpWritten[i] && config->disk3Wp[i]) {
            tempFile.printf("dthree%cwp=1\n", (int)('1' + i));
        }
#endif
    }
#if defined(BOARD_S3CAM)
    if (!sonyWritten) {
        tempFile.printf("sony=%s\n", config->sonyImagePath);
    }
    if (!sonyWpWritten && config->sonyWp) {
        tempFile.printf("sonywp=1\n");
    }
    for (uint32_t i = 0; i < 2; i++) {
        if (!sony35Written[i]) {
            tempFile.printf("sony%c=%s\n", (int)('1' + i), config->sony35ImagePaths[i]);
        }
        if (!sony35WpWritten[i] && config->sony35Wp[i]) {
            tempFile.printf("sony%cwp=1\n", (int)('1' + i));
        }
    }
    if (!autoBootWritten) {
        tempFile.printf("autoboot=%u\n", (unsigned)config->autoBootTimeoutSec);
    }
    if (!pin9Written) {
        tempFile.printf("pin9d2=%d\n", config->pin9IsD2 ? 1 : 0);
    }
    if (!menuWritten) {
        tempFile.printf("menu=%d\n", config->bootMenu ? 1 : 0);
    }
    if (!menuUpperWritten) {
        tempFile.printf("menuupper=%d\n", config->menuUpper ? 1 : 0);
    }
    if (!boardNameWritten) {
        const char* bname = config->boardName[0] ? config->boardName : "esfloppy";
        tempFile.printf("boardname=%s\n", bname);
    }
#endif

    tempFile.println(kCfgEndLine);

    // Never use a temp file that did not write in full. A full card or a write error
    // leaves the old ESFloppy.cfg in place.
    configFile.close();
    bool written = !tempFile.getWriteError() && tempFile.sync() && markConfigNew(&tempFile, kCfgHeader);
    tempFile.close();
    if (written) {
        finishConfigSave(&rootDir);
    }
    rootDir.close();
}
    