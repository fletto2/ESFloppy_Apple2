#pragma once

#include "board.h"

#if USE_SDMMC

#include <SdFat.h>
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"

class SdmmcCard : public SdCardInterface {
public:
    SdmmcCard() : m_initialized(false), m_errorCode(0), m_errorData(0) {
        memset(&m_card, 0, sizeof(m_card));
    }

    bool begin();
    void end() override;
    // CMD13 status check. A card that was pulled, or pulled and put back, does not answer it
    bool isPresent() { return m_initialized && sdmmc_get_status(&m_card) == ESP_OK; }

    bool isBusy() override { return false; }
    bool readSector(uint32_t sector, uint8_t* dst) override { return readSectors(sector, dst, 1); }
    bool readSectors(uint32_t sector, uint8_t* dst, size_t ns) override;
    uint32_t sectorCount() override { return m_initialized ? m_card.csd.capacity : 0; }
    bool syncDevice() override { return true; }
    bool writeSector(uint32_t sector, const uint8_t* src) override { return writeSectors(sector, src, 1); }
    bool writeSectors(uint32_t sector, const uint8_t* src, size_t ns) override;

    bool cardCMD6(uint32_t arg, uint8_t* status) override { (void)arg; (void)status; return false; }
    bool erase(uint32_t firstSector, uint32_t lastSector) override { (void)firstSector; (void)lastSector; return false; }
    uint8_t errorCode() const override { return m_errorCode; }
    uint32_t errorData() const override { return m_errorData; }
    bool readCID(cid_t* cid) override;
    bool readCSD(csd_t* csd) override;
    bool readOCR(uint32_t* ocr) override;
    bool readSCR(scr_t* scr) override { (void)scr; return false; }
    bool readSDS(sds_t* sds) override { (void)sds; return false; }
    uint8_t type() const override;
    bool writeData(const uint8_t* src) override { (void)src; return false; }
    bool writeStart(uint32_t sector) override { (void)sector; return false; }
    bool writeStop() override { return false; }

private:
    sdmmc_card_t m_card;
    bool m_initialized;
    uint8_t m_errorCode;
    uint32_t m_errorData;
};

#endif // USE_SDMMC
