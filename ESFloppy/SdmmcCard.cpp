#include "SdmmcCard.h"

#if USE_SDMMC

#include <Arduino.h>
#include "esp_heap_caps.h"

static bool s_hostInitialized = false;
static constexpr size_t kBounceSectors = 8;
static uint8_t s_dmaBounce[512 * kBounceSectors] __attribute__((aligned(4)));

bool SdmmcCard::begin() {
    if (m_initialized) {
        end();
    }

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 1;
    slot_config.clk = (gpio_num_t)SDMMC_CLK;
    slot_config.cmd = (gpio_num_t)SDMMC_CMD;
    slot_config.d0 = (gpio_num_t)SDMMC_D0;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    if (!s_hostInitialized) {
        esp_err_t err = sdmmc_host_init();
        if (err != ESP_OK) {
            m_errorCode = 1;
            m_errorData = (uint32_t)err;
            return false;
        }
        s_hostInitialized = true;
    }

    esp_err_t err = sdmmc_host_init_slot(SDMMC_HOST_SLOT_1, &slot_config);
    if (err != ESP_OK) {
        m_errorCode = 2;
        m_errorData = (uint32_t)err;
        return false;
    }

    err = sdmmc_card_init(&host, &m_card);
    if (err != ESP_OK) {
        // Fallback to 20 MHz default speed if high speed fails
        host.max_freq_khz = SDMMC_FREQ_DEFAULT;
        err = sdmmc_card_init(&host, &m_card);
        if (err != ESP_OK) {
            m_errorCode = 3;
            m_errorData = (uint32_t)err;
            return false;
        }
    }

    m_initialized = true;
    m_errorCode = 0;
    m_errorData = 0;
    return true;
}

void SdmmcCard::end() {
    if (s_hostInitialized) {
        sdmmc_host_deinit();
        s_hostInitialized = false;
    }
    m_initialized = false;
}

bool SdmmcCard::readSectors(uint32_t sector, uint8_t* dst, size_t ns) {
    if (!m_initialized || !dst || ns == 0) {
        return false;
    }
    if ((((uintptr_t)dst & 3) == 0) && esp_ptr_dma_capable(dst)) {
        esp_err_t err = sdmmc_read_sectors(&m_card, dst, sector, ns);
        if (err != ESP_OK) {
            m_errorCode = 4;
            m_errorData = (uint32_t)err;
            return false;
        }
        return true;
    }
    for (size_t i = 0; i < ns;) {
        size_t chunk = (ns - i) > kBounceSectors ? kBounceSectors : (ns - i);
        esp_err_t err = sdmmc_read_sectors(&m_card, s_dmaBounce, sector + i, chunk);
        if (err != ESP_OK) {
            m_errorCode = 4;
            m_errorData = (uint32_t)err;
            return false;
        }
        memcpy(dst + i * 512, s_dmaBounce, chunk * 512);
        i += chunk;
    }
    return true;
}

bool SdmmcCard::writeSectors(uint32_t sector, const uint8_t* src, size_t ns) {
    if (!m_initialized || !src || ns == 0) {
        return false;
    }
    if ((((uintptr_t)src & 3) == 0) && esp_ptr_dma_capable(src)) {
        esp_err_t err = sdmmc_write_sectors(&m_card, src, sector, ns);
        if (err != ESP_OK) {
            m_errorCode = 5;
            m_errorData = (uint32_t)err;
            return false;
        }
        return true;
    }
    for (size_t i = 0; i < ns;) {
        size_t chunk = (ns - i) > kBounceSectors ? kBounceSectors : (ns - i);
        memcpy(s_dmaBounce, src + i * 512, chunk * 512);
        esp_err_t err = sdmmc_write_sectors(&m_card, s_dmaBounce, sector + i, chunk);
        if (err != ESP_OK) {
            m_errorCode = 5;
            m_errorData = (uint32_t)err;
            return false;
        }
        i += chunk;
    }
    return true;
}

bool SdmmcCard::readCID(cid_t* cid) {
    if (!m_initialized || !cid) {
        return false;
    }
    memset(cid, 0, sizeof(cid_t));
    return true;
}

bool SdmmcCard::readCSD(csd_t* csd) {
    if (!m_initialized || !csd) {
        return false;
    }
    memset(csd, 0, sizeof(csd_t));
    return true;
}

bool SdmmcCard::readOCR(uint32_t* ocr) {
    if (!m_initialized || !ocr) {
        return false;
    }
    *ocr = m_card.ocr;
    return true;
}

uint8_t SdmmcCard::type() const {
    if (!m_initialized) {
        return 0;
    }
    return (m_card.ocr & (1U << 30)) ? SD_CARD_TYPE_SDHC : SD_CARD_TYPE_SD2;
}

#endif // USE_SDMMC
