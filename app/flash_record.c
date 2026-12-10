#include "flash_record.h"

#include <string.h>

#include "gd32c11x.h"

#define FLASH_PAGE_SIZE_BYTES 1024U

uint32_t flash_record_crc32(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < size; i++) {
        crc ^= bytes[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) != 0U ? (crc >> 1U) ^ 0xEDB88320U : crc >> 1U;
        }
    }
    return ~crc;
}

static bool flash_begin_write(void)
{
    const bool cache_enabled = (FMC_WS & FMC_WS_DCEN) != 0U;
    if (cache_enabled) {
        fmc_dbus_disable();
    }
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_PGERR | FMC_FLAG_PGAERR | FMC_FLAG_WPERR);
    return cache_enabled;
}

static void flash_end_write(bool cache_enabled)
{
    fmc_lock();
    if (cache_enabled) {
        fmc_dbus_reset();
        fmc_dbus_enable();
    }
}

static fmc_state_enum flash_erase_if_needed(uint32_t page)
{
    const volatile uint32_t *words = (const volatile uint32_t *)(uintptr_t)page;
    for (size_t i = 0U; i < FLASH_PAGE_SIZE_BYTES / sizeof(*words); i++) {
        if (words[i] != UINT32_MAX) {
            return fmc_page_erase(page);
        }
    }
    return FMC_READY;
}

void flash_record_prepare_page(uint32_t page)
{
    if ((FMC_STAT & FMC_STAT_BUSY) != 0U) {
        return;
    }
    const bool cache_enabled = flash_begin_write();
    (void)flash_erase_if_needed(page);
    flash_end_write(cache_enabled);
}

bool flash_record_write(uint32_t page, const void *record, size_t size)
{
    if ((FMC_STAT & FMC_STAT_BUSY) != 0U) {
        return false;
    }
    const uint8_t *bytes = record;
    const bool cache_enabled = flash_begin_write();
    /* 正式写入前检查整页，未擦空时补擦一次。 */
    fmc_state_enum result = flash_erase_if_needed(page);

    /* 按顺序写入记录，最后一个双字包含校验值和提交标记。 */
    for (size_t offset = 0U; offset < size && result == FMC_READY; offset += sizeof(uint64_t)) {
        uint64_t word;
        memcpy(&word, bytes + offset, sizeof(word));
        result = fmc_doubleword_program(page + (uint32_t)offset, word);
    }
    const volatile uint8_t *stored = (const volatile uint8_t *)(uintptr_t)page;
    bool verified = result == FMC_READY;
    for (size_t i = 0U; i < size && verified; i++) {
        verified = stored[i] == bytes[i];
    }
    flash_end_write(cache_enabled);
    return verified;
}
