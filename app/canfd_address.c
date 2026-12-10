#include "canfd_address.h"

#include "flash_record.h"

#define CANFD_DEFAULT_BASE_ID  0x300U
#define CANFD_MAX_BASE_ID      (0x7FFU - CANFD_MOTOR_ID_OFFSET)
#define ADDRESS_PAGE_A         0x0801F000U
#define ADDRESS_PAGE_B         0x0801F400U
#define ADDRESS_RECORD_COMMIT  0x31524441U

typedef struct {
    uint32_t generation;
    uint16_t base_id;
    uint16_t reserved;
    uint32_t checksum;
    uint32_t commit;
} address_record_t;

_Static_assert(sizeof(address_record_t) == 16U && offsetof(address_record_t, checksum) == 8U,
               "Unexpected address record layout");

volatile uint16_t g_canfd_base_id = CANFD_DEFAULT_BASE_ID;

static uint32_t saved_page;
static uint32_t saved_generation;
static uint16_t saved_base;
static bool spare_page_pending;

static uint32_t spare_page(void)
{
    return saved_page == ADDRESS_PAGE_A ? ADDRESS_PAGE_B : ADDRESS_PAGE_A;
}

static bool record_valid(const address_record_t *record)
{
    return record->commit == ADDRESS_RECORD_COMMIT && record->base_id <= CANFD_MAX_BASE_ID &&
           record->checksum == flash_record_crc32(record, offsetof(address_record_t, checksum));
}

void canfd_address_init(void)
{
    const address_record_t a = *(volatile const address_record_t *)(uintptr_t)ADDRESS_PAGE_A;
    const address_record_t b = *(volatile const address_record_t *)(uintptr_t)ADDRESS_PAGE_B;
    const bool a_valid = record_valid(&a);
    const bool b_valid = record_valid(&b);

    saved_page = 0U;
    if (a_valid && (!b_valid || (a.generation - b.generation) < 0x80000000U)) {
        saved_page = ADDRESS_PAGE_A;
        saved_generation = a.generation;
        saved_base = a.base_id;
    } else if (b_valid) {
        saved_page = ADDRESS_PAGE_B;
        saved_generation = b.generation;
        saved_base = b.base_id;
    }
    g_canfd_base_id = saved_page == 0U ? CANFD_DEFAULT_BASE_ID : saved_base;
    spare_page_pending = true;
}

bool canfd_address_prepare_spare_page(void)
{
    if (!spare_page_pending) {
        return false;
    }
    spare_page_pending = false;
    flash_record_prepare_page(spare_page());
    return true;
}

uint8_t canfd_address_save(uint16_t base_id)
{
    if (base_id > CANFD_MAX_BASE_ID) {
        return CANFD_ADDRESS_OUT_OF_RANGE;
    }
    if (saved_page != 0U && base_id == saved_base) {
        return CANFD_ADDRESS_SAVED;
    }

    const uint32_t page = spare_page();
    address_record_t record = {
        .generation = saved_page == 0U ? 1U : saved_generation + 1U,
        .base_id = base_id,
        .commit = ADDRESS_RECORD_COMMIT
    };
    record.checksum = flash_record_crc32(&record, offsetof(address_record_t, checksum));
    spare_page_pending = true;
    if (!flash_record_write(page, &record, sizeof(record))) {
        return CANFD_ADDRESS_FLASH_FAILED;
    }

    /* 先保存新地址，CAN FD 发送成功回执后再切换通信地址。 */
    saved_page = page;
    saved_generation = record.generation;
    saved_base = base_id;
    return CANFD_ADDRESS_SAVED;
}
