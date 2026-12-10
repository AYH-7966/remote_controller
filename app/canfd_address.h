#ifndef CANFD_ADDRESS_H
#define CANFD_ADDRESS_H

#include <stdbool.h>
#include <stdint.h>

#define CANFD_MOTOR_ID_OFFSET 1U

enum {
    CANFD_ADDRESS_SAVED = 0x01U,
    CANFD_ADDRESS_OUT_OF_RANGE = 0x80U,
    CANFD_ADDRESS_FLASH_FAILED = 0x81U
};

extern volatile uint16_t g_canfd_base_id;

void canfd_address_init(void);
bool canfd_address_prepare_spare_page(void);
uint8_t canfd_address_save(uint16_t base_id);

#endif
