#ifndef FLASH_RECORD_H
#define FLASH_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

uint32_t flash_record_crc32(const void *data, size_t size);
void flash_record_prepare_page(uint32_t page);
/* 记录长度须为 8 字节的倍数，最后一个双字随记录一起写入。 */
bool flash_record_write(uint32_t page, const void *record, size_t size);

#endif
