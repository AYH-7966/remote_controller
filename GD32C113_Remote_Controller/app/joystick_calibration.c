#include "joystick_calibration.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "gd32c11x.h"
#include "joystick.h"

/* Keil IROM 不占用这两个用于校准的 1 KiB Flash 页。 */
#define CAL_PAGE_A                0x0801F800U
#define CAL_PAGE_B                0x0801FC00U
#define CAL_RECORD_COMMIT         0x314C4143U
#define CAL_ADC_MAX               4095U
#define CAL_ADC_MID               2048U
#define CAL_CENTER_MS             1000U
#define CAL_RANGE_MS             30000U
#define CAL_CENTER_MAX_SPREAD       32U
#define CAL_MIN_HALF_TRAVEL        128U
#define CAL_AXIS_COUNT               2U

enum {
    CAL_COMMAND_START = 0x01,
    CAL_COMMAND_SUBMIT = 0x02,
    CAL_STATUS_RANGE = 0x02,
    CAL_STATUS_SAVED = 0x03,
    CAL_STATUS_CENTER_UNSTABLE = 0x81,
    CAL_STATUS_TRAVEL_TOO_SHORT = 0x82,
    CAL_STATUS_RANGE_TIMEOUT = 0x83,
    CAL_STATUS_FLASH_FAILED = 0x84,
    CAL_STATUS_NOT_STARTED = 0x85,
    CAL_STATUS_SUBMIT_EARLY = 0x86
};

typedef enum {
    CAL_IDLE,
    CAL_CENTER,
    CAL_RANGE,
    CAL_SAVE
} cal_phase_t;

typedef struct {
    uint32_t generation;
    joystick_calibration_axis_t axes[CAL_AXIS_COUNT];
    uint32_t checksum;
    uint32_t commit;
} cal_record_t;

_Static_assert(sizeof(cal_record_t) == 24U && offsetof(cal_record_t, checksum) == 16U,
               "Unexpected calibration record layout");

static cal_phase_t phase;
static uint32_t phase_started_ms;
static joystick_calibration_axis_t draft[CAL_AXIS_COUNT];
static uint32_t center_sum[CAL_AXIS_COUNT];
static uint16_t center_samples;
static uint8_t pending_status;
static uint8_t last_result;
static uint32_t active_page;
static cal_record_t active_record;

static uint32_t record_checksum(const cal_record_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t index = 0U; index < offsetof(cal_record_t, checksum); index++) {
        crc ^= bytes[index];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) != 0U ? (crc >> 1U) ^ 0xEDB88320U : crc >> 1U;
        }
    }
    return ~crc;
}

static bool axes_valid(const joystick_calibration_axis_t *axes)
{
    for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
        const joystick_calibration_axis_t *axis = &axes[i];
        if (axis->maximum > CAL_ADC_MAX ||
            axis->center < axis->minimum + CAL_MIN_HALF_TRAVEL ||
            axis->maximum < axis->center + CAL_MIN_HALF_TRAVEL) {
            return false;
        }
    }
    return true;
}

static cal_record_t read_record(uint32_t page)
{
    return *(volatile const cal_record_t *)(uintptr_t)page;
}

static bool record_valid(const cal_record_t *record)
{
    return record->commit == CAL_RECORD_COMMIT &&
           record->checksum == record_checksum(record) &&
           axes_valid(record->axes);
}

static void activate_record(uint32_t page, const cal_record_t *record)
{
    active_record = *record;
    active_page = page;

    /* 启动加载和保存成功后，同步有效记录到 Keil Watch 观测变量。 */
    g_joystick.calibration = (joystick_calibration_info_t){
        .flash_page = page,
        .generation = record->generation,
        .x = record->axes[0],
        .y = record->axes[1]
    };
}

void joystick_calibration_init(void)
{
    const cal_record_t a = read_record(CAL_PAGE_A);
    const cal_record_t b = read_record(CAL_PAGE_B);
    const bool a_valid = record_valid(&a);
    const bool b_valid = record_valid(&b);

    if (a_valid && (!b_valid || (a.generation - b.generation) < 0x80000000U)) {
        activate_record(CAL_PAGE_A, &a);
    } else if (b_valid) {
        activate_record(CAL_PAGE_B, &b);
    } else {
        active_page = 0U;
        g_joystick.calibration = (joystick_calibration_info_t){0};
    }
}

static bool save_record(void)
{
    const uint32_t page = active_page == CAL_PAGE_A ? CAL_PAGE_B : CAL_PAGE_A;
    cal_record_t record = {
        .generation = active_page == 0U ? 1U : active_record.generation + 1U,
        .commit = CAL_RECORD_COMMIT
    };
    memcpy(record.axes, draft, sizeof(record.axes));
    record.checksum = record_checksum(&record);

    const bool cache_enabled = (FMC_WS & FMC_WS_DCEN) != 0U;
    if (cache_enabled) {
        fmc_dbus_disable();
    }
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_PGERR | FMC_FLAG_PGAERR | FMC_FLAG_WPERR);
    fmc_state_enum result = fmc_page_erase(page);

    /* 写入备用页，最后写校验值和提交标记，掉电时保留原记录。 */
    for (uint32_t offset = 0U; offset < sizeof(record) && result == FMC_READY;
         offset += sizeof(uint64_t)) {
        uint64_t word;
        memcpy(&word, (const uint8_t *)&record + offset, sizeof(word));
        result = fmc_doubleword_program(page + offset, word);
    }
    fmc_lock();

    bool saved = false;
    if (result == FMC_READY) {
        const cal_record_t stored = read_record(page);
        saved = memcmp(&stored, &record, sizeof(record)) == 0;
        if (saved) {
            activate_record(page, &stored);
        }
    }
    if (cache_enabled) {
        fmc_dbus_reset();
        fmc_dbus_enable();
    }
    return saved;
}

static void finish_calibration(uint8_t status)
{
    phase = CAL_IDLE;
    last_result = status;
    pending_status = status;
}

void joystick_calibration_command(uint8_t command, uint32_t now_ms)
{
    if (command == CAL_COMMAND_START) {
        if (phase == CAL_RANGE) {
            pending_status = CAL_STATUS_RANGE;
        } else if (phase == CAL_IDLE) {
            for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
                draft[i].minimum = CAL_ADC_MAX;
                draft[i].maximum = 0U;
                center_sum[i] = 0U;
            }
            center_samples = 0U;
            pending_status = 0U;
            last_result = 0U;
            phase_started_ms = now_ms;
            phase = CAL_CENTER;
        }
    } else if (command == CAL_COMMAND_SUBMIT) {
        if (phase == CAL_RANGE) {
            if ((now_ms - phase_started_ms) < CAL_RANGE_MS) {
                phase = CAL_SAVE;
            } else {
                finish_calibration(CAL_STATUS_RANGE_TIMEOUT);
            }
        } else if (phase == CAL_CENTER) {
            finish_calibration(CAL_STATUS_SUBMIT_EARLY);
        } else if (phase == CAL_IDLE) {
            /* 重发提交时，回送上一轮校准的结果。 */
            pending_status = last_result != 0U ? last_result : CAL_STATUS_NOT_STARTED;
        }
    }
}

uint8_t joystick_calibration_pending_status(void)
{
    return pending_status;
}

void joystick_calibration_status_acked(uint8_t status)
{
    if (pending_status == status) {
        pending_status = 0U;
    }
}

static uint16_t map_axis(uint16_t raw, const joystick_calibration_axis_t *axis)
{
    if (raw <= axis->minimum) {
        return 0U;
    }
    if (raw >= axis->maximum) {
        return CAL_ADC_MAX;
    }
    if (raw <= axis->center) {
        return (uint16_t)(CAL_ADC_MID * (raw - axis->minimum) /
                          (axis->center - axis->minimum));
    }
    return (uint16_t)(CAL_ADC_MID + (CAL_ADC_MAX - CAL_ADC_MID) *
                      (raw - axis->center) / (axis->maximum - axis->center));
}

void joystick_calibration_update(uint32_t now_ms, uint16_t *x, uint16_t *y)
{
    const uint16_t raw[CAL_AXIS_COUNT] = {*x, *y};

    if (phase == CAL_CENTER || phase == CAL_RANGE) {
        for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
            if (raw[i] < draft[i].minimum) {
                draft[i].minimum = raw[i];
            }
            if (raw[i] > draft[i].maximum) {
                draft[i].maximum = raw[i];
            }
        }
    }

    if (phase == CAL_CENTER) {
        center_samples++;
        for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
            center_sum[i] += raw[i];
        }
        if ((now_ms - phase_started_ms) >= CAL_CENTER_MS) {
            bool stable = true;
            for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
                stable = stable &&
                    (uint32_t)(draft[i].maximum - draft[i].minimum) <= CAL_CENTER_MAX_SPREAD;
                draft[i].center = (uint16_t)((center_sum[i] + center_samples / 2U) /
                                              center_samples);
                draft[i].minimum = draft[i].center;
                draft[i].maximum = draft[i].center;
            }
            if (stable) {
                phase = CAL_RANGE;
                phase_started_ms = now_ms;
                pending_status = CAL_STATUS_RANGE;
            } else {
                finish_calibration(CAL_STATUS_CENTER_UNSTABLE);
            }
        }
    } else if (phase == CAL_RANGE && (now_ms - phase_started_ms) >= CAL_RANGE_MS) {
        finish_calibration(CAL_STATUS_RANGE_TIMEOUT);
    } else if (phase == CAL_SAVE) {
        if (!axes_valid(draft)) {
            finish_calibration(CAL_STATUS_TRAVEL_TOO_SHORT);
        } else {
            finish_calibration(save_record() ? CAL_STATUS_SAVED : CAL_STATUS_FLASH_FAILED);
        }
    }

    if (active_page != 0U) {
        *x = map_axis(raw[0], &active_record.axes[0]);
        *y = map_axis(raw[1], &active_record.axes[1]);
    }
}
