#include "joystick_calibration.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "gd32c11x.h"

/* The Keil IROM region ends before these two 1 KiB Flash pages. */
#define CAL_PAGE_A                0x0801F800U
#define CAL_PAGE_B                0x0801FC00U
#define CAL_RECORD_COMMIT         0x314C4143U
#define CAL_ADC_MAX               4095U
#define CAL_ADC_MID               2048U
#define CAL_CENTER_MS              500U
#define CAL_RANGE_MS             15000U
#define CAL_CENTER_MAX_SPREAD       32U
#define CAL_MIN_HALF_TRAVEL        128U
#define CAL_AXIS_COUNT               2U

enum {
    CAL_COMMAND_START = 0x01,
    CAL_COMMAND_SUBMIT = 0x02,
    CAL_STATUS_RANGE = 0x02,
    CAL_STATUS_SAVED = 0x03,
    CAL_STATUS_FAILED = 0x80
};

typedef enum {
    CAL_IDLE,
    CAL_CENTER,
    CAL_RANGE,
    CAL_SAVE
} cal_phase_t;

typedef struct {
    uint16_t minimum;
    uint16_t center;
    uint16_t maximum;
} cal_axis_t;

typedef struct {
    uint32_t generation;
    cal_axis_t axes[CAL_AXIS_COUNT];
    uint32_t checksum;
    uint32_t commit;
} cal_record_t;

_Static_assert(sizeof(cal_record_t) == 24U && offsetof(cal_record_t, checksum) == 16U,
               "Unexpected calibration record layout");

static cal_phase_t phase;
static uint32_t phase_started_ms;
static cal_axis_t draft[CAL_AXIS_COUNT];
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

static bool axes_valid(const cal_axis_t *axes)
{
    for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
        const cal_axis_t *axis = &axes[i];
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

void joystick_calibration_init(void)
{
    const cal_record_t a = read_record(CAL_PAGE_A);
    const cal_record_t b = read_record(CAL_PAGE_B);
    const bool a_valid = record_valid(&a);
    const bool b_valid = record_valid(&b);

    active_page = 0U;
    if (a_valid && (!b_valid || (a.generation - b.generation) < 0x80000000U)) {
        active_page = CAL_PAGE_A;
        active_record = a;
    } else if (b_valid) {
        active_page = CAL_PAGE_B;
        active_record = b;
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

    /* Program the inactive page only. The last doubleword publishes CRC and commit. */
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
            active_record = stored;
            active_page = page;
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
        if (phase == CAL_RANGE && (now_ms - phase_started_ms) < CAL_RANGE_MS) {
            phase = CAL_SAVE;
        } else if (phase == CAL_IDLE || phase == CAL_RANGE || phase == CAL_CENTER) {
            finish_calibration(last_result != 0U ? last_result : CAL_STATUS_FAILED);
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

static uint16_t map_axis(uint16_t raw, const cal_axis_t *axis)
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
                finish_calibration(CAL_STATUS_FAILED);
            }
        }
    } else if (phase == CAL_RANGE && (now_ms - phase_started_ms) >= CAL_RANGE_MS) {
        finish_calibration(CAL_STATUS_FAILED);
    } else if (phase == CAL_SAVE) {
        const bool saved = axes_valid(draft) && save_record();
        finish_calibration(saved ? CAL_STATUS_SAVED : CAL_STATUS_FAILED);
    }

    if (active_page != 0U) {
        *x = map_axis(raw[0], &active_record.axes[0]);
        *y = map_axis(raw[1], &active_record.axes[1]);
    }
}
