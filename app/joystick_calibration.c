#include "joystick_calibration.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "flash_record.h"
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
#define CAL_FILTER_SAMPLE_COUNT      5U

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
    CAL_STATUS_SUBMIT_EARLY = 0x86,
    CAL_STATUS_ADC_FAILED = 0x87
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
static uint16_t filter_samples[CAL_AXIS_COUNT][CAL_FILTER_SAMPLE_COUNT];
static uint8_t filter_next_index;
static uint8_t filter_sample_count;
static uint8_t pending_status;
static uint8_t last_result;
static bool completion_pending;
static uint32_t active_page;
static cal_record_t active_record;
static bool spare_page_pending;

static void reset_sample_filter(void)
{
    filter_next_index = 0U;
    filter_sample_count = 0U;
}

static uint16_t median_sample(const uint16_t *samples)
{
    uint16_t sorted[CAL_FILTER_SAMPLE_COUNT];
    for (uint8_t i = 0U; i < CAL_FILTER_SAMPLE_COUNT; i++) {
        uint8_t j = i;
        while (j > 0U && sorted[j - 1U] > samples[i]) {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = samples[i];
    }
    return sorted[CAL_FILTER_SAMPLE_COUNT / 2U];
}

static bool filter_calibration_sample(const uint16_t *raw, uint16_t *filtered)
{
    for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
        filter_samples[i][filter_next_index] = raw[i];
    }
    filter_next_index = (filter_next_index + 1U) % CAL_FILTER_SAMPLE_COUNT;
    if (filter_sample_count < CAL_FILTER_SAMPLE_COUNT) {
        filter_sample_count++;
        if (filter_sample_count < CAL_FILTER_SAMPLE_COUNT) {
            return false;
        }
    }

    /* 取排序后的第三点，抑制孤立尖峰对校准端点的影响。 */
    for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
        filtered[i] = median_sample(filter_samples[i]);
    }
    return true;
}

static uint32_t spare_page(void)
{
    return active_page == CAL_PAGE_A ? CAL_PAGE_B : CAL_PAGE_A;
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
           record->checksum == flash_record_crc32(record, offsetof(cal_record_t, checksum)) &&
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
    spare_page_pending = true;
}

void joystick_calibration_prepare_spare_page(void)
{
    if (spare_page_pending) {
        spare_page_pending = false;
        flash_record_prepare_page(spare_page());
    }
}

static bool save_record(void)
{
    const uint32_t page = spare_page();
    cal_record_t record = {
        .generation = active_page == 0U ? 1U : active_record.generation + 1U,
        .commit = CAL_RECORD_COMMIT
    };
    memcpy(record.axes, draft, sizeof(record.axes));
    record.checksum = flash_record_crc32(&record, offsetof(cal_record_t, checksum));

    spare_page_pending = true;
    if (!flash_record_write(page, &record, sizeof(record))) {
        return false;
    }
    activate_record(page, &record);
    return true;
}

static void finish_calibration(uint8_t status)
{
    phase = CAL_IDLE;
    last_result = status;
    pending_status = status;
    completion_pending = true;
}

void joystick_calibration_adc_failed(void)
{
    if (phase != CAL_IDLE) {
        finish_calibration(CAL_STATUS_ADC_FAILED);
    }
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
            reset_sample_filter();
            pending_status = 0U;
            last_result = 0U;
            completion_pending = false;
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

bool joystick_calibration_active(void)
{
    return phase != CAL_IDLE;
}

bool joystick_calibration_collecting(void)
{
    return phase == CAL_CENTER || phase == CAL_RANGE;
}

uint8_t joystick_calibration_pending_status(void)
{
    return pending_status;
}

bool joystick_calibration_status_acked(uint8_t status)
{
    if (pending_status != status) {
        return false;
    }
    pending_status = 0U;
    const bool completed = completion_pending;
    completion_pending = false;
    return completed;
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
    uint16_t filtered[CAL_AXIS_COUNT];
    if (joystick_calibration_collecting() && filter_calibration_sample(raw, filtered)) {
        for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
            if (filtered[i] < draft[i].minimum) {
                draft[i].minimum = filtered[i];
            }
            if (filtered[i] > draft[i].maximum) {
                draft[i].maximum = filtered[i];
            }
        }
        if (phase == CAL_CENTER) {
            center_samples++;
            for (uint8_t i = 0U; i < CAL_AXIS_COUNT; i++) {
                center_sum[i] += filtered[i];
            }
        }
    }

    if (phase == CAL_CENTER) {
        if (center_samples != 0U && (now_ms - phase_started_ms) >= CAL_CENTER_MS) {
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
                reset_sample_filter();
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
