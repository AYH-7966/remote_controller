#include "canfd_bridge.h"

#include <string.h>

#include "canfd_address.h"
#include "encos_motor.h"
#include "joystick.h"
#include "joystick_calibration.h"

#define INPUT_REPORT_MS        10U
#define REPORT_RESUME_MS     2000U
#define FLASH_IDLE_MS          50U
#define HOST_APP_FILTER_BANK   14U
#define HOST_MOTOR_FILTER_BANK 15U
#define CANFD_TX_TIMEOUT_MS    10U
#define QUEUE_MAX_AGE_MS       20U
#define QUEUE_CAPACITY          4U
#define MOTOR_MAX_LENGTH        8U

enum {
    COMMAND_START_REPORT = 0x01U,
    COMMAND_CALIBRATION = 0x02U,
    COMMAND_ADDRESS = 0x03U,
    FEEDBACK_INPUT = 0xA1U,
    FEEDBACK_CALIBRATION = 0xA2U,
    FEEDBACK_ADDRESS = 0xA3U
};

typedef struct {
    uint32_t received_ms;
    uint8_t length;
    uint8_t data[MOTOR_MAX_LENGTH];
} bridge_frame_t;

typedef struct {
    bridge_frame_t frames[QUEUE_CAPACITY];
    uint8_t head;
    uint8_t count;
    volatile uint32_t drops;
} bridge_queue_t;

static bridge_queue_t commands;
static bridge_queue_t feedback;
static uint32_t last_report_ms;
static uint32_t flash_idle_started_ms;
static uint32_t report_hold_started_ms;
static uint32_t fd_tx_started_ms;
static uint8_t feedback_in_flight;
static uint8_t cal_status_in_flight;
static uint16_t requested_base;
static uint8_t address_status;
static bool report_enabled;
static bool report_in_flight_with_adc;
static bool report_hold_active;

void canfd_bridge_filter_init(void)
{
    canfd_address_init();
    can1_filter_start_bank(HOST_APP_FILTER_BANK);
    const uint16_t base_id = g_canfd_base_id;
    can_filter_mask_mode_init(base_id, 0x7FFU, CAN_STANDARD_FIFO0, HOST_APP_FILTER_BANK);
    can_filter_mask_mode_init(base_id + CANFD_MOTOR_ID_OFFSET, 0x7FFU, CAN_STANDARD_FIFO0,
                              HOST_MOTOR_FILTER_BANK);
}

static void queue_push(bridge_queue_t *queue, const can_receive_message_struct *message,
                       uint32_t now_ms)
{
    if (queue->count == QUEUE_CAPACITY) {
        queue->drops++;
        return;
    }
    const uint8_t index = (queue->head + queue->count) % QUEUE_CAPACITY;
    bridge_frame_t *frame = &queue->frames[index];
    frame->received_ms = now_ms;
    frame->length = message->rx_dlen;
    memcpy(frame->data, message->rx_data, frame->length);
    queue->count++;
}

static void queue_pop(bridge_queue_t *queue)
{
    queue->head = (queue->head + 1U) % QUEUE_CAPACITY;
    queue->count--;
}

static const bridge_frame_t *queue_front(bridge_queue_t *queue, uint32_t now_ms)
{
    while (queue->count != 0U) {
        const bridge_frame_t *frame = &queue->frames[queue->head];
        if ((now_ms - frame->received_ms) < QUEUE_MAX_AGE_MS) {
            return frame;
        }
        queue_pop(queue);
        queue->drops++;
    }
    return NULL;
}

static void switch_host_base(uint16_t base_id)
{
    const uint32_t host_banks = CAN_FW_FW(HOST_APP_FILTER_BANK) | CAN_FW_FW(HOST_MOTOR_FILTER_BANK);

    /* 同时停用两条过滤器，清理旧地址的待处理帧后再启用新地址。 */
    CAN_FCTL(CAN0) |= CAN_FCTL_FLD;
    CAN_FW(CAN0) &= ~host_banks;
    for (uint8_t pending = can_receive_message_length_get(CAN1, CAN_FIFO0); pending != 0U; pending--) {
        can_fifo_release(CAN1, CAN_FIFO0);
    }
    commands.drops += commands.count;
    commands.count = 0U;
    feedback.drops += feedback.count;
    feedback.count = 0U;

    CAN_FDATA0(CAN0, HOST_APP_FILTER_BANK) = FDATA_MASK_HIGH((uint32_t)base_id << 5U);
    CAN_FDATA0(CAN0, HOST_MOTOR_FILTER_BANK) =
        FDATA_MASK_HIGH((uint32_t)(base_id + CANFD_MOTOR_ID_OFFSET) << 5U);
    CAN_FW(CAN0) |= host_banks;
    CAN_FCTL(CAN0) &= ~CAN_FCTL_FLD;
    g_canfd_base_id = base_id;
}

static bool host_mailbox_ready(uint32_t now_ms)
{
    const uint32_t tx_status = CAN_TSTAT(CAN1);
    if ((tx_status & CAN_TSTAT_MTF0) != 0U) {
        if ((tx_status & CAN_TSTAT_MTFNERR0) != 0U) {
            bool operation_finished = false;
            if (feedback_in_flight == FEEDBACK_ADDRESS) {
                if (address_status == CANFD_ADDRESS_SAVED && requested_base != g_canfd_base_id) {
                    switch_host_base(requested_base);
                }
                address_status = 0U;
                operation_finished = true;
            } else if (feedback_in_flight == FEEDBACK_CALIBRATION) {
                operation_finished = joystick_calibration_status_acked(cal_status_in_flight);
            }
            if (operation_finished) {
                report_hold_started_ms = now_ms;
                report_hold_active = true;
            }
        }
        feedback_in_flight = 0U;
        CAN_TSTAT(CAN1) = CAN_TSTAT_MTF0;
    }
    if ((tx_status & CAN_TSTAT_TME0) == 0U) {
        if ((now_ms - fd_tx_started_ms) >= CANFD_TX_TIMEOUT_MS) {
            CAN_TSTAT(CAN1) = CAN_TSTAT_MST0;
        }
        return false;
    }
    return can_flag_get(CAN1, CAN_FLAG_BOERR) != SET;
}

static void abort_pending_report(void)
{
    /* 请求取消 CAN 发送邮箱中仍待发的摇杆帧。 */
    if (feedback_in_flight == FEEDBACK_INPUT &&
        (CAN_TSTAT(CAN1) & CAN_TSTAT_TME0) == 0U) {
        CAN_TSTAT(CAN1) = CAN_TSTAT_MST0;
    }
}

static void handle_host_frame(const can_receive_message_struct *message, uint16_t base_id,
                              uint32_t now_ms, bool motor_ready)
{
    if (message->rx_ff != CAN_FF_STANDARD || message->rx_ft != CAN_FT_DATA ||
        message->fd_flag != CAN_FDF_FDFRAME || message->fd_brs != ENABLE) {
        return;
    }
    if (message->rx_sfid == base_id + CANFD_MOTOR_ID_OFFSET) {
        if (motor_ready && message->rx_dlen <= MOTOR_MAX_LENGTH) {
            queue_push(&commands, message, now_ms);
        }
        return;
    }
    if (message->rx_sfid != base_id || message->rx_dlen == 0U) {
        return;
    }

    const uint8_t *data = message->rx_data;
    const uint8_t length = message->rx_dlen;
    switch (data[0]) {
    case COMMAND_START_REPORT:
        if (length == 1U) {
            report_enabled = true;
        }
        break;
    case COMMAND_CALIBRATION:
        if (length == 2U) {
            joystick_calibration_command(data[1], now_ms);
            if (joystick_calibration_active() || joystick_calibration_pending_status() != 0U) {
                abort_pending_report();
            }
        }
        break;
    case COMMAND_ADDRESS:
        if (length == 3U && address_status == 0U) {
            abort_pending_report();
            requested_base = (uint16_t)data[1] | ((uint16_t)data[2] << 8U);
            address_status = canfd_address_save(requested_base);
        }
        break;
    default:
        break;
    }
}

static void send_host_frame(uint32_t now_ms, uint16_t base_id)
{
    const uint8_t cal_status = joystick_calibration_pending_status();
    const bool collecting = joystick_calibration_collecting();
    const bool report_ready = collecting ? g_joystick.adc_valid :
                              report_enabled && !joystick_calibration_active();
    const bridge_frame_t *motor_reply = queue_front(&feedback, now_ms);
    can_transmit_message_struct frame = {
        .tx_sfid = base_id,
        .tx_ff = CAN_FF_STANDARD,
        .tx_ft = CAN_FT_DATA,
        .fd_flag = CAN_FDF_FDFRAME,
        .fd_brs = ENABLE
    };

    /* 操作回执优先。采集中只上报原始值，不改变正常上报的启用状态。 */
    if (address_status != 0U) {
        frame.tx_dlen = 4U;
        frame.tx_data[0] = FEEDBACK_ADDRESS;
        frame.tx_data[1] = address_status;
        frame.tx_data[2] = (uint8_t)requested_base;
        frame.tx_data[3] = (uint8_t)(requested_base >> 8U);
    } else if (cal_status != 0U) {
        frame.tx_dlen = 2U;
        frame.tx_data[0] = FEEDBACK_CALIBRATION;
        frame.tx_data[1] = cal_status;
    } else if (report_ready && !report_hold_active && (now_ms - last_report_ms) >= INPUT_REPORT_MS) {
        const uint16_t x = collecting ? g_joystick.raw_x : g_joystick.adc_x;
        const uint16_t y = collecting ? g_joystick.raw_y : g_joystick.adc_y;
        frame.tx_dlen = 6U;
        frame.tx_data[0] = FEEDBACK_INPUT;
        frame.tx_data[1] = (uint8_t)x;
        frame.tx_data[2] = (uint8_t)(x >> 8U);
        frame.tx_data[3] = (uint8_t)y;
        frame.tx_data[4] = (uint8_t)(y >> 8U);
        frame.tx_data[5] = g_joystick.btn_pressed |
                          (uint8_t)(g_joystick.btn_a_pressed << 1U) |
                          (uint8_t)(g_joystick.btn_b_pressed << 2U);
    } else if (motor_reply != NULL) {
        frame.tx_sfid = base_id + CANFD_MOTOR_ID_OFFSET;
        frame.tx_dlen = motor_reply->length;
        memcpy(frame.tx_data, motor_reply->data, motor_reply->length);
    } else {
        return;
    }

    if (can_message_transmit(CAN1, &frame) == CAN_MAILBOX0) {
        fd_tx_started_ms = now_ms;
        if (frame.tx_sfid == base_id) {
            feedback_in_flight = frame.tx_data[0];
            cal_status_in_flight = cal_status;
            if (feedback_in_flight == FEEDBACK_INPUT) {
                last_report_ms = now_ms;
                report_in_flight_with_adc = g_joystick.adc_valid;
            }
        } else {
            /* 电机数据区不参与应用命令字解析。 */
            feedback_in_flight = 0U;
            queue_pop(&feedback);
        }
    }
}

static void prepare_flash_spare_page(uint32_t now_ms, bool can_ready)
{
    /* 摇杆暂停期间预留擦页时间，优先处理待收发的 CAN 帧。 */
    const bool report_quiet = !report_enabled ||
        (report_hold_active && (now_ms - report_hold_started_ms) < REPORT_RESUME_MS - FLASH_IDLE_MS);
    if (!can_ready || !report_quiet || joystick_calibration_active() ||
        joystick_calibration_pending_status() != 0U || address_status != 0U ||
        commands.count != 0U || feedback.count != 0U ||
        (CAN_TSTAT(CAN0) & CAN_TSTAT_TME0) == 0U ||
        (CAN_TSTAT(CAN1) & CAN_TSTAT_TME0) == 0U ||
        ((CAN_STAT(CAN0) | CAN_STAT(CAN1)) & (CAN_STAT_TS | CAN_STAT_RS)) != 0U ||
        can_receive_message_length_get(CAN0, CAN_FIFO0) != 0U ||
        can_receive_message_length_get(CAN1, CAN_FIFO0) != 0U) {
        flash_idle_started_ms = now_ms;
        return;
    }

    if ((now_ms - flash_idle_started_ms) >= FLASH_IDLE_MS) {
        if (!canfd_address_prepare_spare_page()) {
            joystick_calibration_prepare_spare_page();
        }
        flash_idle_started_ms = now_ms;
    }
}

void canfd_bridge_service(uint32_t now_ms, bool motor_ready, bool host_ready)
{
    /* 先处理回执完成和可能的地址切换，再读取当前地址。 */
    const bool tx_ready = host_ready && host_mailbox_ready(now_ms);
    if (host_ready && feedback_in_flight == FEEDBACK_INPUT &&
        report_in_flight_with_adc && !g_joystick.adc_valid) {
        /* ADC 超时后尽快用中位帧替换待发的旧坐标。 */
        abort_pending_report();
        report_in_flight_with_adc = false;
        last_report_ms = now_ms - INPUT_REPORT_MS;
    }
    const uint16_t base_id = g_canfd_base_id;
    if (report_hold_active && (now_ms - report_hold_started_ms) >= REPORT_RESUME_MS) {
        report_hold_active = false;
    }
    can_receive_message_struct message;

    if (host_ready && can_receive_message_length_get(CAN1, CAN_FIFO0) != 0U) {
        can_message_receive(CAN1, CAN_FIFO0, &message);
        flash_idle_started_ms = now_ms;
        handle_host_frame(&message, base_id, now_ms, motor_ready);
    }

    if (motor_ready) {
        if (encos_motor_receive(&message) && host_ready) {
            flash_idle_started_ms = now_ms;
            queue_push(&feedback, &message, now_ms);
        }
        const bridge_frame_t *command = queue_front(&commands, now_ms);
        if (encos_motor_service(now_ms, command != NULL ? command->data : NULL,
                                command != NULL ? command->length : 0U)) {
            queue_pop(&commands);
        }
    }
    if (tx_ready) {
        send_host_frame(now_ms, base_id);
    }
    prepare_flash_spare_page(now_ms, tx_ready && motor_ready);
}
